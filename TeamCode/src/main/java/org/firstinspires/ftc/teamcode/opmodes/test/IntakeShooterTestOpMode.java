package org.firstinspires.ftc.teamcode.opmodes.test;

import org.firstinspires.ftc.teamcode.BallCounter;
import org.firstinspires.ftc.teamcode.CompetitionFeedController;
import org.firstinspires.ftc.teamcode.DriverRumble;
import org.firstinspires.ftc.teamcode.FiringCoordinator;
import org.firstinspires.ftc.teamcode.GateSubsystem;
import org.firstinspires.ftc.teamcode.GoalTarget;
import org.firstinspires.ftc.teamcode.HiveLocalizer;
import org.firstinspires.ftc.teamcode.IntakeShooterTestController;
import org.firstinspires.ftc.teamcode.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.opmodes.teleop.MecanumTeleOp;
import org.firstinspires.ftc.teamcode.MotionSample;
import org.firstinspires.ftc.teamcode.PinpointOdometry;
import org.firstinspires.ftc.teamcode.RobotLoop;
import org.firstinspires.ftc.teamcode.RobotShutdown;
import org.firstinspires.ftc.teamcode.RobotStatusLights;
import org.firstinspires.ftc.teamcode.ShooterSpeed;
import org.firstinspires.ftc.teamcode.ShooterVelocityTuning;
import org.firstinspires.ftc.teamcode.ShootingConfiguration;
import org.firstinspires.ftc.teamcode.ShotPlanner;
import org.firstinspires.ftc.teamcode.ShotReadiness;
import org.firstinspires.ftc.teamcode.TeleOpFieldReference;
import org.firstinspires.ftc.teamcode.TransferSubsystem;
import org.firstinspires.ftc.teamcode.TurretControl;
import org.firstinspires.ftc.teamcode.TurretSubsystem;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * Combined intake/index/shooter bench test with no drive or depollinator.
 * Shooting follows the competition TeleOp (see {@link IntakeShooterTestController}): continuous feed, RT + LT
 * automatic shots once ready, GP2 RT manual feed, GP2 LT inhibit, bang-bang + feedforward fusion flywheel
 * regulation only (the competition TeleOps' controller and tuned defaults), GP1 rumble and the shooter/intake
 * status lights, with the competition firing coordinator (gate and transfer start together) and yaw readiness.
 * Fusion feedforward/gains and the bang-bang activation threshold are live Panels settings. Bench-only: no
 * flywheel idle (it runs only while RT is held), GP1 B also feeds manually and GP1 Back is the stop.
 *
 * <p>Optional hive localization (2026-12-06): with the Pinpoint and Limelight connected, the camera localizes the
 * robot on the field from any mapped raised hive tag while Pinpoint odometry tracks it between frames (see
 * {@link HiveLocalizer}). The operator selects the hive whose range is reported (GP2 left stick or Panels);
 * the turret stays manual. The third status light (led_status) uses the bench meaning: blue = localized and the
 * camera confirmed the pose within {@link HiveLocalizer#CAMERA_CONFIRM_SECONDS}, orange = field pose held on
 * odometry only (not camera confirmed), yellow = turret homing, red = turret fault. (Competition TeleOp GREEN
 * means a fresh field pose, which can come from corner rehome or handoff without the camera.) Missing Pinpoint
 * or camera only disables this telemetry; the shooting bench still runs.
 */
@TeleOp(name = "Test: Intake + Index + Shooter", group = "Test")
@Configurable
public class IntakeShooterTestOpMode extends LinearOpMode {
    // Bench-only settings. Panels changes persist in memory until the RC app restarts.
    /** RT (selected) RPM, starting at the competition TeleOp's idle RPM. The bench itself has no idle. */
    public static volatile double TARGET_RPM = MecanumTeleOp.FLYWHEEL_IDLE_RPM;
    /**
     * Forward stage-1 transfer power for RT + LT shots, bounded 0..1 each loop. Loading and manual feed always run at
     * full power; purge stays full reverse.
     * Live Panels field; GP2 D-pad up/down changes it by 0.10 per press.
     */
    public static volatile double TRANSFER_POWER = TransferSubsystem.TRANSFER_POWER;
    // Bang-bang + feedforward fusion controller (only flywheel controller in this bench, same as competition):
    // beyond FUSION_BANG_BANG_ERROR_TICKS_PER_SECOND error, full power when slow and coast when fast; inside that
    // band, kS + kV * target + kP * error. Motor power at 12 V; kV and kP are per motor tick/s. Defaults: kS/kP
    // final team values 2026-12-17: kS 0.06, kV 0.00034500184133738, kP 0.00325, threshold 45 ticks/s
    // (competition values, shared with both TeleOps and autonomous).
    /** Feedforward kS (static friction) and kV (speed), motor power at 12 V. */
    public static volatile double FUSION_KS = ShooterVelocityTuning.INITIAL_FUSION_KS;
    public static volatile double FUSION_KV = ShooterVelocityTuning.INITIAL_FUSION_KV;
    /** Proportional correction kP, power per motor tick/s of error. */
    public static volatile double FUSION_KP = ShooterVelocityTuning.INITIAL_FUSION_KP;
    /** Speed error above which fusion switches to bang-bang, motor ticks/s (45 ~ 69 flywheel RPM). */
    public static volatile double FUSION_BANG_BANG_ERROR_TICKS_PER_SECOND =
            ShooterVelocityTuning.FUSION_BANG_BANG_ERROR_TICKS_PER_SECOND;
    /** Intake ball-counter current threshold: bump above learned free-run and absolute minimum (A). */
    public static volatile double BALL_SPIKE_DELTA_AMPS = BallCounter.SPIKE_DELTA_AMPS;
    public static volatile double BALL_SPIKE_MIN_AMPS = BallCounter.SPIKE_MIN_AMPS;
    /**
     * Hive whose opening the bench range is measured to. GP2 left stick left/right picks RED/BLUE and up/down
     * picks FAR/AUDIENCE; Panels edits are applied on the next loop. Localization itself uses every visible
     * mapped hive tag, not only this one.
     */
    public static volatile boolean HIVE_BLUE = false;
    public static volatile boolean HIVE_AUDIENCE = false;
    private static final double PITCH_STEP_DEG = 0.5;
    private static final double TRIGGER_DEADBAND = GateSubsystem.TRIGGER_DEADBAND;
    /** GP2 left-stick press threshold for one hive-selection step. */
    private static final double HIVE_STICK_THRESHOLD = .5;
    private static final double MAX_LOOP_DT_SECONDS = 0.1;
    private static final int PANELS_INTERVAL_MS = 50;

    @Override
    public void runOpMode() {
        TelemetryManager panels = panelsOrNull();
        // No Panels service exists in headless JVM tests.
        long previousPanelsIntervalMs = panels == null ? 0 : panels.getUpdateInterval();
        RobotLoop loop = new RobotLoop(hardwareMap);
        GateSubsystem gate = null;
        IntakeSubsystem intake = null;
        TransferSubsystem transfer = null;
        TurretSubsystem turret = null;
        RobotStatusLights lights = null;
        PinpointOdometry odometry = null;
        try {
            if (panels != null) panels.setUpdateInterval(PANELS_INTERVAL_MS);
            gate = new GateSubsystem(hardwareMap, CompetitionFeedController.GATE_TO_FEED_DELAY_SECONDS);
            intake = new IntakeSubsystem(hardwareMap);
            transfer = new TransferSubsystem(hardwareMap);
            // Vision enabled: the hive localization reads the turret-mounted Limelight. A missing camera is reported.
            turret = new TurretSubsystem(hardwareMap, true);
            // Fusion only, same controller as both competition TeleOps; gains default to the competition values.
            turret.setShooterController(MecanumTeleOp.FLYWHEEL_CONTROLLER);
            lights = new RobotStatusLights(hardwareMap); // Optional: missing lights are only reported.
            // Optional like the lights: a missing Pinpoint only disables hive localization.
            if (PinpointOdometry.configured(hardwareMap)) odometry = new PinpointOdometry(hardwareMap);
            HiveLocalizer localizer = new HiveLocalizer(
                    TeleOpFieldReference.target(hiveAlliance(), hiveSide()), ShootingConfiguration.MOUNT);
            BallCounter ballCounter = new BallCounter();
            IntakeShooterTestController controls = new IntakeShooterTestController();
            double selectedRpm = IntakeShooterTestController.stepRpm(TARGET_RPM, false, false, false, false);
            boolean previousHome = false;
            boolean previousAllianceLeft = false, previousAllianceRight = false;
            boolean previousSideFar = false, previousSideAudience = false;

            while (opModeInInit()) {
                loop.begin();
                // GP2 left stick: left/right = RED/BLUE, up/down = FAR/AUDIENCE, one step per press.
                boolean allianceLeft = gamepad2.left_stick_x < -HIVE_STICK_THRESHOLD;
                boolean allianceRight = gamepad2.left_stick_x > HIVE_STICK_THRESHOLD;
                boolean sideFar = gamepad2.left_stick_y < -HIVE_STICK_THRESHOLD;
                boolean sideAudience = gamepad2.left_stick_y > HIVE_STICK_THRESHOLD;
                if (allianceLeft && !previousAllianceLeft) HIVE_BLUE = false;
                if (allianceRight && !previousAllianceRight) HIVE_BLUE = true;
                if (sideFar && !previousSideFar) HIVE_AUDIENCE = false;
                if (sideAudience && !previousSideAudience) HIVE_AUDIENCE = true;
                previousAllianceLeft = allianceLeft; previousAllianceRight = allianceRight;
                previousSideFar = sideFar; previousSideAudience = sideAudience;
                applyHiveSelection(turret, localizer);
                if (gamepad1.x && !previousHome) turret.setAllServosToZeroPosition();
                previousHome = gamepad1.x;
                if (odometry != null) odometry.update();
                turret.update();
                double now = System.nanoTime() * 1e-9;
                localizer.update(now, odometry == null ? null : odometry.getSample(),
                        turret.getEncoderAngleDegrees(), turret.getVisionObservation(),
                        turret.isHomed(), turret.getHomingStatus());
                turret.applyYawCommand();
                lights.showFaultAlert(now, turret.hasHomingFault());
                lights.showCameraReference(!turret.hasHomingFault(), turret.isHomed(), localizer.cameraConfirmed(now));
                addControlsTelemetry();
                telemetry.addLine("Turret homes during INIT: home points robot-right (90 deg).");
                telemetry.addLine("After START, release Back, GP1 B, bumpers and triggers to enable motor controls.");
                telemetry.addLine("The flywheel stays off until RT is held (no idle in this test).");
                addHiveTelemetry(localizer, now, turret, odometry);
                turret.addTelemetry(telemetry);
                gate.addTelemetry(telemetry);
                lights.addWarningTelemetry(telemetry);
                loop.addTelemetry(telemetry);
                telemetry.update();
                idle();
            }
            waitForStart();
            if (isStopRequested()) return;

            DriverRumble rumble = new DriverRumble(); // GP1: queue full; RT held until the shot is ready.
            boolean previousRpmUp = false, previousRpmDown = false;
            boolean previousRpmFineUp = false, previousRpmFineDown = false;
            boolean previousHoodUp = false, previousHoodDown = false;
            boolean previousTransferPowerUp = false, previousTransferPowerDown = false;
            boolean previousGainReset = false;
            boolean previousOpenLoopToggle = gamepad1.left_stick_button;
            boolean openLoopMax = false; // GP1 LS press: RT runs the flywheel at full voltage, no encoder loop.
            boolean wasFeeding = false;
            double minimumFeedRpm = Double.NaN;
            double recoveryStarted = Double.NaN, lastRecoverySeconds = Double.NaN;
            double previousTime = System.nanoTime() * 1e-9;
            while (opModeIsActive()) {
                loop.begin();
                double now = System.nanoTime() * 1e-9;
                double dt = Math.max(0, Math.min(MAX_LOOP_DT_SECONDS, now - previousTime));
                previousTime = now;
                FiringCoordinator firing = controls.firing();
                boolean openLoopChanged = gamepad1.left_stick_button && !previousOpenLoopToggle;
                previousOpenLoopToggle = gamepad1.left_stick_button;
                // GP2 left stick: left/right = RED/BLUE, up/down = FAR/AUDIENCE, one step per press.
                boolean allianceLeft = gamepad2.left_stick_x < -HIVE_STICK_THRESHOLD;
                boolean allianceRight = gamepad2.left_stick_x > HIVE_STICK_THRESHOLD;
                boolean sideFar = gamepad2.left_stick_y < -HIVE_STICK_THRESHOLD;
                boolean sideAudience = gamepad2.left_stick_y > HIVE_STICK_THRESHOLD;
                if (allianceLeft && !previousAllianceLeft) HIVE_BLUE = false;
                if (allianceRight && !previousAllianceRight) HIVE_BLUE = true;
                if (sideFar && !previousSideFar) HIVE_AUDIENCE = false;
                if (sideAudience && !previousSideAudience) HIVE_AUDIENCE = true;
                previousAllianceLeft = allianceLeft; previousAllianceRight = allianceRight;
                previousSideFar = sideFar; previousSideAudience = sideAudience;
                if (openLoopChanged) {
                    openLoopMax = !openLoopMax;
                    turret.stopShooter();
                    minimumFeedRpm = Double.NaN;
                    recoveryStarted = lastRecoverySeconds = Double.NaN;
                    wasFeeding = false;
                }
                if (gamepad2.x && !previousGainReset) {
                    FUSION_KS = ShooterVelocityTuning.INITIAL_FUSION_KS;
                    FUSION_KV = ShooterVelocityTuning.INITIAL_FUSION_KV;
                    FUSION_KP = ShooterVelocityTuning.INITIAL_FUSION_KP;
                    FUSION_BANG_BANG_ERROR_TICKS_PER_SECOND =
                            ShooterVelocityTuning.FUSION_BANG_BANG_ERROR_TICKS_PER_SECOND;
                }
                turret.setShooterFusionTuning(
                        bounded(FUSION_KS, turret.getShooterFusionKs(), 0, ShooterVelocityTuning.MAX_FUSION_KS),
                        bounded(FUSION_KV, turret.getShooterFusionKv(), 0, ShooterVelocityTuning.MAX_FUSION_KV),
                        bounded(FUSION_KP, turret.getShooterFusionKp(), 0, ShooterVelocityTuning.MAX_FUSION_KP),
                        bounded(FUSION_BANG_BANG_ERROR_TICKS_PER_SECOND,
                                turret.getShooterFusionBangBangErrorTicksPerSecond(), 0,
                                ShooterVelocityTuning.MAX_FUSION_BANG_BANG_ERROR_TICKS_PER_SECOND));
                previousGainReset = gamepad2.x;
                // Competition mapping: bumpers on either gamepad, GP2 RT manual feed, GP2 LT inhibit.
                // Bench-only: GP1 B also feeds manually; GP1 Back is the stop.
                boolean load = gamepad1.right_bumper || gamepad2.right_bumper;
                boolean reverse = gamepad1.left_bumper || gamepad2.left_bumper;
                // GP1 RB + LB held together: purge. The intake and stage 1 reverse together at full power.
                boolean purge = gamepad1.right_bumper && gamepad1.left_bumper;
                boolean spin = gamepad1.right_trigger > TRIGGER_DEADBAND;
                boolean feed = gamepad1.left_trigger > TRIGGER_DEADBAND;
                boolean manualFeed = gamepad1.b || gamepad2.right_trigger > TRIGGER_DEADBAND;
                boolean inhibit = gamepad2.left_trigger > TRIGGER_DEADBAND;
                boolean rehome = gamepad1.x && !previousHome && !gamepad1.back
                        && !load && !reverse && !spin && !feed && !manualFeed;
                previousHome = gamepad1.x;
                // Close the gate and re-arm after an open-loop switch; a held trigger cannot resume feeding.
                boolean stop = gamepad1.back || rehome || openLoopChanged;

                if (rehome) turret.setAllServosToZeroPosition();
                boolean rpmChanged = false, hoodChanged = false;
                if (!stop) {
                    // Coarse Y/A +/-100 and fine D-pad Right/Left +/-10 RPM, one step per press.
                    TARGET_RPM = IntakeShooterTestController.stepRpm(TARGET_RPM,
                            gamepad1.y && !previousRpmUp, gamepad1.a && !previousRpmDown,
                            gamepad1.dpad_right && !previousRpmFineUp, gamepad1.dpad_left && !previousRpmFineDown);
                    double nextRpm = IntakeShooterTestController.stepRpm(TARGET_RPM, false, false, false, false);
                    rpmChanged = nextRpm != selectedRpm;
                    selectedRpm = nextRpm;
                    double hoodDelta = (gamepad1.dpad_up && !previousHoodUp ? PITCH_STEP_DEG : 0)
                            - (gamepad1.dpad_down && !previousHoodDown ? PITCH_STEP_DEG : 0);
                    hoodChanged = hoodDelta != 0;
                    if (hoodChanged) turret.adjustPitchAngleDegrees(hoodDelta);
                    TRANSFER_POWER = IntakeShooterTestController.stepTransferPower(TRANSFER_POWER,
                            gamepad2.dpad_up && !previousTransferPowerUp,
                            gamepad2.dpad_down && !previousTransferPowerDown);
                }
                previousRpmUp = gamepad1.y;
                previousRpmDown = gamepad1.a;
                previousRpmFineUp = gamepad1.dpad_right;
                previousRpmFineDown = gamepad1.dpad_left;
                previousHoodUp = gamepad1.dpad_up;
                previousHoodDown = gamepad1.dpad_down;
                previousTransferPowerUp = gamepad2.dpad_up;
                previousTransferPowerDown = gamepad2.dpad_down;

                applyHiveSelection(turret, localizer);
                if (odometry != null) odometry.update();
                turret.update();
                // Taken after the hardware reads so the camera capture time and Pinpoint sample are not "in the future".
                double cameraNow = System.nanoTime() * 1e-9;
                localizer.update(cameraNow, odometry == null ? null : odometry.getSample(),
                        turret.getEncoderAngleDegrees(), turret.getVisionObservation(),
                        turret.isHomed(), turret.getHomingStatus());
                if (!stop) turret.updateManualYaw(gamepad1.right_stick_x, dt, false);
                turret.applyYawCommand();
                boolean yawInput = Math.abs(gamepad1.right_stick_x) > TurretControl.MANUAL_STICK_DEADBAND;
                // Compare cached measured speed against this loop's selected target.
                double measuredRpm = turret.getShooterCurrentRpm();
                // Open-loop max overshoots the selected RPM by design, so there it counts as "at least selected".
                double readinessRpm = openLoopMax ? Math.min(measuredRpm, selectedRpm) : measuredRpm;
                boolean atSpeed = selectedRpm > 0 && Math.abs(readinessRpm - selectedRpm)
                        <= TurretSubsystem.SHOOTER_READY_TOLERANCE_RPM;
                if (stop || !spin || rpmChanged) recoveryStarted = Double.NaN;
                else if (!atSpeed && Double.isNaN(recoveryStarted)) recoveryStarted = now;
                else if (atSpeed && !Double.isNaN(recoveryStarted)) {
                    lastRecoverySeconds = now - recoveryStarted;
                    recoveryStarted = Double.NaN;
                }
                double yawErrorDeg = turret.getYawErrorDegrees();
                boolean yawSettled = IntakeShooterTestController.isYawReady(yawErrorDeg);
                boolean hoodSettled = turret.isHoodTracking();
                boolean ready = atSpeed && yawSettled
                        && hoodSettled && !yawInput && !rpmChanged && !hoodChanged;
                boolean feedReady = IntakeShooterTestController.isLooseReady(yawErrorDeg, hoodSettled,
                        selectedRpm, readinessRpm);
                controls.update(now, load, reverse, spin, feed, manualFeed, inhibit, stop,
                        turret.isHomed(), ready, feedReady, purge);
                if (controls.spinFlywheel() && openLoopMax) turret.runShooterOpenLoop(1.0);
                else if (controls.spinFlywheel() && selectedRpm > 0) turret.setShooterRpm(selectedRpm);
                else turret.stopShooter(); // No bench idle: off whenever RT is released.

                gate.setOpen(firing.gateOpen());
                boolean feeding = controls.feedTransfer(gate.isOpenForFeeding());
                if (feeding) minimumFeedRpm = !wasFeeding ? measuredRpm : Math.min(minimumFeedRpm, measuredRpm);
                wasFeeding = feeding;
                double transferPower = bounded(TRANSFER_POWER, TransferSubsystem.TRANSFER_POWER, 0, 1);
                transfer.setTransferPower(transferPower);
                transfer.update(now, feeding, controls.pauseLoading(), controls.feedStage1(),
                        controls.forceStage1Loading(), controls.reverseTransfer(),
                        controls.manualFeedRequested());
                intake.setIntakePower(controls.intakePower(transfer.isFull()), now);
                ballCounter.spikeDeltaAmps = BALL_SPIKE_DELTA_AMPS;
                ballCounter.spikeMinAmps = BALL_SPIKE_MIN_AMPS;
                ballCounter.update(now, transfer.isSensorHigh(), transfer.isFull(), firing.feeding(),
                        intake.getCommandedPower(), intake.getCurrentAmps());
                lights.showFaultAlert(now, turret.hasHomingFault(), firing.state() == FiringCoordinator.State.FAULT);
                lights.showIntake(now, ballCounter.count(), firing.feeding());
                lights.showShooter(now, firing.state(), controls.manualFeedRequested(), controls.autoShotReady(),
                        turret.getTargetShooterRpm() > 0);
                lights.showCameraReference(!turret.hasHomingFault(), turret.isHomed(), localizer.cameraConfirmed(cameraNow));
                rumble.update(now, transfer.isFull(), spin, controls.autoShotReady(), gamepad1);

                // Put the exact blocker first so it remains visible above the hardware diagnostics.
                String feedStatus;
                if (stop) feedStatus = "STOP requested";
                else if (!controls.armed()) feedStatus = "Release Back, B, bumpers and triggers to enable";
                else if (inhibit) feedStatus = "BLOCKED (GP2 LT): gate closed, transfer stopped";
                else if (firing.feeding()) feedStatus = (manualFeed ? "MANUAL FEED (GP1 B / GP2 RT): readiness bypassed"
                        : "AUTO FEED: gate open, stage 1 running") + "; release to stop";
                else if (manualFeed) feedStatus = firing.reason();
                else if (!spin) feedStatus = (openLoopMax ? "Flywheel off: hold RT for OPEN-LOOP MAX (full voltage)"
                        : "Flywheel off: hold RT for selected RPM") + "; RT + LT = auto shot, B / GP2 RT = manual feed";
                else if (selectedRpm <= 0) feedStatus = "Selected RPM is zero: tap Y or D-pad Right to increase";
                else if (!feed) feedStatus = "Spinning: hold LT with RT to shoot when ready";
                else if (!turret.isHomed()) feedStatus = "Home required: " + turret.getHomingStatus();
                else if (firing.state() == FiringCoordinator.State.RECOVERY) feedStatus = firing.reason();
                else if (!atSpeed) feedStatus = "Flywheel outside RPM tolerance: check actual/target and encoder cable";
                else if (yawInput) feedStatus = "Release right stick to settle turret";
                else if (!yawSettled) feedStatus = String.format("Turret yaw error above %.0f deg", ShotReadiness.YAW_TOLERANCE_DEG);
                else if (!hoodSettled || hoodChanged) feedStatus = "Waiting for hood travel";
                else if (rpmChanged) feedStatus = "RPM target changed: requalifying readiness";
                else if (firing.state() == FiringCoordinator.State.PREPARING)
                    feedStatus = "Checks passing: qualifying stable readiness";
                else feedStatus = firing.reason();
                transfer.addStatusTelemetry(telemetry);
                telemetry.addData("FEED STATUS", feedStatus);
                addHiveTelemetry(localizer, cameraNow, turret, odometry);
                telemetry.addData("Shooting mode", "CONTINUOUS (competition policy) | ready delay %.2f s | gate + stage 1 together",
                        firing.stableSeconds);
                telemetry.addData("GP1 triggers / bumpers", "RT %.2f | LT %.2f | RB %s | LB %s",
                        gamepad1.right_trigger, gamepad1.left_trigger, load, reverse);
                telemetry.addData("GP2 manual feed / inhibit", "RT %.2f | LT %.2f",
                        gamepad2.right_trigger, gamepad2.left_trigger);
                telemetry.addData("Feed flywheel actual / selected (RPM)", "%.0f / %.0f", measuredRpm, selectedRpm);
                telemetry.addData("Lowest flywheel RPM in last/current feed", minimumFeedRpm);
                telemetry.addData("Last return to RPM tolerance (s)", lastRecoverySeconds);
                if (!Double.isNaN(recoveryStarted)) telemetry.addData("RPM recovery elapsed (s)", now - recoveryStarted);
                telemetry.addData("Feed yaw error / rate (deg, deg/s)", "%.2f / %.2f",
                        yawErrorDeg, turret.getEncoderVelocityDegPerSec());
                telemetry.addData("Motor controls", controls.armed() ? "ENABLED"
                        : "STOPPED: release Back, GP1 B, bumpers and triggers to enable");
                telemetry.addData("Selected flywheel (RPM)", "%.0f (hold RT; off when released; Y/A +/-100, D-pad R/L +/-10)",
                        selectedRpm);
                telemetry.addData("Transfer power setting", "%.2f for RT + LT shots (Panels TRANSFER_POWER or GP2 D-pad up/down +/-0.10; loading and manual feed stay full)",
                        transferPower);
                telemetry.addData("Feed checks", "home %s | RPM %s | yaw %s | hood %s | keep feeding %s",
                        turret.isHomed(), atSpeed, yawSettled, hoodSettled, feedReady);
                telemetry.addData("Feed state", "%s | %s", firing.state(), firing.reason());
                telemetry.addData("Feed starts (shot attempts)", firing.feedAttempts());
                telemetry.addData("Balls (estimated, intake light)", "%d / %d", ballCounter.count(), BallCounter.CAPACITY);
                telemetry.addData("Feed motors", feeding ? "RUNNING" : "STOPPED");
                telemetry.addData("Collection", "%s | intake %+.1f", controls.reverseTransfer() ? "PURGE: REVERSE"
                        : controls.shootingBusy() ? "PAUSED (shooting)"
                        : inhibit ? "PAUSED (GP2 LT)" : "AUTO", intake.getCommandedPower());
                telemetry.addData("Flywheel regulation", openLoopMax
                        ? "OPEN-LOOP MAX: full voltage, no encoder loop (GP1 LS press to exit; auto shot when >= selected RPM)"
                        : turret.getShooterController().toString());
                telemetry.addData("Fusion tuning (live Panels)", "kS %.3f | kV %.6f | kP %.4f | bang-bang above %.0f ticks/s",
                        turret.getShooterFusionKs(), turret.getShooterFusionKv(), turret.getShooterFusionKp(),
                        turret.getShooterFusionBangBangErrorTicksPerSecond());
                lights.addWarningTelemetry(telemetry);
                addControlsTelemetry();
                ballCounter.addTelemetry(telemetry);
                intake.addTelemetry(telemetry);
                transfer.addTelemetry(telemetry);
                gate.addTelemetry(telemetry);
                turret.addTelemetry(telemetry);
                lights.addTelemetry(telemetry);
                rumble.addTelemetry(telemetry);
                loop.addTelemetry(telemetry);
                // Panels drops lines sent before its update interval has passed, so only build them when due.
                if (panels != null && panels.getShouldUpdateLines()) {
                    // Numeric fields can be selected directly in the Panels graph.
                    panels.addData("Selected RPM", selectedRpm);
                    panels.addData("Transfer power", transferPower);
                    // transfer_motor_1's encoder; transfer_motor_2 has none but is linked to the same stage.
                    if (Double.isFinite(transfer.getStage1MeasuredRpm()))
                        panels.addData("Transfer measured RPM", transfer.getStage1MeasuredRpm());
                    panels.addData("Target RPM", turret.getTargetShooterRpm());
                    panels.addData("Measured RPM", measuredRpm);
                    panels.addData("Error RPM", turret.getTargetShooterRpm() - measuredRpm);
                    if (Double.isFinite(turret.getShooterBatteryVolts()))
                        panels.addData("Battery V (5 Hz)", turret.getShooterBatteryVolts());
                    if (Double.isFinite(turret.getShooterCurrentAmps()))
                        panels.addData("Current A (5 Hz)", turret.getShooterCurrentAmps());
                    panels.addData("Error ticks/s", ShooterSpeed.motorTicksPerSecond(turret.getTargetShooterRpm())
                            - turret.getShooterTicksPerSecond());
                    panels.addData("Fusion power", turret.getShooterFusionPower());
                    panels.addData("Fusion bang-bang (0/1)", turret.isShooterFusionBangBang() ? 1 : 0);
                    panels.addData("Fusion kS", turret.getShooterFusionKs());
                    panels.addData("Fusion kV", turret.getShooterFusionKv());
                    panels.addData("Fusion kP", turret.getShooterFusionKp());
                    panels.addData("Fusion bang-bang threshold ticks/s",
                            turret.getShooterFusionBangBangErrorTicksPerSecond());
                    panels.addData("Feeding (0/1)", feeding ? 1 : 0);
                    panels.addData("At speed (0/1)", atSpeed ? 1 : 0);
                    double hiveRange = localizer.hiveRangeMeters(cameraNow);
                    if (Double.isFinite(hiveRange)) panels.addData("Hive range m", hiveRange);
                    panels.addData("Hive localized (0/1)", localizer.localized(cameraNow) ? 1 : 0);
                    if (Double.isFinite(minimumFeedRpm)) panels.addData("Minimum feed RPM", minimumFeedRpm);
                    if (Double.isFinite(lastRecoverySeconds)) panels.addData("Last return to tolerance s", lastRecoverySeconds);
                    panels.addData("Controller", openLoopMax ? "OPEN_LOOP_MAX" : turret.getShooterController().name());
                    panels.addData("Open-loop max (0/1)", openLoopMax ? 1 : 0);
                    panels.addData("Feed state", firing.state().name());
                    panels.addData("Feed status", feedStatus);
                    panels.update();
                }
                telemetry.update();
            }
        } finally {
            try {
                RobotShutdown.stopAll(intake == null ? null : intake::stop,
                        transfer == null ? null : transfer::stop,
                        gate == null ? null : gate::close,
                        turret == null ? null : turret::stop,
                        lights == null ? null : lights::stop,
                        () -> DriverRumble.stop(gamepad1));
            } finally {
                if (panels != null) panels.setUpdateInterval(previousPanelsIntervalMs);
            }
        }
    }

    /**
     * Panels is started by the Robot Controller app and needs Android. It is not touched on a desktop JVM
     * (SimLoop), where nothing starts it (ART reports "Dalvik").
     */
    private static TelemetryManager panelsOrNull() {
        if (!"Dalvik".equals(System.getProperty("java.vm.name"))) return null;
        try {
            return PanelsTelemetry.INSTANCE.getTelemetry();
        } catch (LinkageError e) {
            return null;
        }
    }

    private static double bounded(double value, double fallback, double min, double max) {
        return Double.isFinite(value) ? Math.max(min, Math.min(max, value)) : fallback;
    }

    private static TurretSubsystem.Alliance hiveAlliance() {
        return HIVE_BLUE ? TurretSubsystem.Alliance.BLUE : TurretSubsystem.Alliance.RED;
    }

    private static TurretSubsystem.HiveSide hiveSide() {
        return HIVE_AUDIENCE ? TurretSubsystem.HiveSide.AUDIENCE : TurretSubsystem.HiveSide.FAR;
    }

    /**
     * Pushes the Panels/gamepad hive choice to the turret's tag selection and the range target. Rebuilds the
     * field target only when the selection actually changed, so the loop stays allocation-free while parked.
     */
    private static void applyHiveSelection(TurretSubsystem turret, HiveLocalizer localizer) {
        turret.setTargetHiveCell(hiveAlliance(), hiveSide());
        GoalTarget selected = localizer.target();
        if (selected.alliance != hiveAlliance() || selected.side != hiveSide())
            localizer.select(TeleOpFieldReference.target(hiveAlliance(), hiveSide()));
    }

    /**
     * The bench's headline line: the perceived shot-table range to the selected hive's opening, plus why it is
     * or is not localized. The value is {@link ShotPlanner#launchRangeMeters} from the camera-corrected Pinpoint
     * pose (the turret-pivot distance with the muzzle offsets applied; the muzzle is at the pivot today), so it is
     * exactly what the competition shot table would be indexed by. It reads "unknown" until the camera has
     * localized the robot.
     */
    private void addHiveTelemetry(HiveLocalizer localizer, double now, TurretSubsystem turret,
                                  PinpointOdometry odometry) {
        GoalTarget hive = localizer.target();
        double range = localizer.hiveRangeMeters(now);
        String rangeText = Double.isFinite(range)
                ? String.format(java.util.Locale.US, "%.2f m (%.1f in)", range, range / .0254)
                : "unknown (not localized)";
        telemetry.addData("HIVE RANGE", "%s | %s %s", rangeText, hive.alliance, hive.side);
        String camera = odometry == null ? "Pinpoint MISSING"
                : !turret.hasLimelight() ? "Limelight MISSING" : null;
        if (camera != null) {
            telemetry.addData("Hive localization", "OFFLINE: " + camera);
            return;
        }
        telemetry.addData("Hive localization", "%s | camera %s | %s",
                localizer.cameraConfirmed(now) ? "LOCALIZED (light BLUE)"
                        : localizer.localized(now) ? "ODOMETRY ONLY (light ORANGE)" : "NOT LOCALIZED",
                cameraAgeText(localizer.cameraAge(now)), localizer.status());
        MotionSample pose = localizer.pose();
        if (pose != null && pose.fieldReferenced)
            telemetry.addData("Hive pose (field)", "x %.2f m | y %.2f m | heading %.0f deg",
                    pose.x, pose.y, Math.toDegrees(pose.heading));
    }

    private static String cameraAgeText(double ageSeconds) {
        if (!Double.isFinite(ageSeconds)) return "never";
        return String.format(java.util.Locale.US, "%.1f s ago", ageSeconds);
    }

    private void addControlsTelemetry() {
        telemetry.addLine("Panels: 192.168.43.1:8001 | Configurables: IntakeShooterTestOpMode");
        telemetry.addLine("Live TARGET_RPM, TRANSFER_POWER (0..1), feedforward FUSION_KS/KV, FUSION_KP and FUSION_BANG_BANG_ERROR_TICKS_PER_SECOND; GP2 X resets fusion tuning");
        telemetry.addLine("Shooting = competition TeleOp: CONTINUOUS feed, gate and stage 1 start together");
        telemetry.addLine("Automatic intake/index after arming: LOW forward, 0.5 s HIGH stop; paused while shooting");
        telemetry.addLine("GP1/GP2 RB forces intake + stage 1 forward / LB reverses intake / GP1 RB+LB = purge (reverse intake + transfer)");
        telemetry.addLine("GP2 D-pad Up/Down = RT + LT shot transfer power +/-0.10 (0..1, live Panels TRANSFER_POWER; default 0.70); loading and manual feed = full");
        telemetry.addLine("Flywheel controller = BANG_BANG_FUSION only (competition TeleOps' controller and tuned defaults)");
        telemetry.addLine("Flywheel off unless RT held (no idle) | Hold RT = Selected RPM | RT + LT = Auto Shot once ready (0.05 s)");
        telemetry.addLine("GP1 B or GP2 RT = Manual Feed (readiness bypassed) | GP2 LT = Inhibit (gate closed, transfer stopped)");
        telemetry.addLine("GP1 LS press = Toggle OPEN-LOOP MAX: RT runs the flywheel at full voltage (no encoder loop)");
        telemetry.addLine("GP2 LS = hive for the range line: L/R = RED/BLUE | U/D = FAR/AUDIENCE (Panels HIVE_BLUE / HIVE_AUDIENCE)");
        telemetry.addLine("GP1 Y/A = RPM +/-100 | Dpad R/L = RPM +/-10 | GP1 Dpad Up = Lower Hood, Down = Raise Hood (0.5 deg) | RS-X = Turret");
        telemetry.addLine("Back = Stop Motors + Close Gate (release controls to resume) | X = Rehome with motor controls released");
    }
}
