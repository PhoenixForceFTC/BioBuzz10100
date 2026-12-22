package org.firstinspires.ftc.teamcode.opmodes.teleop;

import org.firstinspires.ftc.teamcode.AutoAimAdjustments;
import org.firstinspires.ftc.teamcode.AutoPoseHandoff;
import org.firstinspires.ftc.teamcode.BallCounter;
import org.firstinspires.ftc.teamcode.CompetitionFeedController;
import org.firstinspires.ftc.teamcode.CompetitionShotPipeline;
import org.firstinspires.ftc.teamcode.CornerRehomeRequest;
import org.firstinspires.ftc.teamcode.DepollinatorSubsystem;
import org.firstinspires.ftc.teamcode.DriverRumble;
import org.firstinspires.ftc.teamcode.FiringCoordinator;
import org.firstinspires.ftc.teamcode.GateSubsystem;
import org.firstinspires.ftc.teamcode.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.LinearSlideController;
import org.firstinspires.ftc.teamcode.LinearSlideSubsystem;
import org.firstinspires.ftc.teamcode.MatchClockRumble;
import org.firstinspires.ftc.teamcode.MecanumDrivetrain;
import org.firstinspires.ftc.teamcode.MotionSample;
import org.firstinspires.ftc.teamcode.PinpointOdometry;
import org.firstinspires.ftc.teamcode.RobotLoop;
import org.firstinspires.ftc.teamcode.RobotShutdown;
import org.firstinspires.ftc.teamcode.RobotStatusLights;
import org.firstinspires.ftc.teamcode.ShooterVelocityTuning;
import org.firstinspires.ftc.teamcode.ShotCoordinator;
import org.firstinspires.ftc.teamcode.ShotPlanner;
import org.firstinspires.ftc.teamcode.TeleOpFieldReference;
import org.firstinspires.ftc.teamcode.TransferSubsystem;
import org.firstinspires.ftc.teamcode.TurretControl;
import org.firstinspires.ftc.teamcode.TurretSubsystem;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Gamepad;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/**
 * Layer 3 Combined TeleOp: Coordinates {@link MecanumDrivetrain}, {@link PinpointOdometry},
 * {@link IntakeSubsystem}, {@link TransferSubsystem}, {@link GateSubsystem}, {@link DepollinatorSubsystem},
 * and {@link TurretSubsystem} (rotation servos on ports 1 & 2 with the 108:20 compound 25:122 turret drive,
 * 122:40 REV Through-Bore Encoder on Expansion Hub quad port 1 via intake_motor, 2:1 pitch servo on port 0
 * from 0-30 deg downward travel from the offset hood home (+15 to -15 deg launch elevation), flywheel motor on port 0
 * (20T motor pulley to 28T flywheel pulley: 0.7142857 flywheel rev per motor rev; 4700 flywheel RPM cap
 * = 6580 motor RPM at 14.05 V),
 * and Limelight 3A pitched ShootingConfiguration.CAMERA_PITCH_UP_DEG toward the goal).
 *
 * <p>Controls (Gamepad 1 — Driver + Turret Assist, or Gamepad 2 — Dedicated Turret Operator):
 * <ul>
 *     <li><b>Gamepad 1 Left Stick</b>: Forward / Backward & Strafe translation</li>
 *     <li><b>Gamepad 1 Right Stick X</b>: Chassis rotation at full stick speed, also while RT auto-aims (no turn cap)</li>
 *     <li><b>Gamepad 1 Left / Right Stick Click</b>: Home the depollinator to 15 deg (arm up) / deploy it 135 deg CW to 150 deg (arm down). Home wins when both are held</li>
 *     <li><b>Gamepad 1 B / X (or Gamepad 2 Right / Left Stick Click)</b>: Linear slide (shot blocker) fully up / fully down; when both are pressed, lower wins</li>
 *     <li><b>Gamepad 2 Left Stick Y</b>: Slide fine control, up = up, at most {@link LinearSlideController#JOG_MAX_POWER}
 *         power within the travel limits; release holds the slide there. The raise / lower buttons win</li>
 *     <li><b>Turret aim</b>: GP1 RT aims at the nearest cell of the alliance hive, following the side of the
 *         field the robot is on (5 cm midline hysteresis). GP2 RS-X jogs the turret while RT is released;
 *         while RT is held, RS-X is the yaw trim instead. Hood angle and flywheel RPM follow the measured
 *         shot table from the current pose whether or not RT is held</li>
 *     <li><b>Gamepad 1 Right Trigger (Hold)</b>: Aim the turret (yaw) at the selected hive cell; no gate or feed
 *         command. With no calibrated automatic solution the flywheel holds the 3000 RPM idle target</li>
 *     <li><b>Gamepad 1 Left Trigger (Hold, with RT)</b>: Start the shooting sequence once the shot is ready;
 *         releasing either trigger cancels the shot</li>
 *     <li><b>Gamepad 1 A (Hold)</b>: Manually feed immediately (continuous feed, readiness bypassed)</li>
 *     <li><b>Gamepad 2 Right Trigger (Hold)</b>: Manually feed immediately (continuous feed, readiness bypassed)</li>
 *     <li><b>Gamepad 2 Left Trigger (Hold)</b>: Force gate closed and stop the transfer (both motors); overrides firing</li>
 *     <li><b>Feed mode</b>: always continuous</li>
 *     <li><b>Gamepad 2 D-Pad Right (Press)</b>: Clear auto yaw/hood/RPM trims (also cleared by turret rehome)</li>
 *     <li><b>Gamepad 2 D-Pad Left (Press)</b>: Set field pose at the alliance corner opposite its pollen depot
 *         (also replaces a not-yet-applied autonomous pose). Written only to a settled READY Pinpoint: an early
 *         INIT press waits for the IMU recalibration; after START an unsettled press is refused
 *         ({@link CornerRehomeRequest})</li>
 *     <li><b>Autonomous pose handoff</b>: in INIT, a field pose saved by this session's autonomous (same alliance,
 *         at most {@link AutoPoseHandoff#MAX_AGE_SECONDS} old) is applied once the Pinpoint settles, so auto aim
 *         works from the first loop; see {@link AutoPoseHandoff}</li>
 *     <li><b>Gamepad 2 X (Press)</b>: Rehome turret only</li>
 *     <li><b>Gamepad 1/2 Right Bumper</b>: Force intake and stage-1 loading forward, overriding full</li>
 *     <li><b>Gamepad 1/2 Left Bumper</b>: Reverse intake only and pause stage-1 loading</li>
 *     <li><b>Gamepad 1 Right + Left Bumpers (Hold)</b>: Purge: reverse the intake and the transfer (both linked
 *         motors) together at full power. GP2 LT still stops the transfer</li>
 *     <li><b>Opposing bumpers without the GP1 pair</b>: stop collection (intake 0, loading paused)</li>
 *     <li><b>Flywheel</b>: Follows the measured shot table whether or not RT is held; with no calibrated automatic
 *         solution it idles at {@link #FLYWHEEL_IDLE_RPM} (3000) output RPM.
 *         Regulated by bang-bang + feedforward fusion ({@link #FLYWHEEL_CONTROLLER})</li>
 *     <li><b>Transfer</b>: Stage 1 (both linked motors) loads until full; a shot opens the gate and feeds stage 1
 *         together, with no gate delay, for as long as the feed is held</li>
 *     <li><b>Full Queue</b>: After 0.5 seconds HIGH, intake stops; stage 1 runs on 0.5 seconds. LOW resumes loading automatically.</li>
 *     <li><b>Intake</b>: Automatically runs forward with space; bumpers always override direction</li>
 *     <li><b>Gamepad 2 Right Stick X</b>: Proportional clockwise turret speed, full stick = rated 6 V speed;
 *         release holds measured heading. Front=0, right/home=90, back=180, left=270 deg; every heading is reachable.</li>
 *     <li><b>Gamepad 2 D-Pad Up / Down</b>: Bounded automatic hood trim (0.5 deg steps, +/-5 deg; D-pad Up lowers
 *         launch elevation) on top of the measured shot table</li>
 *     <li><b>Gamepad 2 B (Hold) + D-Pad Up / Down</b>: Transfer power +/-0.1 for RT + LT shots, from
 *         {@link TransferSubsystem#TRANSFER_POWER} (0.7) at every START, within
 *         {@link TransferSubsystem#MIN_COMPETITION_TRANSFER_POWER}..1. Loading and manual feeds (GP1 A,
 *         GP2 RT) always run at full power. While B is held the D-pad does not trim the hood; the GP1 purge stays
 *         at full reverse</li>
 *     <li><b>Gamepad 2 Y / A</b>: Bounded automatic flywheel RPM trim (50 RPM steps, +/-500) on top of the
 *         measured shot table</li>
 *     <li><b>Gamepad 2 Back (Press)</b>: Show / hide full diagnostics telemetry below the short driver view</li>
 *     <li><b>Linear slide</b>: the slide must be down at INIT ({@link LinearSlideSubsystem})</li>
 *     <li><b>GP1 rumble</b> ({@link DriverRumble}): two pulses when the transfer queue becomes full; a steady
 *         rumble while RT is held until the shot is ready, so its stop is the cue to press GP1 LT. READY
 *         (telemetry, shooter light, rumble) requires the same 0.05 s of continuous tight turret/hood/RPM
 *         checks that firing needs</li>
 *     <li><b>Match clock rumble</b> ({@link MatchClockRumble}): both gamepads blip twice at 20 s left and rumble
 *         1 s at 5 s left (clock from TeleOp START)</li>
 *     <li><b>Intake light</b>: estimated ball count (0 WHITE, 1 RED, 2 ORANGE, 3 YELLOW, 4 GREEN),
 *         blinking WHITE while a shot feeds</li>
 *     <li><b>Fault lights</b>: a new turret homing, slide, Pinpoint or firing fault blinks all three status
 *         lights red for {@link RobotStatusLights#FAULT_ALERT_SECONDS} s</li>
 *     <li><b>Status light (led_status)</b>: competition GREEN = fresh field pose (corner rehome, handoff or
 *         camera correction), ORANGE = no fresh field reference, YELLOW = homing, RED = turret fault</li>
 * </ul>
 */
public abstract class MecanumTeleOp extends LinearOpMode {

    public abstract TurretSubsystem.Alliance getAlliance();

    /** Rear and side against the corner walls, chassis pointing inward toward the alliance goal. */
    protected abstract Pose2D getFieldRehomePose();

    /** Default robot configuration; desktop fixtures can inject explicitly synthetic shot measurements. */
    protected ShotCoordinator createShotCoordinator(TurretSubsystem turret) {
        return new ShotCoordinator(turret,
                TeleOpFieldReference.target(getAlliance(), TurretSubsystem.HiveSide.AUDIENCE),
                ShotCoordinator.AimMode.TELEOP_ODOMETRY);
    }

    private static final double TRIGGER_DEADBAND = 0.1;
    /** Idle flywheel output RPM when no calibrated automatic solution is available. */
    public static final double FLYWHEEL_IDLE_RPM = CompetitionShotPipeline.FLYWHEEL_IDLE_RPM;
    /** Both competition TeleOps regulate the flywheel with bang-bang + feedforward fusion (tuned 2026-12-17, see {@link ShooterVelocityTuning}). */
    public static final TurretSubsystem.ShooterController FLYWHEEL_CONTROLLER =
            CompetitionShotPipeline.FLYWHEEL_CONTROLLER;

    private void rehomeField(PinpointOdometry odometry, ShotCoordinator shots, Pose2D cornerPose) {
        odometry.setPose(cornerPose);
        if (shots != null) shots.requestFieldRehomeRefinement(System.nanoTime() * 1e-9);
    }

    /** Any new fault blinks all lights red; call before the other light updates (firing is null in INIT). */
    private static void showFaultAlert(RobotStatusLights lights, double now, TurretSubsystem turret,
                                       LinearSlideSubsystem slide, PinpointOdometry odometry,
                                       FiringCoordinator firing) {
        lights.showFaultAlert(now,
                turret != null && turret.hasHomingFault(),
                slide != null && slide.getState() == LinearSlideController.State.FAULT,
                odometry.hasDeviceFault(),
                firing != null && firing.state() == FiringCoordinator.State.FAULT);
    }

    @Override
    public void runOpMode() {
        final Pose2D fieldRehomePose = getFieldRehomePose();
        RobotLoop loop = new RobotLoop(hardwareMap);
        MecanumDrivetrain drivetrain = new MecanumDrivetrain(hardwareMap);
        PinpointOdometry odometry;
        IntakeSubsystem intake = null;
        GateSubsystem gate = null;
        TransferSubsystem transfer = null;
        DepollinatorSubsystem depollinator;
        TurretSubsystem turret = null;
        RobotStatusLights lights = null;
        LinearSlideSubsystem slide = null;
        try {
            odometry = new PinpointOdometry(hardwareMap);
            intake = new IntakeSubsystem(hardwareMap);
            gate = new GateSubsystem(hardwareMap, CompetitionFeedController.GATE_TO_FEED_DELAY_SECONDS);
            transfer = new TransferSubsystem(hardwareMap);
            depollinator = new DepollinatorSubsystem(hardwareMap);
            lights = new RobotStatusLights(hardwareMap);
            String turretError = null;
            try {
                turret = new TurretSubsystem(hardwareMap);
                CompetitionShotPipeline.configureTurret(turret); // FLYWHEEL_CONTROLLER + encoder correction
                turret.setTargetHiveCell(getAlliance(), TurretSubsystem.HiveSide.AUDIENCE);
            } catch (Exception e) {
                turretError = e.getMessage();
            }
            // Optional like the turret: an unwired slide must not stop the match OpMode.
            String slideError = null;
            try {
                slide = new LinearSlideSubsystem(hardwareMap);
            } catch (Exception e) {
                slideError = e.getMessage();
            }

            ShotCoordinator shots = turret == null ? null : createShotCoordinator(turret);
            BallCounter ballCounter = new BallCounter();
            boolean showDiagnostics = false;
            boolean previousDiagnosticsToggle = false;

            // Homing continues through INIT and an early START without blocking the drivetrain.
            boolean previousHome = false;
            boolean previousFieldRehome = false;
            // This session's autonomous pose (same alliance, recent) is applied once the Pinpoint has settled.
            AutoPoseHandoff.Pending autoPose = AutoPoseHandoff.take(getAlliance(), System.nanoTime() * 1e-9);
            // The corner pose also waits for a settled READY Pinpoint: INIT recalibrates its IMU.
            CornerRehomeRequest cornerRehome = new CornerRehomeRequest();
            while (opModeInInit()) {
                loop.begin();
                boolean pinpointSettled = odometry.isSettled(System.nanoTime() * 1e-9); // From last loop's read.
                if (gamepad2.dpad_left && !previousFieldRehome) {
                    autoPose.cancel("Replaced by GP2 D-pad Left corner rehome");
                    if (cornerRehome.press(pinpointSettled, true)) rehomeField(odometry,shots,fieldRehomePose);
                } else if (cornerRehome.poll(pinpointSettled)) rehomeField(odometry,shots,fieldRehomePose);
                previousFieldRehome = gamepad2.dpad_left;
                // Placement before the single Pinpoint read, like the corner rehome; uses last loop's status.
                Pose2D handoffPose = autoPose.poll(System.nanoTime() * 1e-9,
                        odometry.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY);
                if (handoffPose != null) odometry.setPose(handoffPose);
                if (gamepad2.back && !previousDiagnosticsToggle) showDiagnostics = !showDiagnostics;
                previousDiagnosticsToggle = gamepad2.back;
                odometry.update();
                if (slide != null) slide.trackWithoutDriving();
                if (turret != null) {
                    if (gamepad2.x && !previousHome) {
                        shots.cancelFieldRehomeRefinement("turret home requested");
                        turret.homeTurretAndZeroEncoder();
                    }
                    if (Math.abs(gamepad2.right_stick_x) > TurretControl.MANUAL_STICK_DEADBAND)
                        shots.cancelFieldRehomeRefinement("manual turret control");
                }
                previousHome = gamepad2.x;
                double now = System.nanoTime() * 1e-9;
                if (turret != null) {
                    turret.update();
                    shots.updatePose(now,odometry.getSample());
                    turret.applyYawCommand(); // Corner refinement may have set this loop's yaw.
                }
                MotionSample initPose = shots == null ? null : shots.pose();
                showFaultAlert(lights, now, turret, slide, odometry, null);
                lights.showReference(turret != null && !turret.hasHomingFault(), turret != null && turret.isHomed(),
                        initPose != null && initPose.fieldReferenced && initPose.fresh(now, ShotPlanner.MAX_SAMPLE_AGE_SECONDS));

                telemetry.addData("Alliance", getAlliance());
                if (turret != null) turret.addDriverTelemetry(telemetry);
                else telemetry.addData("Turret", "UNAVAILABLE: %s", turretError);
                if (shots != null) shots.addDriverTelemetry(telemetry, now, false);
                odometry.addDriverTelemetry(telemetry);
                telemetry.addData("Auto pose handoff", autoPose.status());
                if (!CornerRehomeRequest.NOT_REQUESTED.equals(cornerRehome.status()))
                    telemetry.addData("Corner rehome (GP2 D-pad Left)", cornerRehome.status());
                if (slide != null) slide.addDriverTelemetry(telemetry);
                else telemetry.addData(LinearSlideSubsystem.DRIVER_LABEL, "UNAVAILABLE: %s", slideError);
                lights.addWarningTelemetry(telemetry);
                telemetry.addLine("GP2: X = home turret | D-Pad Left = corner rehome | Back = diagnostics");
                telemetry.addLine("GP1: LS / RS click = home / deploy depollinator | B = slide up | X = slide down");
                telemetry.addLine("GP2: RS / LS click = slide up / down | LS Y = slide fine control");
                telemetry.addLine("Slide must be fully down now (INIT = slide zero).");
                if (showDiagnostics) {
                    telemetry.addLine("--- DIAGNOSTICS ---");
                    drivetrain.addConfigurationTelemetry(telemetry);
                    odometry.addInitTelemetry(telemetry);
                    odometry.addTelemetry(telemetry);
                    if (shots != null) shots.addTelemetry(telemetry, now);
                    if (turret != null) turret.addTelemetry(telemetry);
                    transfer.addTelemetry(telemetry);
                    if (slide != null) slide.addTelemetry(telemetry);
                    lights.addTelemetry(telemetry);
                    loop.addTelemetry(telemetry);
                }
                telemetry.update(); idle();
            }
            waitForStart();
            if (isStopRequested()) return;
            // The robot may move from here on, so a pose not yet applied is no longer known to be valid.
            autoPose.cancel("Not applied: Pinpoint did not settle before START");
            cornerRehome.cancel("Not applied: Pinpoint did not settle before START; press again");
            DriverRumble rumble = new DriverRumble(); // GP1: queue full; RT held until the shot is ready.

            FiringCoordinator fallbackFiring = CompetitionFeedController.firing();
            FiringCoordinator firing = shots == null ? fallbackFiring : shots.firing();
            // RT / LT / A / GP2 LT / bumpers: the shared shot, feed, transfer and intake pipeline (planner autos use
            // the same class), filled from the gamepads every loop.
            CompetitionShotPipeline shotPipeline = new CompetitionShotPipeline();
            CompetitionShotPipeline.Request shot = new CompetitionShotPipeline.Request();
            boolean previousDpadUp = false;
            boolean previousDpadDown = false;
            boolean previousRpmUp = false;
            boolean previousRpmDown = false;
            // GP2 B + D-pad Up/Down adjusts this match's shot transfer power; every START begins at the default.
            double transferPower = TransferSubsystem.TRANSFER_POWER;
            boolean previousTransferPowerUp = gamepad2.dpad_up;
            boolean previousTransferPowerDown = gamepad2.dpad_down;
            boolean previousTrimReset = gamepad2.dpad_right;
            AutoAimAdjustments aimAdjustments = new AutoAimAdjustments();
            boolean previousDepollinatorHome = false;
            boolean previousDepollinatorDeploy = false;
            // Held through START must not toggle on the first loop.
            boolean previousSlideExtend = gamepad1.b || gamepad2.right_stick_button;
            boolean previousSlideHome = gamepad1.x || gamepad2.left_stick_button;

            double previousLoopTime = System.nanoTime() * 1e-9;
            MatchClockRumble rumbleCues = new MatchClockRumble();
            rumbleCues.start(previousLoopTime);
            while (opModeIsActive()) {
                loop.begin();
                double now = System.nanoTime() * 1e-9;
                double dt = Math.max(0, Math.min(.1, now - previousLoopTime)); previousLoopTime = now;
                // 1. Update Pinpoint Odometry Computer
                // Apply placement before the single bulk read; aiming requalifies after velocity history resumes.
                // After START an unsettled Pinpoint refuses the press (the robot may be moving), never queues it.
                if (gamepad2.dpad_left && !previousFieldRehome
                        && cornerRehome.press(odometry.isSettled(now), false)) rehomeField(odometry,shots,fieldRehomePose);
                previousFieldRehome = gamepad2.dpad_left;
                odometry.update();
                if (gamepad2.back && !previousDiagnosticsToggle) showDiagnostics = !showDiagnostics;
                previousDiagnosticsToggle = gamepad2.back;

                // 2. Robot-centric Mecanum Drive on Controller 1
                double axial = -gamepad1.left_stick_y;
                double lateral = gamepad1.left_stick_x;
                boolean rtHeld = gamepad1.right_trigger > TRIGGER_DEADBAND;
                double yaw = gamepad1.right_stick_x; // Full rotation speed, also while auto aiming.

                drivetrain.driveRobotCentricRateLimited(axial, lateral, yaw, dt); // Ramps reversals: gear slip.
                // GP1 left stick click homes the depollinator (15 deg, arm up); right stick click deploys it (150 deg, arm down).
                // Home wins simultaneous presses.
                boolean homeDepollinator = gamepad1.left_stick_button;
                boolean deployDepollinator = gamepad1.right_stick_button;
                if (homeDepollinator && !previousDepollinatorHome) {
                    depollinator.home();
                } else if (deployDepollinator && !previousDepollinatorDeploy && !homeDepollinator) {
                    depollinator.deploy();
                }
                previousDepollinatorHome = homeDepollinator;
                previousDepollinatorDeploy = deployDepollinator;
                // Linear slide (shot blocker permanently attached): GP1 B / X, or stick clicks on GP2. GP2 left stick Y jogs it.
                boolean slideExtend = gamepad1.b || gamepad2.right_stick_button;
                boolean slideHome = gamepad1.x || gamepad2.left_stick_button;
                if (slide != null) {
                    if (slideHome && !previousSlideHome) slide.lower();
                    else if (slideExtend && !previousSlideExtend && !slideHome) slide.raise();
                    slide.jog(-gamepad2.left_stick_y, slideExtend || slideHome);
                    slide.update();
                }
                previousSlideExtend = slideExtend;
                previousSlideHome = slideHome;
                boolean ltHeld = gamepad1.left_trigger > TRIGGER_DEADBAND;
                // RT aims the turret while collection keeps running. Hood and RPM always follow the measured shot
                // table from the current pose. LT only fires automatically, and only while RT is held: releasing
                // either trigger cancels the shot.
                boolean automaticFeedHeld = rtHeld && ltHeld;
                boolean manualFeedHeld = gamepad1.a
                        || gamepad2.right_trigger > TRIGGER_DEADBAND;
                boolean inhibitFeedHeld = gamepad2.left_trigger > TRIGGER_DEADBAND;
                boolean intakeForwardHeld = gamepad1.right_bumper || gamepad2.right_bumper;
                boolean intakeReverseHeld = gamepad1.left_bumper || gamepad2.left_bumper;
                // GP1 RB + LB held together: purge. The intake and stage 1 reverse together at full power; GP2 LT
                // still inhibits, and opposing bumpers on other pads stay a stop for collection.
                boolean intakePurgeHeld = gamepad1.right_bumper && gamepad1.left_bumper;
                // GP2 B held turns D-pad Up/Down into transfer power steps instead of hood trims (see the turret block).
                boolean transferPowerModifier = gamepad2.b;
                transferPower = TransferSubsystem.stepTransferPower(transferPower,
                        transferPowerModifier && gamepad2.dpad_up && !previousTransferPowerUp,
                        transferPowerModifier && gamepad2.dpad_down && !previousTransferPowerDown,
                        TransferSubsystem.MIN_COMPETITION_TRANSFER_POWER);
                previousTransferPowerUp = gamepad2.dpad_up;
                previousTransferPowerDown = gamepad2.dpad_down;
                transfer.setTransferPower(transferPower);
                boolean autoShotReady = false;
                // GP1 RT owns automatic yaw. With RT released, GP2 RS-X jogs the turret manually; with RT held,
                // RS-X trims the automatic yaw instead (see the turret block). Hood and RPM are always automatic.
                shot.aim = rtHeld;
                shot.controlYaw = rtHeld;
                shot.controlHood = true;
                shot.controlRpm = true;
                shot.automaticFeed = automaticFeedHeld;
                shot.manualFeed = manualFeedHeld;
                shot.inhibit = inhibitFeedHeld;
                shot.intakeForward = intakeForwardHeld;
                shot.intakeReverse = intakeReverseHeld;
                shot.reverseIntakeAndTransfer = intakePurgeHeld;
                shotPipeline.beginLoop(now, firing);

                // 3. Turret & Limelight 3A Control (supports both Gamepad 1 and Gamepad 2)
                if (turret != null) {
                    boolean currentDpadUp = gamepad2.dpad_up;
                    boolean currentDpadDown = gamepad2.dpad_down;
                    boolean currentRpmUp = gamepad2.y;
                    boolean currentRpmDown = gamepad2.a;
                    if (gamepad2.dpad_right && !previousTrimReset) aimAdjustments.reset();
                    previousTrimReset = gamepad2.dpad_right;
                    int hoodSteps = transferPowerModifier ? 0
                            : (currentDpadUp && !previousDpadUp ? 1 : 0) - (currentDpadDown && !previousDpadDown ? 1 : 0);
                    int rpmSteps = (currentRpmUp && !previousRpmUp ? 1 : 0) - (currentRpmDown && !previousRpmDown ? 1 : 0);
                    // GP2 Y/A and D-pad Up/Down are bounded automatic trims on top of the measured shot table,
                    // always available whether or not RT is held. RS-X trims yaw only while RT is held.
                    aimAdjustments.adjust(rtHeld ? gamepad2.right_stick_x : 0, dt, hoodSteps, rpmSteps);
                    previousDpadUp = currentDpadUp;
                    previousDpadDown = currentDpadDown;
                    previousRpmUp = currentRpmUp;
                    previousRpmDown = currentRpmDown;

                    if (!rtHeld && gamepad2.x && !previousHome) {
                        aimAdjustments.reset();
                        shots.cancelFieldRehomeRefinement("turret home requested");
                        turret.homeTurretAndZeroEncoder();
                    }
                    if (Math.abs(gamepad2.right_stick_x) > TurretControl.MANUAL_STICK_DEADBAND)
                        shots.cancelFieldRehomeRefinement("manual turret control");
                    previousHome = gamepad2.x;
                    turret.update();
                    turret.updateCompetitionManualYaw(gamepad2.right_stick_x, dt, rtHeld || shots.fieldRehomePending());

                    now = System.nanoTime() * 1e-9;
                    shotPipeline.aim(now, turret, shots, odometry.getSample(), aimAdjustments, shot);
                    // Write this loop's yaw target now, not on the next loop's update().
                    turret.applyYawCommand();
                    autoShotReady = shotPipeline.shotReady();
                }

                // Manual feed also works when turret hardware is unavailable.
                if (shots == null) shotPipeline.aimUnavailable(now, fallbackFiring, shot);
                shotPipeline.feed(now, firing, gate, transfer, intake, shot, true);
                ballCounter.update(now, transfer.isSensorHigh(), transfer.isFull(), firing.feeding(),
                        intake.getCommandedPower(), intake.getCurrentAmps());
                showFaultAlert(lights, now, turret, slide, odometry, firing);
                // Intake light: ball count, blinking WHITE while the shot feeds, then 0 balls (solid WHITE).
                lights.showIntake(now, ballCounter.count(), firing.feeding());
                lights.showShooter(now, firing.state(), manualFeedHeld, autoShotReady,
                        turret != null && turret.getTargetShooterRpm() > 0);
                MotionSample aimingPose = shots == null ? null : shots.pose();
                lights.showReference(turret != null && !turret.hasHomingFault(), turret != null && turret.isHomed(),
                        aimingPose != null && aimingPose.fieldReferenced && aimingPose.fresh(now, ShotPlanner.MAX_SAMPLE_AGE_SECONDS));
                // The steady rumble runs while RT aims and stops when the shot is ready (the cue to press LT).
                rumble.update(now, transfer.isFull(), rtHeld, autoShotReady, gamepad1);
                rumbleCues.update(now);
                if (rumbleCues.endgameWarning()) {
                    rumbleBlips(gamepad1, MatchClockRumble.ENDGAME_WARNING_BLIPS);
                    rumbleBlips(gamepad2, MatchClockRumble.ENDGAME_WARNING_BLIPS);
                }
                if (rumbleCues.finalWarning()) {
                    rumble(gamepad1, MatchClockRumble.FINAL_WARNING_RUMBLE_MS);
                    rumble(gamepad2, MatchClockRumble.FINAL_WARNING_RUMBLE_MS);
                }
                // 4. Driver view (most important first), optional diagnostics below, one flush per loop.
                FiringCoordinator.State firingState = firing.state();
                String shotStatus = inhibitFeedHeld ? "BLOCKED (GP2 LT)" : manualFeedHeld ? "MANUAL FEED"
                        : !rtHeld ? "AUTO HOLD (RT aims, RT + LT fires)"
                        : !automaticFeedHeld ? "AIMING (hold LT to fire)"
                        : autoShotReady ? "READY" : "WAITING FOR AIM / HOOD / RPM";
                if (firingState == FiringCoordinator.State.INHIBITED || firingState == FiringCoordinator.State.FAULT)
                    telemetry.addData("Shot", "%s | %s: %s", shotStatus, firingState, firing.reason());
                else telemetry.addData("Shot", "%s | %s", shotStatus, firingState);
                if (turret != null) turret.addDriverTelemetry(telemetry);
                else telemetry.addData("Turret", "UNAVAILABLE: %s", turretError);
                if (shots != null) shots.addDriverTelemetry(telemetry, now, rtHeld);
                else telemetry.addData("Field rehome refinement", "CORNER ONLY: turret/camera unavailable");
                odometry.addDriverTelemetry(telemetry);
                if (cornerRehome.needsAttention())
                    telemetry.addData("Corner rehome (GP2 D-pad Left)", cornerRehome.status());
                transfer.addDriverTelemetry(telemetry);
                telemetry.addData("Shot transfer power (GP2 B + D-pad Up/Down)", "%.2f", transferPower);
                telemetry.addData("Collection", "%s | intake %+.1f", intakePurgeHeld ? "PURGE: REVERSE"
                                : intakeReverseHeld ? intakeForwardHeld ? "STOPPED" : "REVERSE"
                                : intakeForwardHeld ? "FORCED FORWARD" : "AUTO",
                        intake.getCommandedPower());
                telemetry.addData("Balls (estimated)", "%d / %d", ballCounter.count(), BallCounter.CAPACITY);
                telemetry.addData("Depollinator", depollinator.isDeployedCommanded() ? "DEPLOYED" : "HOME");
                if (slide != null) slide.addDriverTelemetry(telemetry);
                else telemetry.addData(LinearSlideSubsystem.DRIVER_LABEL, "UNAVAILABLE: %s", slideError);
                lights.addWarningTelemetry(telemetry);
                loop.addRateTelemetry(telemetry);
                if (showDiagnostics) {
                    telemetry.addLine("--- DIAGNOSTICS (GP2 Back to hide) ---");
                    transfer.addStatusTelemetry(telemetry);
                    ballCounter.addTelemetry(telemetry);
                    if (shots != null) shots.addTelemetry(telemetry, now);
                    odometry.addTelemetry(telemetry);
                    telemetry.addData("Auto pose handoff", autoPose.status());
                    drivetrain.addTelemetry(telemetry);
                    intake.addTelemetry(telemetry);
                    gate.addTelemetry(telemetry);
                    transfer.addTelemetry(telemetry);
                    depollinator.addTelemetry(telemetry);
                    if (slide != null) slide.addTelemetry(telemetry);
                    lights.addTelemetry(telemetry);
                    rumble.addTelemetry(telemetry);
                    if (turret != null) turret.addTelemetry(telemetry);
                    loop.addTelemetry(telemetry);
                }
                telemetry.update();
            }
        } finally {
            RobotShutdown.stopAll(drivetrain::stop, intake == null ? null : intake::stop,
                    transfer == null ? null : transfer::stop, gate == null ? null : gate::close,
                    turret == null ? null : turret::stop, lights == null ? null : lights::stop,
                    slide == null ? null : slide::stop, () -> DriverRumble.stop(gamepad1));
        }
    }

    /** Rumble is only a driver cue: a failed call must never stop the match OpMode. */
    private static void rumble(Gamepad gamepad, int milliseconds) {
        try { gamepad.rumble(milliseconds); } catch (RuntimeException ignored) { }
    }

    private static void rumbleBlips(Gamepad gamepad, int count) {
        try { gamepad.rumbleBlips(count); } catch (RuntimeException ignored) { }
    }

}
