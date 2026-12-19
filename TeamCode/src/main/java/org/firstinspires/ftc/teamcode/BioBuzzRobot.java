package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import org.horizon36596.zenith.ivy.AutoFromFile;
import org.horizon36596.zenith.ivy.ZenithRobot;
import org.horizon36596.zenith.AutoFile;
import org.horizon36596.zenith.ivy.NamedCommands;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/** Shared Pedro + Ivy lifecycle. Commands use cached sensors and a single output coordinator. */
public final class BioBuzzRobot implements ZenithRobot {
    private final TurretSubsystem.Alliance selectedAlliance;
    private final java.util.function.LongSupplier clock;
    final AutonomousProfile profile;
    final AutonomousOutputCoordinator outputs = new AutonomousOutputCoordinator();
    TurretSubsystem.Alliance alliance;
    private RobotLoop loop;
    PedroDrive drive;
    IntakeSubsystem intake;
    TransferSubsystem transfer;
    GateSubsystem gate;
    DepollinatorSubsystem depollinator;
    TurretSubsystem turret;
    /** Optional like TeleOp's (shot blocker fixed to it): null when not configured; slide commands then fail at INIT. */
    LinearSlideSubsystem slide;
    /** TeleOp's three status lights (FULL_ROBOT); missing lights are reported, never fatal. */
    RobotStatusLights lights;
    final BallCounter ballCounter = new BallCounter();
    private RobotStatusLights.Color lightsColor = RobotStatusLights.Color.OFF;
    private double lightsUntil = Double.NEGATIVE_INFINITY;
    /** A {@code relocalize} step wrote a tag-refined pose into Pinpoint during the route. */
    boolean routeRelocalized;
    ShotCoordinator shots;
    FiringCoordinator firing;
    PollenVision vision;
    PollenVision.Snapshot pollenSnapshot;
    boolean running;
    boolean hasStarted;   // package-private so tests can set the match clock
    long started;
    String collectionStatus = "Idle";
    private String activeStep = "INIT", outcome = "NONE", outcomeReason = "No bounded action completed", outcomeStep = "INIT";
    /** Localization gaps absorbed by {@link PedroDrive#LOCALIZATION_GRACE_SECONDS}; reported in telemetry. */
    private int localizationGaps;
    private String localizationGapNote = "";
    private boolean inLocalizationGap;
    private double outcomeAt;
    private boolean terminalOutcome;
    private final Map<String, String> conditionWaits = new HashMap<>();
    public static final double MATCH_TIME_LOW_SECONDS = 5;
    /**
     * START re-reads the Pinpoint for at most this long (robot still stationary) when the last INIT sample is not
     * usable: an early START during the IMU reset, one discarded read, or an INIT loop slower than the pose age limit.
     */
    public static final double START_POSE_WAIT_SECONDS = 1.5;
    /**
     * Seed the authored start pose, refine it from hive tags during INIT and correct the aiming pose from
     * tags during the route (doc/MatchAutonomousPlanCycle.md). False restores odometry-only autonomous.
     */
    public static final boolean TAG_RELOCALIZATION_ENABLED = true;
    final AutoStartRelocalization relocalization = new AutoStartRelocalization();
    /**
     * Every full-robot auto ends with the turret and depollinator at home: once the routine finishes or the global
     * deadline stops it, the OpMode stays alive at most this long (drive and feed already stopped) while the servos
     * travel. Matches the depollinator's settle estimate.
     */
    public static final double END_HOMING_SECONDS = DepollinatorSubsystem.SETTLE_ESTIMATE_SECONDS;
    /** Match-clock limit for that travel, inside the 30 s autonomous period. */
    public static final double END_HOMING_LATEST_SECONDS = 29.75;
    /** The turret counts as back at home within this much of it (the encoder correction margin). */
    static final double END_HOMING_TOLERANCE_DEG = TurretControl.ENCODER_CORRECTION_MARGIN_DEG;
    /**
     * The OpMode also waits, inside the same limits, until the braked robot is below both speeds, so the pose saved
     * for TeleOp is where it stopped and not where it was still coasting. STARTING VALUES.
     */
    static final double END_REST_SPEED_METERS_PER_SECOND = .02, END_REST_TURN_RADIANS_PER_SECOND = .05;
    private boolean endHoming, endPoseLost;
    private double endHomingSince;

    public BioBuzzRobot() { this(null, AutonomousProfile.FULL_ROBOT); }
    public BioBuzzRobot(TurretSubsystem.Alliance alliance) { this(alliance, AutonomousProfile.FULL_ROBOT); }
    private BioBuzzRobot(TurretSubsystem.Alliance alliance, AutonomousProfile profile) {
        this(alliance, profile, System::nanoTime);
    }
    BioBuzzRobot(TurretSubsystem.Alliance alliance, AutonomousProfile profile, java.util.function.LongSupplier clock) {
        selectedAlliance = alliance; this.profile = profile; this.clock = clock;
    }
    /**
     * The autonomous shot coordinator with the final TeleOp's feed policy (continuous, gate and transfer together),
     * as PlannerRobot does: the AUTONOMOUS_* aim modes alone would give the older timed
     * {@code ShootingConfiguration.firing()}. Shared with the tests so they run the production wiring.
     */
    static ShotCoordinator createShotCoordinator(TurretSubsystem turret, TurretSubsystem.Alliance alliance) {
        return new ShotCoordinator(turret, TeleOpFieldReference.target(alliance, TurretSubsystem.HiveSide.AUDIENCE),
                ShootingConfiguration.MOUNT, ShootingConfiguration.PROFILE, CompetitionFeedController.firing(),
                TAG_RELOCALIZATION_ENABLED ? ShotCoordinator.AimMode.AUTONOMOUS_RELOCALIZING
                        : ShotCoordinator.AimMode.AUTONOMOUS_ODOMETRY);
    }

    public static BioBuzzRobot pollenTest() { return new BioBuzzRobot(null, AutonomousProfile.POLLEN_TEST); }

    @Override public void init(AutoFromFile opMode) {
        AutoPoseHandoff.clear(); // An older run's pose must never reach the next TeleOp.
        observeSteps(opMode.spec().steps);
        alliance = selectedAlliance != null ? selectedAlliance : TurretSubsystem.Alliance.valueOf(opMode.spec().alliance);
        try {
            loop = new RobotLoop(opMode.hardwareMap);
            drive = new PedroDrive(opMode.hardwareMap, profile != AutonomousProfile.POLLEN_TEST);
            intake = new IntakeSubsystem(opMode.hardwareMap);
            transfer = new TransferSubsystem(opMode.hardwareMap);
            gate = new GateSubsystem(opMode.hardwareMap, this::now);
            if (profile == AutonomousProfile.FULL_ROBOT) {
                depollinator = new DepollinatorSubsystem(opMode.hardwareMap, this::now);
                turret = new TurretSubsystem(opMode.hardwareMap, true, this::now);
                CompetitionShotPipeline.configureTurret(turret); // TeleOp's flywheel controller and encoder correction
                shots = createShotCoordinator(turret, alliance);
                lights = new RobotStatusLights(opMode.hardwareMap);
                // Optional like TeleOp: an unwired slide must not stop the auto unless a routine uses it.
                try { slide = new LinearSlideSubsystem(opMode.hardwareMap, this::now); }
                catch (RuntimeException e) { slide = null; opMode.telemetry.addData("Linear slide unavailable", e.getMessage()); }
            }
            firing = shots == null ? CompetitionFeedController.firing() : shots.firing();
            // Camera is optional for planned paths; camera-dependent factories fail during INIT.
            try {
                if (opMode.hardwareMap.tryGet(org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName.class,
                        PollenVision.HW_WEBCAM) != null) vision = new PollenVision(opMode.hardwareMap);
                else opMode.telemetry.addLine("Pollen camera not configured; camera actions unavailable.");
            }
            catch (RuntimeException e) { opMode.telemetry.addData("Pollen camera unavailable", e.getMessage()); }
        } catch (RuntimeException failure) {
            try { terminalStop(); } catch (RuntimeException cleanup) { failure.addSuppressed(cleanup); }
            throw failure;
        }
    }
    @Override public void registerCommands(AutoFromFile opMode) { new AutonomousCommands(this).register(); }
    double now() { return nanoTime() * 1e-9; }
    @Override public long nanoTime() { return clock.getAsLong(); }
    /** Seconds since START (0 before it): the match clock the time guards read. */
    double elapsedSeconds() { return hasStarted ? (nanoTime() - started) * 1e-9 : 0; }
    double remainingSeconds() { return hasStarted ? Math.max(0, PedroConfiguration.MAX_AUTONOMOUS_SECONDS - (nanoTime() - started) * 1e-9) : PedroConfiguration.MAX_AUTONOMOUS_SECONDS; }
    void outcome(String result, String reason) {
        if (terminalOutcome) return;
        outcome = result; outcomeReason = reason; outcomeAt = now(); outcomeStep = activeStep;
    }
    /** Shutdown end hooks must not replace the fault/deadline that caused cancellation. */
    void terminalOutcome(String result, String reason) {
        outcome(result, reason); terminalOutcome = true;
    }
    void observeSteps(List<AutoFile.Step> steps) {
        for (AutoFile.Step step : steps) {
            if (step instanceof AutoFile.WaitStep && ((AutoFile.WaitStep) step).until != null)
                conditionWaits.put(step.id, ((AutoFile.WaitStep) step).until);
            if (step instanceof AutoFile.SequenceStep) observeSteps(((AutoFile.SequenceStep) step).steps);
            if (step instanceof AutoFile.ParallelStep) observeSteps(((AutoFile.ParallelStep) step).steps);
            if (step instanceof AutoFile.BranchStep) {
                observeSteps(((AutoFile.BranchStep) step).then);
                observeSteps(((AutoFile.BranchStep) step).otherwise);
            }
        }
    }
    boolean commandFailed() { return !outcome.equals("NONE") && !outcome.equals("SUCCESS"); }
    String lastOutcome() { return outcome; }
    String lastOutcomeReason() { return outcomeReason; }
    @Override public Command step(String id, Command command) {
        return new CommandBuilder().requiring(command.requirements()).setPriority(command.priority())
                .setInterruptedBehavior(command.interruptedBehavior()).setBlockedBehavior(command.blockedBehavior())
                .setConflictBehavior(command.conflictBehavior())
                .setStart(() -> { activeStep = id; command.start(); })
                .setExecute(() -> { activeStep = id; command.execute(); }).setDone(command::done)
                .setEnd(reason -> {
                    activeStep = id; command.end(reason);
                    String condition = conditionWaits.get(id);
                    if (condition != null) {
                        boolean satisfied = NamedCommands.condition(condition).getAsBoolean();
                        outcome(reason != EndCondition.NATURALLY ? "CANCELLED" : satisfied ? "SUCCESS" : "TIMEOUT",
                                "Condition wait: " + condition);
                    }
                });
    }
    @Override public Follower follower() { return drive.follower(); }
    @Override public Object drive() { return drive; }
    @Override public String runningAlliance() { return alliance.name(); }
    @Override public Pose mirror(Pose p) { return new Pose(-p.x(), -p.y(), p.heading() + Math.PI); }
    @Override public Path atSpeed(Path path, double fraction) { return drive.atSpeed(path, fraction); }
    @Override public void setStartPose(Pose pose) { drive.setStartPose(pose); }
    private void readSensors() {
        loop.begin(); drive.readSensors();
        transfer.readSensors(now());
        if (turret != null) turret.update(now());
        pollenSnapshot = vision == null ? null : vision.snapshot(nanoTime());
    }
    @Override public void initLoop(AutoFromFile opMode) {
        readSensors();
        relocalizeStart();
        if (turret != null) turret.applyYawCommand(now()); // Same-loop write of the refinement's look yaw.
        if (slide != null) slide.trackWithoutDriving(); // INIT = slide fully down (TeleOp rule); stays unpowered.
        updateLights(now());
        opMode.telemetry.addLine("Keep robot stationary during Pinpoint calibration.");
        if (profile == AutonomousProfile.FULL_ROBOT) opMode.telemetry.addLine("Slide must be fully down now (INIT = slide zero).");
        if (shots != null && TAG_RELOCALIZATION_ENABLED) {
            opMode.telemetry.addData("Start relocalization", relocalization.status());
            if (relocalization.checkPlacement()) opMode.telemetry.addData("CHECK PLACEMENT",
                    "hive tags disagree with the authored start pose by more than %.0f in",
                    FieldRehomeRefinement.MAX_CORRECTION_METERS * PedroConfiguration.INCHES_PER_METER);
        }
        opMode.telemetry.addData("Autonomous hardware profile", profile);
        drive.addTelemetry(opMode.telemetry);
        if (turret != null) turret.addTelemetry(opMode.telemetry);
        if (vision != null) vision.addTelemetry(opMode.telemetry);
        loop.addTelemetry(opMode.telemetry);
    }
    /**
     * INIT only, robot stationary: the authored start pose is already seeded (Ivy calls setStartPose once in
     * INIT). Look at the cell raised at the start on this half and refine; on success write the refined pose
     * into Pinpoint once so paths and aim agree. Otherwise keep the start pose and retry until START.
     */
    void relocalizeStart() {
        if (shots == null || !TAG_RELOCALIZATION_ENABLED) return;
        double t = now();
        boolean poseReady = drive.ready(t);
        MotionSample seeded = poseReady ? drive.sample() : null;
        shots.updatePose(t, seeded);
        switch (relocalization.update(turret.isHomed(), poseReady, shots.fieldRehomePending(), shots.fieldRehomeStatus())) {
            case REQUEST_REFINEMENT:
                shots.requestFieldRehomeRefinement(t, AutoStartRelocalization.landmarkFor(seeded.y));
                break;
            case APPLY_REFINED_POSE:
                MotionSample refined = shots.pose();
                drive.setFieldPose(pedroPose(refined));
                relocalization.applied(Math.hypot(refined.x - seeded.x, refined.y - seeded.y) * PedroConfiguration.INCHES_PER_METER);
                break;
            default:
                break;
        }
    }
    /** Field-frame sample (m, rad) to Pedro's field pose (in, rad); same axes, no alliance transform. */
    static Pose pedroPose(MotionSample sample) {
        double scale = PedroConfiguration.INCHES_PER_METER;
        return new Pose(sample.x * scale, sample.y * scale, sample.heading);
    }
    @Override public void onStart(AutoFromFile opMode) {
        // A refinement still collecting frames would inhibit shooting; START ends it (the start pose stays).
        if (shots != null) shots.cancelFieldRehomeRefinement("START before the refinement finished");
        if (!PedroConfiguration.TUNING_VERIFIED) throw new IllegalStateException("Measure and verify PedroConfiguration before running autonomous; use Test: Pedro Drive");
        long waitStarted = System.nanoTime();
        while (!drive.ready(now()) && !opMode.isStopRequested()
                && (System.nanoTime() - waitStarted) * 1e-9 < START_POSE_WAIT_SECONDS) {
            readSensors(); Thread.yield();
        }
        if (!drive.ready(now())) throw new IllegalStateException("Pinpoint has no READY, fresh autonomous start pose ("
                + drive.localizationProblem(now()) + ")");
        started = nanoTime(); hasStarted = running = true;
    }
    @Override public void periodic(AutoFromFile opMode) {
        readSensors();
        if (endHoming) {
            saveEndPose();
            if (endHomingDone()) opMode.requestOpModeStop();
            return;
        }
        // Before the localization check, so a run held in a localization gap still ends on time.
        if (remainingSeconds() <= 0) { terminalOutcome("TIMEOUT", "Global autonomous deadline"); finish(opMode); return; }
        if (!drive.ready(now())) {
            String problem = drive.localizationProblem(now());
            if (drive.localizationRecovering(now())) {
                // One discarded Pinpoint read (the driver reports NOT_READY / FAULT_BAD_READ for a cycle and
                // keeps its last good values) must not end the run. Hold the wheels, skip this loop's follower
                // update, and resume on the next READY sample. A gap counts once however many loops it spans;
                // a real dropout still faults below.
                if (!inLocalizationGap) localizationGaps++;
                inLocalizationGap = true; localizationGapNote = problem;
                drive.brakeInPlace();
                return;
            }
            AutoPoseHandoff.clear(); // A pose from before a localization fault is not trustworthy for TeleOp.
            terminalOutcome("FAULT", "Pinpoint localization unavailable or stale (" + problem + ")");
            IllegalStateException failure = new IllegalStateException(outcomeReason);
            try { stopOutputs(); } catch (RuntimeException cleanup) { failure.addSuppressed(cleanup); }
            throw failure;
        }
        inLocalizationGap = false;
        // Field-referenced routes only (a cleared-area local start is ignored); TeleOp may start from it.
        AutoPoseHandoff.save(alliance, drive.sample());
        drive.update();
    }
    @Override public void afterLoop(AutoFromFile opMode) {
        if (running && !Scheduler.isScheduled(opMode.routine())) finish(opMode);
        if (running) outputs.apply(now(), drive.ready(now()) ? drive.sample() : null, turret, shots, firing, gate, transfer, intake);
        else if (turret != null) turret.applyYawCommand(now());
        // The slide controller runs every loop after START (TeleOp: slide.update()), so a move finishes and holds.
        if (slide != null && hasStarted) slide.update();
        updateLights(now());
        drive.addTelemetry(opMode.telemetry);
        opMode.telemetry.addData("Routine / profile", "%s | %s", opMode.spec().name, profile);
        opMode.telemetry.addData("Autonomous step / remaining (s)", "%s | %.2f", activeStep, remainingSeconds());
        opMode.telemetry.addData("Last bounded action", "%s | %s | %s | %.3f s", outcomeStep, outcome, outcomeReason, outcomeAt);
        if (localizationGaps > 0) opMode.telemetry.addData("Localization gaps",
                "%d | last: %s", localizationGaps, localizationGapNote);
        opMode.telemetry.addData("Output modes yaw / hood / flywheel", "%s / %s / %s", outputs.yawMode(), outputs.hoodMode(), outputs.flywheelMode());
        opMode.telemetry.addData("Feed inhibited", outputs.inhibited());
        if (turret != null) opMode.telemetry.addData("Targets yaw / hood / flywheel (deg, deg down, RPM)",
                "%.1f / %.1f / %.0f", turret.getTargetYawDegrees(), turret.getTargetPitchDegrees(), turret.getTargetShooterRpm());
        opMode.telemetry.addData("Pollen navigation test", collectionStatus);
        transfer.addTelemetry(opMode.telemetry, now()); gate.addTelemetry(opMode.telemetry);
        ballCounter.addTelemetry(opMode.telemetry);
        if (depollinator != null) depollinator.addTelemetry(opMode.telemetry);
        if (slide != null) slide.addDriverTelemetry(opMode.telemetry);
        else if (profile == AutonomousProfile.FULL_ROBOT) opMode.telemetry.addData("Slide", "NOT CONFIGURED (slide steps rejected at INIT)");
        if (lights != null) lights.addWarningTelemetry(opMode.telemetry);
        if (shots != null) shots.addTelemetry(opMode.telemetry, now());
        if (vision != null) vision.addTelemetry(opMode.telemetry);
        loop.addTelemetry(opMode.telemetry); opMode.telemetry.update();
    }
    private void finish(AutoFromFile opMode) {
        running = false;
        try { RobotShutdown.stopAll(() -> Scheduler.cancel(opMode.routine()), this::stopOutputs, this::startEndHoming); }
        catch (RuntimeException | Error failure) { opMode.requestOpModeStop(); throw failure; }
        if (endHomingDone()) opMode.requestOpModeStop();
    }
    /** After {@link #stopOutputs}: only the turret yaw and depollinator servos move from here. */
    private void startEndHoming() {
        endHoming = true; endHomingSince = now();
        RobotShutdown.stopAll(
                depollinator == null || !depollinator.isDeployedCommanded() ? null : depollinator::home,
                turret == null ? null : () -> {
                    // A valid reference only needs to travel back; re-zeroing is for a turret that lost it.
                    if (turret.isHomed()) turret.setTargetYawDegrees(TurretSubsystem.ROTATION_HOME_ANGLE_DEG);
                    else turret.homeTurretAndZeroEncoder(now());
                });
    }
    /** Same rule as during the route: a dropout longer than the grace makes the pose untrustworthy for TeleOp. */
    private void saveEndPose() {
        if (!drive.ready(now()) && !drive.localizationRecovering(now())) endPoseLost = true;
        if (endPoseLost) AutoPoseHandoff.clear();
        else if (drive.ready(now())) AutoPoseHandoff.save(alliance, drive.sample());
    }
    private boolean atRest() {
        MotionSample s = drive.sample();
        return drive.ready(now()) && Math.hypot(s.vx, s.vy) <= END_REST_SPEED_METERS_PER_SECOND
                && Math.abs(s.omega) <= END_REST_TURN_RADIANS_PER_SECOND;
    }
    private boolean endHomingDone() {
        if (now() - endHomingSince >= END_HOMING_SECONDS || elapsedSeconds() >= END_HOMING_LATEST_SECONDS) return true;
        if (!atRest()) return false;
        boolean turretHome = turret == null || (turret.isHomed() && Math.abs(turret.getEncoderAngleDegrees()
                - TurretSubsystem.ROTATION_HOME_ANGLE_DEG) <= END_HOMING_TOLERANCE_DEG);
        return turretHome && (depollinator == null || depollinator.isSettledEstimated());
    }
    /**
     * In-routine stop retains references and positional posture; it is resumable. The slide keeps its commanded
     * end (posture, like the depollinator); a {@code lightsShow} color is cleared back to TeleOp's colors.
     */
    void stopOutputs() {
        outputs.stopAll();
        lightsUntil = Double.NEGATIVE_INFINITY;
        RobotShutdown.stopAll(firing == null ? null : () -> firing.stop(now()),
                drive == null ? null : drive::stop, intake == null ? null : intake::stop,
                transfer == null ? null : transfer::pause, gate == null ? null : gate::close,
                turret == null ? null : turret::holdYaw, turret == null ? null : turret::stopShooter);
    }
    private void terminalStop() {
        running = false;
        RobotShutdown.stopAll(this::stopOutputs, turret == null ? null : turret::stop,
                slide == null ? null : slide::stop, lights == null ? null : lights::stop,
                vision == null ? null : vision::close);
    }

    // ---- linear slide (TeleOp GP2 stick clicks): the shot blocker is fixed to it ----
    /** At its commanded end (UP / DOWN) or faulted; false when not configured. */
    boolean slideSettled() {
        if (slide == null) return false;
        LinearSlideController.State s = slide.getState();
        return s == LinearSlideController.State.FAULT
                || s == (slide.isUpCommanded() ? LinearSlideController.State.UP : LinearSlideController.State.DOWN);
    }
    boolean slideFault() { return slide != null && slide.getState() == LinearSlideController.State.FAULT; }

    // ---- status lights: TeleOp's colors every loop, or one lightsShow color on all three for a while ----
    void showLights(RobotStatusLights.Color color, double seconds) {
        lightsColor = color; lightsUntil = now() + Math.max(0, seconds);
    }
    /** TeleOp's light rules: a new fault blinks all three red first, then intake / shooter / reference colors. */
    void updateLights(double now) {
        if (lights == null) return;
        lights.showFaultAlert(now, turret != null && turret.hasHomingFault(), slideFault(),
                drive != null && drive.hasDeviceFault(),
                hasStarted && firing != null && firing.state() == FiringCoordinator.State.FAULT);
        // Keep sampling even while a lightsShow override owns the LEDs: a dropped edge would undercount.
        if (hasStarted) {
            ballCounter.update(now, transfer.isSensorHigh(), transfer.isFull(), firing.feeding(),
                    intake.getCommandedPower(), intake.getCurrentAmps());
        }
        if (now < lightsUntil) {
            if (!lights.isFaultAlerting()) for (int i = 0; i < 3; i++) lights.set(i, lightsColor);
            return;
        }
        if (hasStarted) {
            lights.showIntake(now, ballCounter.count(), firing.feeding());
            lights.showShooter(now, firing.state(), outputs.manualFeed(),
                    shots != null && outputs.aiming() && shots.automaticTrackingReady(),
                    turret != null && turret.getTargetShooterRpm() > 0);
        }
        MotionSample pose = shots != null && shots.pose() != null ? shots.pose() : drive.ready(now) ? drive.sample() : null;
        lights.showReference(turret != null && !turret.hasHomingFault(), turret != null && turret.isHomed(),
                pose != null && pose.fieldReferenced && pose.fresh(now, ShotPlanner.MAX_SAMPLE_AGE_SECONDS));
    }
    @Override public void onStop(AutoFromFile opMode) {
        running = false;
        RobotShutdown.stopAll(opMode.routine() == null ? null : () -> Scheduler.cancel(opMode.routine()), this::terminalStop);
    }
}
