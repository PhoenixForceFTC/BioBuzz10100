package org.firstinspires.ftc.teamcode;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;

/** Autonomous drivetrain subsystem. Only readSensors() performs the single Pinpoint I2C read. */
public final class PedroDrive {
    public static final double MAX_POSE_AGE_SECONDS = .1;
    /**
     * A discarded Pinpoint bulk read is not a localization fault: the goBILDA driver reports NOT_READY /
     * FAULT_BAD_READ for one cycle and keeps its last good values. A path holds still this long and resumes;
     * only a dropout longer than this is a localization fault. Deliberate tradeoff: a bus that alternates good
     * and bad reads every loop resumes each time (one braked loop per gap) instead of stopping the run; the
     * auto's "Localization gaps" telemetry makes that visible.
     */
    public static final double LOCALIZATION_GRACE_SECONDS = .25;
    /**
     * A fault also needs this many failed reads in a row. The grace is wall time, so one slow loop could spend all
     * of it: a single discarded read after that loop, or the slow loop itself, must not end the run.
     */
    public static final int LOCALIZATION_FAULT_READS = 2;
    /** The seeded start pose must read back this close; INIT is stationary, so a larger error is a lost write. */
    public static final double START_POSE_READBACK_TOLERANCE_IN = 1;
    public static final double START_POSE_READBACK_TOLERANCE_RAD = Math.toRadians(3);
    private final MecanumDrivetrain motors;
    private final PinpointOdometry odometry;
    private final PedroMecanumAdapter drivetrain;
    private final ForesightConfig config = PedroConfiguration.create();
    private final Follower follower;
    private Pose pendingStart;
    /** The pending start pose was written and awaits its read-back. */
    private boolean startWritten;
    private int startPoseRewrites, failedReads;
    private boolean referencePending;
    private boolean localReference, poseInitialized;
    private double updatePoseAgeSeconds = Double.NaN;
    /** Time of the last sample that passed {@link #ready(double)}; the start of a bounded dropout. */
    private double lastReadyAt = Double.NaN;

    public PedroDrive(HardwareMap map) {
        this(map, true);
    }
    public PedroDrive(HardwareMap map, boolean absoluteStartReference) {
        this(map, absoluteStartReference, PedroConfiguration.MAX_WHEEL_POWER, false);
    }
    /**
     * Path-planner autos. maxWheelPower: per-wheel power cap (0..1]. Paths are also limited to the speed that cap
     * allows (maxWheelPower x the tuned top speed): with speed 1.0 under a 0.35 cap, Foresight planned a ~70 in/s
     * profile the capped wheels could not follow, and the robot overshot sideways without settling (2026-11-19).
     */
    public PedroDrive(HardwareMap map, boolean absoluteStartReference, double maxWheelPower) {
        this(map, absoluteStartReference, maxWheelPower, true);
    }
    private PedroDrive(HardwareMap map, boolean absoluteStartReference, double maxWheelPower, boolean limitSpeedToCap) {
        if (!(maxWheelPower > 0 && maxWheelPower <= 1)) throw new IllegalArgumentException("Wheel power cap must be in (0, 1]");
        if (limitSpeedToCap && maxWheelPower < 1)
            config.maxVelocityConstraint.set(maxWheelPower * PedroConfiguration.MAX_FORWARD_VELOCITY_IN_PER_SEC);
        localReference = !absoluteStartReference;
        motors = new MecanumDrivetrain(map);
        motors.useOpenLoopPower();
        drivetrain = new PedroMecanumAdapter(motors, maxWheelPower);
        odometry = new PinpointOdometry(map);
        follower = new Follower(new PedroPinpointAdapter(odometry::getSample, p -> {
            if (localReference) odometry.setLocalPoseInches(p.x(), p.y(), Math.toDegrees(p.heading()));
            else odometry.setPoseInches(p.x(), p.y(), Math.toDegrees(p.heading()));
        }), drivetrain, new PedroForesight(config));
    }
    /**
     * Seeds the start pose during INIT, robot stationary. It is written once the Pinpoint's IMU reset has settled
     * (TeleOp's rule: a pose written during the reset can be lost), then must read back. The driver sends X, Y and
     * heading as three separate I2C writes and reports no failure, so one lost write would otherwise leave, for
     * example, heading 0 and send every path in the wrong direction. {@link #ready(double)} is false until then.
     */
    public void setStartPose(Pose pose) { pendingStart = pose; startWritten = false; startPoseRewrites = 0; }
    public void setFieldPose(Pose pose) {
        stop();
        if (odometry.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY)
            throw new IllegalStateException("setFieldPose requires a READY Pinpoint");
        localReference = false; poseInitialized = true;
        follower.setPose(pose); pendingStart = null; startWritten = false; referencePending = true;
    }
    public boolean idle() { return "IDLE".equals(String.valueOf(follower.mode())); }
    public void readSensors() {
        odometry.update();
        referencePending = false;
        if (pendingStart != null && odometry.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY) {
            if (startWritten && readsBack(pendingStart, sample())) {
                pendingStart = null; startWritten = false; poseInitialized = true;
            } else if (odometry.isSettled(sample().time)) {
                if (startWritten) startPoseRewrites++;
                follower.setPose(pendingStart); startWritten = true; referencePending = true;
            }
        }
        follower.localizer.update(); // Cached sample only, no I2C.
        if (ready(sample().time)) { lastReadyAt = sample().time; failedReads = 0; }
        else failedReads++;
    }
    private static boolean readsBack(Pose expected, MotionSample s) {
        double scale = PedroConfiguration.INCHES_PER_METER;
        return Math.hypot(s.x * scale - expected.x(), s.y * scale - expected.y()) <= START_POSE_READBACK_TOLERANCE_IN
                && Math.abs(RobotMath.wrap(s.heading - expected.heading())) <= START_POSE_READBACK_TOLERANCE_RAD;
    }
    public boolean ready(double now) {
        MotionSample s = sample();
        return pendingStart == null && !referencePending && s.ready && (localReference ? poseInitialized : s.fieldReferenced)
                && now >= s.time && now - s.time <= MAX_POSE_AGE_SECONDS
                && RobotMath.finite(s.x, s.y, s.heading, s.vx, s.vy, s.omega);
    }
    /**
     * Not ready now, but a usable pose was read within {@link #LOCALIZATION_GRACE_SECONDS}, or fewer than
     * {@link #LOCALIZATION_FAULT_READS} reads in a row have failed (a slow loop used up the grace). Hold the wheels
     * and retry instead of declaring a localization fault.
     */
    public boolean localizationRecovering(double now) {
        return !ready(now) && Double.isFinite(lastReadyAt) && now >= lastReadyAt
                && (now - lastReadyAt <= LOCALIZATION_GRACE_SECONDS || failedReads < LOCALIZATION_FAULT_READS);
    }
    /** Why {@link #ready(double)} is false, for the Driver Station fault text and auto telemetry. */
    public String localizationProblem(double now) {
        MotionSample s = sample();
        if (s.ready && pendingStart != null) return startPoseRewrites > 0
                ? "the start pose does not read back, rewritten " + startPoseRewrites + " times"
                : "the start pose is not confirmed yet";
        if (s.ready && referencePending) return "a pose write has not been sampled yet";
        if (!s.ready) return s.time > 0
                ? "status " + s.status + ", no READY sample for " + seconds(now - s.time) + " s"
                : "never READY (status " + s.status + ")";
        if (localReference ? !poseInitialized : !s.fieldReferenced) return "the pose has no field reference";
        if (!RobotMath.finite(s.x, s.y, s.heading, s.vx, s.vy, s.omega)) return "the sample is not finite";
        return "the pose is " + seconds(now - s.time) + " s old (limit " + seconds(MAX_POSE_AGE_SECONDS) + " s)";
    }
    private static String seconds(double value) {
        return String.format(java.util.Locale.US, "%.2f", Math.max(0, value));
    }
    /** Hold the wheels without ending the follower's path (a transient localization gap must not cancel it). */
    public void brakeInPlace() { drivetrain.stop(); }
    /** Pedro follow / hold step. Uses the Pinpoint sample from this loop's {@link #readSensors()} (no I2C). */
    public void update() {
        updatePoseAgeSeconds = System.nanoTime() * 1e-9 - sample().time;
        follower.update();
    }
    /**
     * The last path ended and Pedro's end-of-path hold converged (within the PedroConfiguration end tolerances) or
     * its timeout ran out: {@code Follower.isBusy()} is false. Also true while the follower is idle (stopped, zero
     * power). This is the completion rule master's AutoDriver used; {@code !following()} alone is the parametric
     * path end, where the robot may still be moving.
     */
    public boolean settled() { return follower.idle() || (!follower.following() && !follower.isBusy()); }
    /** Age of the Pinpoint sample when Pedro last used it (s): the drive's sensor-to-command latency. */
    public double updatePoseAgeSeconds() { return updatePoseAgeSeconds; }
    public MotionSample sample() { return odometry.getSample(); }
    /** Pinpoint device fault from the last read (TeleOp's fault-light input). */
    public boolean hasDeviceFault() { return odometry.hasDeviceFault(); }
    public Follower follower() { return follower; }
    public Path atSpeed(Path path, double fraction) { return path.with(config.setPathSpeed(fraction)); }
    /** Foresight settings, for per-path modifiers such as {@code config().maxAccelerationConstraint.at(a)}. */
    public ForesightConfig config() { return config; }
    public void stop() { follower.stop(); drivetrain.stop(); }
    public void addTelemetry(Telemetry telemetry) {
        motors.addConfigurationTelemetry(telemetry);
        telemetry.addData("Pedro v3", "%s | tuning %s", follower.mode(), PedroConfiguration.TUNING_VERIFIED ? "VERIFIED" : "REQUIRED");
        telemetry.addData("Pedro pose (in, deg)", "%.2f, %.2f | %.1f", follower.pose().x(), follower.pose().y(), Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Pedro velocity (in/s, rad/s)", "%.1f, %.1f | %.2f", follower.velocity().vx, follower.velocity().vy, follower.velocity().omega);
        if (pendingStart != null) telemetry.addData("Start pose", "NOT CONFIRMED: %s", localizationProblem(System.nanoTime() * 1e-9));
        else if (startPoseRewrites > 0) telemetry.addData("Start pose",
                "confirmed after %d lost writes: check the Pinpoint I2C cable", startPoseRewrites);
        telemetry.addData("Pose reference / age (s)", "%d | %s | %.3f", sample().referenceId,
                sample().fieldReferenced, System.nanoTime() * 1e-9 - sample().time);
        telemetry.addData("Pose age at Pedro update (ms)", "%.1f", updatePoseAgeSeconds * 1000);
    }
}
