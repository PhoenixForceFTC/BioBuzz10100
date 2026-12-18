package org.firstinspires.ftc.teamcode;

import java.util.ArrayList;
import java.util.List;

/**
 * Bench hive localization: Pinpoint odometry tracks the chassis between camera frames, and the turret
 * Limelight localizes it on the field from any mapped raised hive tag. The selected hive only chooses
 * the opening the reported range is measured to, so the bench can localize from one hive while checking
 * the range to another.
 *
 * <p>Acquisition, drift correction and re-localization use {@link PoseHistory}'s validated paths, so the
 * bench pose is the same one the competition TeleOp would aim from. The turret stays under manual
 * control: nothing here commands yaw, hood or flywheel.
 */
public final class HiveLocalizer {
    /** The camera must have confirmed the pose this recently for the reference light to show GREEN. */
    public static final double CAMERA_CONFIRM_SECONDS = 2.0;
    private final PoseHistory history = new PoseHistory();
    private final ShooterMount mount;
    private GoalTarget target;
    private MotionSample pose;
    private double lastFrame = Double.NEGATIVE_INFINITY, lastCorrection = Double.NEGATIVE_INFINITY;
    private boolean previousHomed;
    private String status = "Waiting for camera";

    public HiveLocalizer(GoalTarget target, ShooterMount mount) {
        if (target == null || mount == null) throw new IllegalArgumentException("Hive localization needs a hive and camera mount");
        this.target = target;
        this.mount = mount;
    }

    /** Selected hive: the opening the reported range is measured to. */
    public GoalTarget target() { return target; }

    /** A new hive keeps the established field reference and odometry pose; the next camera frame is used. */
    public void select(GoalTarget next) {
        if (next == null || next.alliance == null || next.side == null) throw new IllegalArgumentException("Invalid hive");
        if (next.identity().equals(target.identity())) return;
        target = next;
        history.invalidateObservation(false);
        lastFrame = Double.NEGATIVE_INFINITY;
        status = "Hive changed; awaiting camera observation";
    }

    /** One odometry sample and the turret camera's latest result, once per loop. */
    public void update(double now, MotionSample sample, double turretYawDegrees, LimelightObservation observation,
                       boolean turretHomed, String homingStatus) {
        update(now, sample, turretYawDegrees,
                observation == null ? Double.NaN : observation.frame,
                observation == null ? Double.NaN : observation.captureTime,
                observation == null ? null : observation.tags,
                observation == null ? "No camera result" : observation.rejectionReason,
                turretHomed, homingStatus);
    }

    /**
     * SDK-free form used by unit tests and by callers that already unpacked the camera result.
     * {@code cameraTags} may be null or empty when nothing usable was detected.
     */
    public void update(double now, MotionSample sample, double turretYawDegrees,
                       double cameraFrame, double cameraCapture, List<TagObservation> cameraTags,
                       String cameraRejection, boolean turretHomed, String homingStatus) {
        if (turretHomed != previousHomed) {
            // A rehome moves the turret encoder zero; capture-time yaw history is no longer comparable.
            history.invalidateObservation(true);
            lastFrame = Double.NEGATIVE_INFINITY;
            previousHomed = turretHomed;
            status = "Turret reference changed; awaiting camera observation";
        }
        if (sample != null && Double.isFinite(turretYawDegrees)) history.add(sample, Math.toRadians(turretYawDegrees));
        pose = history.current(now);
        if (!ShootingConfiguration.FIELD_RELOCALIZATION_ENABLED) {
            status = "Field relocalization disabled by configuration"; return;
        }
        if (!ShootingConfiguration.LEVEL_CHASSIS_ASSUMED) { status = "Requires a level chassis"; return; }
        if (!mount.measured) { status = "Camera mount unmeasured"; return; }
        if (!turretHomed) { status = "Waiting: turret not homed (" + homingStatus + ")"; return; }
        if (sample == null) { status = "Waiting: no Pinpoint"; return; }
        if (!sample.fresh(now, ShotPlanner.MAX_SAMPLE_AGE_SECONDS)) {
            status = "Waiting: Pinpoint not ready / stale (" + sample.status + ")"; return;
        }
        if (!RobotMath.finite(cameraFrame, cameraCapture)) { status = "Waiting: no camera frame"; return; }
        if (cameraRejection != null) { status = "Waiting: " + cameraRejection; return; }
        if (now < cameraCapture || now - cameraCapture > PoseHistory.MAX_OBSERVATION_AGE_SECONDS) {
            status = "Waiting: stale / future camera capture"; return;
        }
        if (cameraFrame <= lastFrame) return; // Same frame: keep the last decision.
        lastFrame = cameraFrame;
        boolean wasReferenced = pose != null && pose.fieldReferenced;
        // Localize from every mapped raised hive tag in view, then report the range to the selected hive.
        List<TagObservation> tags = new ArrayList<>();
        List<GoalTarget> landmarks = new ArrayList<>();
        String rejected = "No mapped hive tags in view";
        if (cameraTags != null) for (TagObservation tag : cameraTags) {
            String rejection = TeleOpFieldReference.raisedTagRejectionReason(tag, mount);
            if (rejection != null) { rejected = rejection; continue; }
            tags.add(tag);
            landmarks.add(TeleOpFieldReference.targetForTag(tag.id));
        }
        if (tags.isEmpty()) { status = "Waiting: " + rejected; return; }
        boolean fused = wasReferenced
                // Odometry owns the pose; the camera only corrects consistent drift beyond the deadband,
                // and PoseHistory limits applied corrections to one per 0.5 s.
                ? history.checkDrift3d(now, cameraFrame, cameraCapture, tags, landmarks, mount)
                : history.acquireFieldReference3d(now, cameraFrame, cameraCapture, tags, landmarks, mount);
        if (fused && (!wasReferenced || history.lastCorrectionAppliedTime() == now)) lastCorrection = now;
        status = history.reason();
        pose = history.current(now);
    }

    /** Camera-corrected field pose is fresh; odometry keeps it current between frames. */
    public boolean localized(double now) {
        MotionSample current = history.current(now);
        return current != null && current.fieldReferenced && current.fresh(now, ShotPlanner.MAX_SAMPLE_AGE_SECONDS);
    }

    /**
     * Localized and the camera has confirmed the pose within {@link #CAMERA_CONFIRM_SECONDS}. This is the
     * reference-light condition: it drops out when the camera stops seeing a hive, not only at first fix.
     */
    public boolean cameraConfirmed(double now) {
        if (!localized(now)) return false;
        double age = history.observationAge(now);
        return age >= 0 && age <= CAMERA_CONFIRM_SECONDS;
    }

    /** Latest camera-corrected pose; null until the first odometry sample. */
    public MotionSample pose() { return pose; }

    /** Acquisition / drift / re-localization decision for telemetry. */
    public String status() { return status; }

    /** Time of the last accepted camera frame (acquisition, drift or re-localization). */
    public double lastCorrectionTime() { return lastCorrection; }

    /** Age of the last accepted camera frame in seconds; positive infinity before the first one. */
    public double cameraAge(double now) {
        double age = history.observationAge(now);
        return age >= 0 ? age : Double.POSITIVE_INFINITY;
    }

    /**
     * The range the shot table would be indexed by for the selected hive: the turret-pivot distance to the
     * opening aim point with the muzzle offsets applied ({@link ShotPlanner#launchRangeMeters}). NaN until the
     * robot is localized. With the current mount (muzzle at the pivot) this is the plain pivot range.
     */
    public double hiveRangeMeters(double now) {
        MotionSample current = history.current(now);
        if (current == null || !current.fieldReferenced || !current.fresh(now, ShotPlanner.MAX_SAMPLE_AGE_SECONDS))
            return Double.NaN;
        return ShotPlanner.launchRangeMeters(current, target, mount);
    }
}
