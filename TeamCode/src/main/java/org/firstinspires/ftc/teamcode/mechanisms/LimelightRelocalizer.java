package org.firstinspires.ftc.teamcode.mechanisms;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.Iterator;
import java.util.List;
import java.util.Map;
import java.util.Set;

/**
 * BIOBUZZ AprilTag relocalization that corrects the Pedro follower pose directly.
 *
 * No Limelight field map is used. Each tag's position relative to the camera (camera space:
 * right, down, forward) is combined with a built-in map of the 16 HIVE tags, the camera's pitch
 * and height, the turret angle and the odometry heading to work out where the robot is.
 * With 2+ tags in view, heading is also measured from the direction between the tags, so a
 * wrong starting heading gets corrected. With one tag, odometry heading is used.
 *
 * Tag map and mount numbers come from the team's tested codebase (HiveTagGeometry, ShooterMount).
 * Tags are on the underside of the HIVE cells and only sit at the mapped height while the HIVE is
 * raised, so every tag is height-checked: a lowered or moving HIVE (or a wrong pitch/height
 * setting) is rejected instead of moving the robot.
 *
 * Rules:
 *  1. Latency: each frame is compared with where odometry said the robot was at capture time.
 *  2. Bad frames are dropped: repeated, old, tags at the wrong height, tags that disagree with
 *     each other, robot turning fast, or turret moving at capture.
 *  3. First fix: 3 agreeing frames set the pose directly (one jump).
 *  4. After that: small difference -> nothing; medium drift -> corrected after 5 agreeing frames;
 *     large difference -> needs 2+ tags per frame and 0.5 s of agreeing frames.
 *     Corrections are blended into the follower over 0.4 s.
 *
 * Loop, after drivetrain.run() (which calls follower.update()):
 *   double turretAngle = (0.25 - shooter.rotation.position) * 2 * Math.PI;  // 0 = robot-forward, CCW+
 *   reloc.update(drivetrain.follower, turretAngle);
 *   telemetry.addData("Reloc", reloc.status());
 */
public class LimelightRelocalizer {

    // ------------------------------------------------------------ robot geometry (CHECK THESE)

    /** Camera tilt above horizontal. The tested codebase uses 55 deg on this robot. */
    public static double CAMERA_PITCH_DEG = 55;
    /** Lens height above the floor, inches (codebase test mounts: 0.335 m). */
    public static double CAMERA_HEIGHT_IN = 13.2;
    /** Turret pivot ahead of robot center, inches (codebase: 0.0507 m). */
    public static double PIVOT_FWD_IN = 1.995;
    /** Lens distance from the pivot, inches (codebase: 0.0995 m). */
    public static double CAM_ARM_IN = 3.918;
    /** Direction of the lens from the pivot, relative to where the turret points.
     *  Codebase ShooterMount: the lens sits 0.0995 m BEHIND the pivot, looking the way the turret points. */
    public static double CAM_ARM_ANGLE_DEG = 180;

    /** Set true if the Limelight is mounted upside-down AND its own Orientation setting is left at normal.
     *  Upside-down flips the camera's right and down axes. Don't flip it in both places. */
    public static boolean CAMERA_UPSIDE_DOWN = true;

    // ------------------------------------------------------------ field map

    /** Codebase field frame is meters from field center, blue HIVE at +x, far side at +y.
     *  It is mapped to Pedro as (72 + x, 72 + y). If the robot's pose comes out mirrored through
     *  the field center, set this to true. */
    public static boolean ROTATE_FIELD_180 = false;

    /** Raised tag center height (HiveTagGeometry.DRAWING_TAG_HEIGHT_METERS). */
    public static final double TAG_HEIGHT_IN = 1.2676124 * 39.3701;
    /** Allowed difference between measured and mapped tag height. */
    public static double HEIGHT_TOLERANCE_IN = 3;

    // ------------------------------------------------------------ timing and thresholds

    public static int ACQUIRE_FRAMES = 3;
    public static int DRIFT_FRAMES = 5;
    public static double RELOCALIZE_SPAN_S = 0.5;
    public static double BLEND_S = 0.4;
    public static double MAX_FRAME_AGE_S = 0.25;
    public static double HISTORY_S = 1.0;
    public static double DEADBAND_IN = 1.2, DEADBAND_RAD = Math.toRadians(1.5);
    public static double LARGE_IN = 12, LARGE_RAD = Math.toRadians(10);
    /** Tags must be at least this far apart (map and view) to measure heading from them. */
    public static double MIN_TAG_SPREAD_IN = 3;
    public static double AGREE_IN = 2;
    public static double MAX_TURN_RATE_RAD_S = Math.toRadians(90);
    public static double TURRET_SETTLE_S = 0.4, TURRET_STILL_RAD = Math.toRadians(2);

    /** Tag order within each cell. Both are the reverse of the other codebase's map, from on-field tests:
     *  audience: tags 35 + 38 measured 22.0 in apart, which only fits with audience IDs increasing with x;
     *  far: with the old order the robot at (96, 120) came out mirrored through the far cell (heading 180 off). */
    public static final boolean AUDIENCE_IDS_INCREASE_WITH_X = true;
    public static final boolean FAR_IDS_INCREASE_WITH_X = false;

    private static final double M_TO_IN = 39.3701;
    private static final Map<Integer, double[]> TAGS = buildTagMap();

    /** Tag centers, field meters, from HiveTagGeometry.nominalRaisedTags (tested values). */
    private static Map<Integer, double[]> buildTagMap() {
        double[][] x = {
                FAR_IDS_INCREASE_WITH_X ? new double[]{-.48895, -.3937, -.254, -.15875}
                        : new double[]{-.15875, -.254, -.3937, -.48895},   // 30-33 red far
                AUDIENCE_IDS_INCREASE_WITH_X ? new double[]{-.48895, -.3937, -.254, -.15875}
                        : new double[]{-.15875, -.254, -.3937, -.48895},   // 34-37 red audience
                AUDIENCE_IDS_INCREASE_WITH_X ? new double[]{.15875, .254, .3937, .48895}
                        : new double[]{.48895, .3937, .254, .15875},       // 38-41 blue audience
                FAR_IDS_INCREASE_WITH_X ? new double[]{.15875, .254, .3937, .48895}
                        : new double[]{.48895, .3937, .254, .15875}};      // 42-45 blue far
        double rowY = .3138318447;
        Map<Integer, double[]> map = new HashMap<>();
        for (int row = 0; row < 4; row++) {
            double y = (row == 0 || row == 3) ? rowY : -rowY;
            for (int i = 0; i < 4; i++) map.put(30 + row * 4 + i, new double[]{x[row][i], y});
        }
        return map;
    }

    /** Mapped tag center in Pedro inches. */
    static double[] tagPedro(int id) {
        double[] m = TAGS.get(id);
        if (m == null) return null;
        double s = ROTATE_FIELD_180 ? -1 : 1;
        return new double[]{72 + s * m[0] * M_TO_IN, 72 + s * m[1] * M_TO_IN};
    }

    // ------------------------------------------------------------ types

    /** One tag as the camera saw it, camera space in inches. */
    private static final class Seen {
        final int id; final double right, down, forward;
        Seen(int id, double right, double down, double forward) {
            this.id = id; this.right = right; this.down = down; this.forward = forward;
        }
    }

    private static final class Frame {
        final double id, captureTime; final List<Seen> tags;
        Frame(double id, double captureTime, List<Seen> tags) { this.id = id; this.captureTime = captureTime; this.tags = tags; }
    }

    private static final class Sample {
        final double time, turret; final Pose odom;
        Sample(double time, Pose odom, double turret) { this.time = time; this.odom = odom; this.turret = turret; }
    }

    private final Limelight3A limelight;
    private final Set<Integer> tagIds;
    private final ArrayDeque<Sample> history = new ArrayDeque<>();
    private boolean hasFix = false;
    private Pose blendTarget;
    private double blendLeft;
    private double lastFrameId = Double.NaN;
    private Pose runOffset;
    private int runFrames;
    private double runStart;
    private boolean runLarge;
    private String status = "Waiting for tags";
    private double lastMeasuredTagHeightIn = Double.NaN;
    private double lastVisionHeadingDeg = Double.NaN;
    private String lastTagDetail = "";

    public LimelightRelocalizer(Limelight3A limelight, Set<Integer> tagIds) {
        this.limelight = limelight;
        this.tagIds = tagIds;
    }

    // ------------------------------------------------------------ public

    /** Call every loop after follower.update(). turretAngle in radians, 0 = robot-forward, CCW positive. */
    public void update(Follower f, double turretAngle) {
        double now = System.nanoTime() * 1e-9;
        double previous = history.isEmpty() ? now : history.peekLast().time;
        history.addLast(new Sample(now, f.pose(), turretAngle));
        while (now - history.peekFirst().time > HISTORY_S) history.removeFirst();

        Frame frame = fromLimelight(limelight.getLatestResult(), now);
        if (frame != null) addFrame(now, frame, f);

        stepBlend(now - previous, f);
    }

    public boolean hasFieldReference() { return hasFix; }
    public String status() { return status; }
    /** Height of the last tag seen, from the camera; should read about 49.9 in with the HIVE raised. */
    public double lastTagHeightIn() { return lastMeasuredTagHeightIn; }
    /** Robot heading measured from the tags (2+ in view), degrees, or NaN. Compare with odometry. */
    public double lastVisionHeadingDeg() { return lastVisionHeadingDeg; }
    /** Per-tag detail for the last frame checked: id, measured height, camera-relative position, implied robot x,y. */
    public String lastTagDetail() { return lastTagDetail; }

    /** Known-pose reset (robot placed at a marked spot). Discards earlier vision work. */
    public void resetTo(Follower f, Pose known) {
        f.setPose(known);
        history.clear();
        blendTarget = null;
        clearRun();
        hasFix = true;
        status = "Reset to known pose";
    }

    // ------------------------------------------------------------ camera

    private Frame fromLimelight(LLResult result, double now) {
        if (result == null || !result.isValid()) return null;
        double ageMs = result.getStaleness() + result.getCaptureLatency() + result.getTargetingLatency();
        List<Seen> tags = new ArrayList<>();
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            int id = tag.getFiducialId();
            if (!tagIds.contains(id) || !TAGS.containsKey(id)) continue;
            Pose3D p = tag.getTargetPoseCameraSpace();
            if (p == null) continue;
            Position m = p.getPosition().toUnit(DistanceUnit.METER);
            double right = m.x * M_TO_IN, down = m.y * M_TO_IN, forward = m.z * M_TO_IN;
            if (CAMERA_UPSIDE_DOWN) { right = -right; down = -down; }
            if (!(forward > 4) || !Double.isFinite(right) || !Double.isFinite(down)) continue;
            tags.add(new Seen(id, right, down, forward));
        }
        return new Frame(result.getTimestamp(), now - ageMs / 1000.0, tags);
    }

    /** Camera space (right, down, forward) -> level camera frame {forward, left, up}, inches. */
    private static double[] level(Seen t) {
        double p = Math.toRadians(CAMERA_PITCH_DEG);
        return new double[]{t.down * Math.sin(p) + t.forward * Math.cos(p), -t.right,
                -t.down * Math.cos(p) + t.forward * Math.sin(p)};
    }

    /** Camera yaw from the direction between pairs of tags (needs 2+ tags), or NaN. */
    private static double cameraYawFromTags(List<Seen> tags, List<double[]> levels) {
        double sin = 0, cos = 0;
        for (int i = 0; i < tags.size(); i++) for (int j = i + 1; j < tags.size(); j++) {
            double[] a = levels.get(i), b = levels.get(j);
            double[] ma = tagPedro(tags.get(i).id), mb = tagPedro(tags.get(j).id);
            double ox = b[0] - a[0], oy = b[1] - a[1], mx = mb[0] - ma[0], my = mb[1] - ma[1];
            double weight = Math.hypot(mx, my);
            if (weight < MIN_TAG_SPREAD_IN || Math.hypot(ox, oy) < MIN_TAG_SPREAD_IN) continue;
            double yaw = Math.atan2(my, mx) - Math.atan2(oy, ox);
            sin += weight * Math.sin(yaw); cos += weight * Math.cos(yaw);
        }
        return (sin == 0 && cos == 0) ? Double.NaN : Math.atan2(sin, cos);
    }

    /** Robot-center position from one tag, given the robot heading. */
    private static Pose robotFromTag(Seen t, double[] lv, double heading, double turret) {
        double camYaw = heading + turret;
        double c = Math.cos(camYaw), s = Math.sin(camYaw);
        double[] tag = tagPedro(t.id);
        double camX = tag[0] - (lv[0] * c - lv[1] * s);
        double camY = tag[1] - (lv[0] * s + lv[1] * c);
        double armDir = camYaw + Math.toRadians(CAM_ARM_ANGLE_DEG);
        double x = camX - CAM_ARM_IN * Math.cos(armDir) - PIVOT_FWD_IN * Math.cos(heading);
        double y = camY - CAM_ARM_IN * Math.sin(armDir) - PIVOT_FWD_IN * Math.sin(heading);
        return new Pose(x, y, heading);
    }

    private boolean addFrame(double now, Frame frame, Follower f) {
        if (frame.id == lastFrameId) return reject("Repeated frame");
        lastFrameId = frame.id;

        double age = now - frame.captureTime;
        if (!(age >= 0 && age <= MAX_FRAME_AGE_S)) return reject("Frame too old or in the future");
        if (frame.tags.isEmpty()) return reject("No HIVE tags in view");

        Sample at = odometryAt(frame.captureTime);
        if (at == null) return reject("No odometry at capture time");
        if (Math.abs(turnRateAt(frame.captureTime)) > MAX_TURN_RATE_RAD_S) return reject("Turning too fast at capture");
        Sample settled = odometryAt(frame.captureTime - TURRET_SETTLE_S);
        if (settled == null) return reject("Collecting odometry history");
        if (Math.abs(wrap(at.turret - settled.turret)) > TURRET_STILL_RAD) return reject("Turret moving");

        // Keep only tags at the raised-HIVE height.
        List<Seen> good = new ArrayList<>();
        List<double[]> levels = new ArrayList<>();
        StringBuilder detail = new StringBuilder();
        for (Seen t : frame.tags) {
            double[] lv = level(t);
            lastMeasuredTagHeightIn = CAMERA_HEIGHT_IN + lv[2];
            boolean ok = Math.abs(lastMeasuredTagHeightIn - TAG_HEIGHT_IN) <= HEIGHT_TOLERANCE_IN;
            if (ok) { good.add(t); levels.add(lv); }
            detail.append(String.format("%d h%.1f%s fwd%.1f left%.1f", t.id, lastMeasuredTagHeightIn, ok ? "" : "(X)", lv[0], lv[1]));
            detail.append(" | ");
        }
        lastTagDetail = detail.toString();
        if (good.isEmpty())
            return reject(String.format("Tag height %.1f in, expected %.1f: HIVE not raised, or check camera pitch/height",
                    lastMeasuredTagHeightIn, TAG_HEIGHT_IN));

        // Heading: from the tags themselves when 2+ are in view, otherwise from odometry.
        double camYaw = cameraYawFromTags(good, levels);
        boolean visionHeading = !Double.isNaN(camYaw);
        double heading = visionHeading ? wrap(camYaw - at.turret) : at.odom.heading();
        lastVisionHeadingDeg = visionHeading ? Math.toDegrees(heading) : Double.NaN;

        List<Pose> robots = new ArrayList<>();
        StringBuilder where = new StringBuilder(lastTagDetail).append("robot from ");
        for (int i = 0; i < good.size(); i++) {
            Pose r = robotFromTag(good.get(i), levels.get(i), heading, at.turret);
            robots.add(r);
            where.append(String.format("%d:(%.1f,%.1f) ", good.get(i).id, r.x(), r.y()));
        }
        lastTagDetail = where.toString();
        Pose camera = average(robots);
        double spread = 0;
        for (Pose r : robots) spread = Math.max(spread, Math.hypot(r.x() - camera.x(), r.y() - camera.y()));
        if (spread > AGREE_IN) {
            clearRun();
            return reject(String.format("Tags disagree by %.1f in (heading %s)", spread,
                    visionHeading ? "from tags" : "from odometry"));
        }

        Pose implied = offsetFrom(camera, at.odom);

        if (!hasFix) {
            countRun(implied, at.odom, frame.captureTime, false);
            if (runFrames < ACQUIRE_FRAMES) return accept("Acquiring " + runFrames + "/" + ACQUIRE_FRAMES);
            clearRun();
            blendTarget = null;
            moveTo(f, apply(implied, history.peekLast().odom));
            hasFix = true;
            return accept("Field reference acquired");
        }

        Pose ours = blendTarget != null ? apply(blendTarget, at.odom) : at.odom;
        double distance = Math.hypot(camera.x() - ours.x(), camera.y() - ours.y());
        double turn = Math.abs(wrap(camera.heading() - ours.heading()));
        if (distance <= DEADBAND_IN && turn <= DEADBAND_RAD) { clearRun(); return accept("Odometry agrees with camera"); }

        boolean large = distance > LARGE_IN || turn > LARGE_RAD;
        if (large && robots.size() < 2) {
            clearRun();
            return reject(String.format("Camera disagrees by %.1f in; need 2+ tags", distance));
        }

        countRun(implied, at.odom, frame.captureTime, large);
        if (!large) {
            if (runFrames < DRIFT_FRAMES) return accept("Checking drift " + runFrames + "/" + DRIFT_FRAMES);
            startBlend(implied);
            return accept("Odometry drift corrected");
        }
        double span = frame.captureTime - runStart;
        if (span < RELOCALIZE_SPAN_S)
            return accept(String.format("Camera disagrees by %.1f in, confirming %.2f/%.1f s", distance, span, RELOCALIZE_SPAN_S));
        startBlend(implied);
        return accept("Re-localized");
    }

    // ------------------------------------------------------------ writing to Pedro

    private void moveTo(Follower f, Pose newPose) {
        f.setPose(newPose);
        if (history.isEmpty()) return;
        Pose current = history.peekLast().odom;
        Pose d = offsetFrom(newPose, current);
        ArrayDeque<Sample> moved = new ArrayDeque<>();
        for (Sample s : history) moved.addLast(new Sample(s.time, apply(d, s.odom), s.turret));
        history.clear();
        history.addAll(moved);
        if (blendTarget != null) blendTarget = rebase(blendTarget, d, current);
        if (runOffset != null) runOffset = rebase(runOffset, d, current);
    }

    private static Pose rebase(Pose correction, Pose d, Pose ref) {
        return offsetFrom(apply(correction, ref), apply(d, ref));
    }

    private void stepBlend(double dt, Follower f) {
        if (blendTarget == null || dt <= 0 || history.isEmpty()) return;
        Pose cur = history.peekLast().odom;
        Pose to = apply(blendTarget, cur);
        double k = Math.min(1, dt / blendLeft);
        blendLeft -= dt;
        moveTo(f, new Pose(cur.x() + k * (to.x() - cur.x()), cur.y() + k * (to.y() - cur.y()),
                wrap(cur.heading() + k * wrap(to.heading() - cur.heading()))));
        if (k >= 1) blendTarget = null;
    }

    // ------------------------------------------------------------ helpers

    private void countRun(Pose implied, Pose odomAtCapture, double captureTime, boolean large) {
        boolean continues = runOffset != null && runLarge == large
                && close(apply(implied, odomAtCapture), apply(runOffset, odomAtCapture), AGREE_IN);
        if (!continues) { runFrames = 0; runStart = captureTime; runLarge = large; }
        runOffset = implied;
        runFrames++;
    }

    private void clearRun() { runOffset = null; runFrames = 0; }

    private void startBlend(Pose correction) { blendTarget = correction; blendLeft = BLEND_S; clearRun(); }

    private Sample odometryAt(double t) {
        Sample before = null;
        for (Sample s : history) {
            if (s.time == t) return s;
            if (s.time > t) {
                if (before == null) return null;
                double k = (t - before.time) / (s.time - before.time);
                return new Sample(t, new Pose(
                        before.odom.x() + k * (s.odom.x() - before.odom.x()),
                        before.odom.y() + k * (s.odom.y() - before.odom.y()),
                        before.odom.heading() + k * wrap(s.odom.heading() - before.odom.heading())),
                        before.turret + k * (s.turret - before.turret));
            }
            before = s;
        }
        return null;
    }

    private double turnRateAt(double t) {
        Sample before = null;
        Iterator<Sample> it = history.iterator();
        while (it.hasNext()) {
            Sample s = it.next();
            if (s.time >= t && before != null)
                return wrap(s.odom.heading() - before.odom.heading()) / (s.time - before.time);
            before = s;
        }
        return 0;
    }

    /** Rigid correction (rotation + shift) mapping this odometry pose onto this field pose. */
    private static Pose offsetFrom(Pose field, Pose odom) {
        double turn = wrap(field.heading() - odom.heading()), c = Math.cos(turn), s = Math.sin(turn);
        return new Pose(field.x() - (c * odom.x() - s * odom.y()), field.y() - (s * odom.x() + c * odom.y()), turn);
    }

    private static Pose apply(Pose correction, Pose odom) {
        double c = Math.cos(correction.heading()), s = Math.sin(correction.heading());
        return new Pose(correction.x() + c * odom.x() - s * odom.y(),
                correction.y() + s * odom.x() + c * odom.y(), wrap(odom.heading() + correction.heading()));
    }

    private static Pose average(List<Pose> poses) {
        double x = 0, y = 0;
        for (Pose p : poses) { x += p.x(); y += p.y(); }
        return new Pose(x / poses.size(), y / poses.size(), poses.get(0).heading());
    }

    private static boolean close(Pose a, Pose b, double inches) {
        return Math.hypot(a.x() - b.x(), a.y() - b.y()) <= inches;
    }

    private static double wrap(double a) { return Math.atan2(Math.sin(a), Math.cos(a)); }

    private boolean accept(String why) { status = why; return true; }
    private boolean reject(String why) { status = why; return false; }
}