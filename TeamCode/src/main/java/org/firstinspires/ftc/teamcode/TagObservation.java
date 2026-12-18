package org.firstinspires.ftc.teamcode;

/** Metric tag pose in optical camera axes: right, down, forward. No field map is involved.
 * Robot convention: tag +Z is the outward normal (toward a camera that can read the tag).
 * The physical Limelight reports +Z into the print; LimelightObservation converts it once.
 */
public final class TagObservation {
    public static final double MIN_FORWARD_METERS = .1, MIN_RANGE_METERS = .25, MAX_RANGE_METERS = 6;
    /**
     * Raw Limelight fiducial target area ({@code ta}). The physical Limelight reports a fraction of
     * the image, not a 0-100 percentage: real raised-tag frames read 0.005-0.007 at about 1.2 m
     * (2026-11-05/13), so a 0.005 floor rejected valid tags beyond roughly 1.2 m, including the
     * 60 in (1.52 m) end of the shot table. 0.0005 still rejects empty/implausibly small detections.
     */
    public static final double MIN_AREA_FRACTION = .0005, MIN_FACING_COSINE = .12;
    public final int id;
    public final double x, y, z, roll, pitch, yaw, area;
    public TagObservation(int id, double x, double y, double z, double roll, double pitch, double yaw, double area) {
        this.id = id; this.x = x; this.y = y; this.z = z;
        this.roll = roll; this.pitch = pitch; this.yaw = yaw; this.area = area;
    }
    /** SDK YPR is intrinsic Z-Y-X; rotates a vector from tag axes to camera axes. */
    public double[] rotate(double a, double b, double c) {
        double y1 = Math.cos(roll) * b - Math.sin(roll) * c;
        double z1 = Math.sin(roll) * b + Math.cos(roll) * c;
        double x2 = Math.cos(pitch) * a + Math.sin(pitch) * z1;
        double z2 = -Math.sin(pitch) * a + Math.cos(pitch) * z1;
        return new double[]{Math.cos(yaw) * x2 - Math.sin(yaw) * y1,
                Math.sin(yaw) * x2 + Math.cos(yaw) * y1, z2};
    }
    public boolean usable() {
        return rejectionReason() == null;
    }
    /** Null means accepted; exposes the existing checks without changing their thresholds or axes. */
    public String rejectionReason() {
        double range = Math.sqrt(x*x + y*y + z*z);
        if (!RobotMath.finite(x, y, z, roll, pitch, yaw, area)) return "Non-finite translation / rotation / area";
        if (z <= MIN_FORWARD_METERS) return String.format(java.util.Locale.US,
                "Zero / behind / too-close forward pose z=%.3f m (min %.2f m)", z, MIN_FORWARD_METERS);
        if (range < MIN_RANGE_METERS || range > MAX_RANGE_METERS) return String.format(java.util.Locale.US,
                "Range %.3f m outside limits %.2f..%.2f m", range, MIN_RANGE_METERS, MAX_RANGE_METERS);
        if (area < MIN_AREA_FRACTION) return String.format(java.util.Locale.US,
                "Tag area %.5f below minimum %.5f", area, MIN_AREA_FRACTION);
        // Reject edge-on / back-facing detections. The printed normal must face the lens.
        double facing = facingCosine();
        return facing > MIN_FACING_COSINE ? null : String.format(java.util.Locale.US,
                "Facing check failed (cosine %.3f, min %.2f; outward tag +Z normal)", facing, MIN_FACING_COSINE);
    }
    /** +1 faces the camera, -1 faces away under the outward +Z normal convention. */
    public double facingCosine() {
        double[] n = rotate(0, 0, 1);
        return -(n[0]*x + n[1]*y + n[2]*z) / Math.sqrt(x*x + y*y + z*z);
    }
    /** Level camera-yaw frame: forward, left, up, after removing the measured mount pitch. */
    public static double[] level(double x, double y, double z, double cameraPitch) {
        return new double[]{z*Math.cos(cameraPitch) + y*Math.sin(cameraPitch), -x,
                z*Math.sin(cameraPitch) - y*Math.cos(cameraPitch)};
    }
    public double[] levelPosition(ShooterMount mount) { return level(x, y, z, mount.cameraPitch); }
    public double planeDegrees(ShooterMount mount) {
        double[] n = rotate(0, 0, 1);
        double up = level(n[0], n[1], n[2], mount.cameraPitch)[2];
        return Math.toDegrees(Math.acos(Math.min(1, Math.abs(up))));
    }
    /** Conservative range/area quality model, not an SDK ambiguity score. Tolerances unvalidated. */
    public double uncertaintyMeters() { return Math.max(.025, Math.min(.14, .015 + .008*(x*x+y*y+z*z) + .002/Math.sqrt(Math.max(area, MIN_AREA_FRACTION)))); }
}
