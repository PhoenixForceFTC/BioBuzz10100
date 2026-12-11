package org.firstinspires.ftc.teamcode;

/** Competition angle readiness deliberately has no chassis/turret velocity requirement. */
public final class ShotReadiness {
    private ShotReadiness() { }
    public static final double YAW_TOLERANCE_DEG = 3.0;
    public static boolean angleReady(double errorDeg) {
        return Double.isFinite(errorDeg) && Math.abs(errorDeg) <= YAW_TOLERANCE_DEG;
    }
    /**
     * Shortest signed pointing difference between two yaw angles. The turret yaw is continuous over more than
     * 360 degrees, so a wrapped bearing such as -170 and a measured +190 describe the same pointing; subtracting
     * them raw would report a false 360-degree error.
     */
    public static double pointingErrorDegrees(double yawDeg, double referenceDeg) {
        double difference = yawDeg - referenceDeg;
        if (!Double.isFinite(difference)) return Double.NaN;
        // Inside half a turn the raw difference is already the shortest path; wrapping it anyway would add
        // floating-point noise at exact thresholds such as the 3-degree correction margin.
        return Math.abs(difference) <= 180.0 ? difference : TurretSubsystem.normalizeAngleDegrees(difference);
    }
    /** Readiness for two yaw angles, comparing the wrapped pointing direction rather than the raw values. */
    public static boolean pointingReady(double yawDeg, double referenceDeg) {
        return angleReady(pointingErrorDegrees(yawDeg, referenceDeg));
    }
}
