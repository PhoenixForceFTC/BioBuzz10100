package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.teamcode.RobotMath.Vec;

/** Enter measured values here. Numeric examples remain explicitly ineligible for automatic shots. */
public final class ShootingConfiguration {
    private ShootingConfiguration() { }
    // Drawing-derived nominal raised geometry replaces the earlier team height estimates.
    public static final double HIGH_GOAL_CENTER_HEIGHT_METERS = FieldGeometry.OPENING_AIM_HEIGHT_METERS;
    public static final double HIGH_GOAL_TAG_CENTER_HEIGHT_METERS = HiveTagGeometry.DRAWING_TAG_HEIGHT_METERS;
    // Opening plane relative to horizontal, not a launch/hood angle. Retained for shot calibration.
    public static final double HIGH_GOAL_OPENING_PLANE_DEG = FieldGeometry.OPENING_PLANE_DEG;
    public static final double TURRET_PIVOT_FORWARD_MM = 50.68184865;
    public static final double TURRET_PIVOT_LEFT_MM = 0;
    // Turret-local +X runs along the muzzle, so the lens center is 98.65073001 mm behind the pivot
    // when the muzzle points robot-forward (re-measured 2026-12-13; was 97.367, earlier 99.53073974).
    public static final double CAMERA_FORWARD_FROM_PIVOT_MM = -98.65073001;
    public static final double CAMERA_LEFT_FROM_PIVOT_MM = 0;
    public static final double CAMERA_YAW_FROM_MUZZLE_DEG = 0;
    // Limelight lens axis above horizontal. Re-measured 2026-12-16 as 41 deg from vertical
    // (lens axis tilted 41 deg down from straight up), i.e. 49 deg above horizontal; front glass
    // 41 deg from horizontal / 49 deg from vertical. Was 45 deg (2026-12-03), 50 deg
    // (2026-12-02), 55 deg (team-measured 2026-11-05/06; originally 30 deg).
    public static final double CAMERA_PITCH_UP_DEG = 49;
    // Lens-center height above the tiles, re-measured 2026-12-13 (was 332.539, 337, earlier 335).
    public static final double CAMERA_HEIGHT_MM = 334;
    // Camera/muzzle offsets use turret-local +X along the muzzle and +Y left.
    // Ball exit is centered on the pivot in plan view and does not move significantly with hood.
    // Zero yaw (servo 0.5 home) faces robot-right; the offset is set once in TurretSubsystem.
    public static final ShooterMount MOUNT = new ShooterMount(
            new Vec(TURRET_PIVOT_FORWARD_MM / 1000, TURRET_PIVOT_LEFT_MM / 1000),
            new Vec(CAMERA_FORWARD_FROM_PIVOT_MM / 1000, CAMERA_LEFT_FROM_PIVOT_MM / 1000),
            new Vec(0, 0), Math.toRadians(TurretSubsystem.TURRET_ZERO_ROBOT_HEADING_OFFSET_DEG),
            Math.toRadians(CAMERA_YAW_FROM_MUZZLE_DEG),
            Math.toRadians(CAMERA_PITCH_UP_DEG), CAMERA_HEIGHT_MM / 1000, true);
    // Legacy diagnostic tag-to-opening transform. SDK cluster coordinates use a different
    // origin/axes from Limelight individual-tag poses; verify that conversion before enabling.
    public static final OpeningGeometry OPENING = new OpeningGeometry("TU06-high-transform-unverified", false, 0, 0);
    public static final String CALIBRATION_GEOMETRY_ID = "TU06-drawing-midheight-1.51257m-tag1.2676124m-plane60deg-hood-home-offset21deg";
    // No measured low-state pose supplied: unsupported low observations remain TRANSITIONING.
    public static final double LOWERED_TAG_HEIGHT_METERS = Double.NaN, LOWERED_TAG_PLANE_DEG = Double.NaN;
    public static final boolean GOAL_OBSERVATION_VALIDATED = false; // Camera settings / pose quality / tolerances await validation.
    public static final boolean FIELD_RELOCALIZATION_ENABLED = true; // Team-authorized TU06 nominal map + documented camera mount.
    public static final boolean LEVEL_CHASSIS_ASSUMED = true; // No chassis pitch/roll sensor is supplied.
    // Team-measured shot table: 24-60 in rows supplied 2026-12-17 (launch elevation 7, 10.5, 13 and
    // 15 deg above horizontal). The 12 in row is calculated, not measured: it continues the
    // 24-36 in line (launch elevation 3.5 deg) and replaced the 2026-12-16 measurement (2830 RPM / 15.5).
    // The 60 in RPM was raised from the measured 3190 on 2026-12-19 at the team's request, so the 2.5 Tip
    // first volley (50.7 in) runs 10 RPM faster; every range above 48 in moves with it.
    // Horizontal muzzle-to-opening range in inches, flywheel output RPM, and hood command as downward travel from
    // home in degrees. The team measured launch elevation above horizontal; hood travel is
    // 15 - elevation (home is the +15 deg command reference). ShotProfile.sample() interpolates RPM
    // and hood linearly between rows. Outside 12-60 in it continues the nearest end segment's line
    // (48-60 in above, 12-24 in below), with hood clamped to its 0-30 deg travel and RPM to the
    // flywheel target ceiling. The 2026-12-17 hood-home correction moved the physical home another
    // 2.5 degrees lower. Anything below 24 in still needs to be checked on the robot.
    public static final double[][] MEASURED_SHOT_TABLE_IN_RPM_HOOD_DEG = {
            {12, 2650, 11.5},
            {24, 2770, 8},
            {36, 2890, 4.5},
            {48, 3040, 2},
            {60, 3234, 0},
    };
    public static final ShotProfile PROFILE = measuredProfile();
    private static ShotProfile measuredProfile() {
        ShotProfile.Row[] rows = new ShotProfile.Row[MEASURED_SHOT_TABLE_IN_RPM_HOOD_DEG.length];
        for (int i = 0; i < rows.length; i++) {
            double[] r = MEASURED_SHOT_TABLE_IN_RPM_HOOD_DEG[i];
            rows[i] = new ShotProfile.Row(r[0] * ShotCalibration.METERS_PER_INCH, r[2], r[1]);
        }
        return new ShotProfile(CALIBRATION_GEOMETRY_ID, true, true, rows);
    }
    // Release / vision timing is not a firing gate (2026-11-15): the values below are used as-is.
    public static final double ADDITIONAL_VISION_TRANSPORT_SECONDS = 0;
    public static final double GATE_TO_FEED_DELAY_SECONDS = GateSubsystem.FEED_DELAY_AFTER_OPEN_COMMAND_SECONDS;
    public static final double FEED_TO_EXIT_SECONDS = .12;
    // Timed-feed settings: gate delay 0.15 s (Axon MINI+ rated 100-degree travel at the 6 V
    // injector), stage-1 feed 0.20 s (0.35 s gate-open window) and no recovery pause. Shared by
    // competition TeleOp, autonomous, the bench test and diagnostics; the team accepted the rated
    // 6 V gate travel as the real delay instead of a separate loaded stopwatch measurement.
    public static final double FEED_WINDOW_SECONDS = .20, RECOVERY_SECONDS = 0.0, READY_STABLE_SECONDS = .05;
    public static final boolean STARTING_FIELD_POSE_CONFIGURED = false;
    public static final double START_X_METERS = 0, START_Y_METERS = 0, START_HEADING_RAD = 0;
    public static GoalTarget target(TurretSubsystem.Alliance alliance, TurretSubsystem.HiveSide side) {
        // Legacy diagnostic entry point: observations must establish the target and cell state.
        // Competition uses the nominal openings and tag map in TeleOpFieldReference instead.
        return GoalTarget.unknown(alliance, side);
    }
    public static FiringCoordinator firing() {
        // Shared by competition, calibration and transfer/shooter tests; timings remain estimates.
        return new FiringCoordinator(GATE_TO_FEED_DELAY_SECONDS, FEED_TO_EXIT_SECONDS, FEED_WINDOW_SECONDS, RECOVERY_SECONDS, READY_STABLE_SECONDS);
    }
}
