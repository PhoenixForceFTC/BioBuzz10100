package org.firstinspires.ftc.teamcode;

/**
 * Motor encoder conversion for the goBILDA 5203 Yellow Jacket 6000 RPM motor driving the flywheel
 * through a 20T motor pulley and a 28T flywheel pulley (28 motor revs per 20 flywheel revs).
 */
public final class ShooterSpeed {
    private ShooterSpeed() { }
    public static final double MOTOR_TICKS_PER_REV = BareMotorSpecifications.ENCODER_TICKS_PER_REV;
    public static final double MOTOR_MAX_RPM = 6000.0;
    // Team observation, November 20, 2026: full power, observed maximum 6100 motor RPM at 14 V
    // (supersedes the November 1 report of 5400 RPM at 14 V).
    // Installed-speed estimate used for feedforward and kV, not a command cap.
    public static final double REPORTED_MAX_OBSERVED_RPM = 6100.0;
    public static final double REPORTED_MEASUREMENT_VOLTAGE_VOLTS = 14.0;
    // Belt drive (2026-12-14): a 20T pulley on the motor drives a 28T pulley on the flywheel, so the
    // flywheel turns 20/28 (0.7142857) of the motor. Nothing else about the motor changed.
    public static final double MOTOR_PULLEY_TEETH = 20.0;
    public static final double FLYWHEEL_PULLEY_TEETH = 28.0;
    /** Flywheel revolutions per motor revolution (20/28 = 0.7142857). */
    public static final double FLYWHEEL_REVS_PER_MOTOR_REV = MOTOR_PULLEY_TEETH / FLYWHEEL_PULLEY_TEETH;
    /** Motor revolutions per flywheel revolution (28/20 = 1.4). */
    public static final double MOTOR_REVS_PER_FLYWHEEL_REV = 1.0 / FLYWHEEL_REVS_PER_MOTOR_REV;
    /** Flywheel output RPM at the configured motor free speed: 6000 * 20/28 = 4285.714. */
    public static final double FLYWHEEL_MAX_RPM = MOTOR_MAX_RPM * FLYWHEEL_REVS_PER_MOTOR_REV;
    /** Flywheel output RPM at the reported installed motor speed: 6100 * 20/28 = 4357.143 at 14 V. */
    public static final double REPORTED_MAX_OBSERVED_FLYWHEEL_RPM =
            REPORTED_MAX_OBSERVED_RPM * FLYWHEEL_REVS_PER_MOTOR_REV;
    // Operator-requested full target range; no software recovery reserve.
    public static final double FLYWHEEL_MAX_TARGET_RPM = FLYWHEEL_MAX_RPM;

    public static double clampFlywheelRpm(double rpm) {
        return Double.isFinite(rpm) ? Math.max(-FLYWHEEL_MAX_TARGET_RPM, Math.min(FLYWHEEL_MAX_TARGET_RPM, rpm)) : 0;
    }
    /** Motor-shaft RPM required for a flywheel output RPM (unclamped; telemetry and headroom). */
    public static double motorRpm(double flywheelRpm) {
        return (Double.isFinite(flywheelRpm) ? flywheelRpm : 0) * MOTOR_REVS_PER_FLYWHEEL_REV;
    }
    /** Motor encoder velocity command for a flywheel output RPM target, clamped to the flywheel range. */
    public static double motorTicksPerSecond(double flywheelRpm) {
        return clampFlywheelRpm(flywheelRpm) * MOTOR_REVS_PER_FLYWHEEL_REV / 60 * MOTOR_TICKS_PER_REV;
    }
    public static double flywheelRpm(double motorTicksPerSecond) {
        return motorTicksPerSecond * 60 / MOTOR_TICKS_PER_REV * FLYWHEEL_REVS_PER_MOTOR_REV;
    }
}
