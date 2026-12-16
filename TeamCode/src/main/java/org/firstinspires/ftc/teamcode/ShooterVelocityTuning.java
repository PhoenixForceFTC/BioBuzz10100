package org.firstinspires.ftc.teamcode;

/** Initial hub velocity PIDF gains, voltage-compensated feedforward and the bench-only
 * bang-bang + feedforward fusion law (kS/kP team-tuned November 20, 2026; kV refit
 * December 7, 2026 from free speed and a 3000 RPM hold).
 * All speeds here are motor-shaft encoder ticks/s, so the 2026-12-14 20T:28T flywheel
 * belt changes only the flywheel-RPM conversion in {@link ShooterSpeed}, not these gains. */
public final class ShooterVelocityTuning {
    private ShooterVelocityTuning() { }
    // Stronger initial proportional recovery; validate overshoot during loaded trials.
    public static final double INITIAL_P = 40.0;
    public static final double INITIAL_I = 0.0;
    public static final double INITIAL_D = 0.0;
    public static final double INITIAL_F_SCALE = 1.0;
    public static final double MAX_I = 5.0;
    public static final double I_STEP = .05;
    public static final double MIN_F_CHANGE = .02;
    public static final double SAMPLE_INTERVAL_SECONDS = .2;
    // Lynx velocity feedforward output is scaled to +/-32767.
    // Initial installed-speed fit: 6100 motor RPM at 14 V. Normalize BASE_F to 12 V;
    // this assumes linear voltage scaling and still requires loaded validation.
    public static final double FULL_SCALE_OUTPUT = 32767.0;
    public static final double BASE_F = FULL_SCALE_OUTPUT
            / (ShooterSpeed.REPORTED_MAX_OBSERVED_RPM / 60 * ShooterSpeed.MOTOR_TICKS_PER_REV)
            * ShooterSpeed.REPORTED_MEASUREMENT_VOLTAGE_VOLTS
            / BareMotorSpecifications.REFERENCE_VOLTAGE_VOLTS;

    // ---- Bang-bang + feedforward fusion (competition flywheel controller) ----
    /** Above this absolute speed error the fusion controller is bang-bang: full power when slow, coast when fast. */
    public static final double FUSION_BANG_BANG_ERROR_TICKS_PER_SECOND = 80.0;
    // Motor power (0..1) at the 12 V reference; kV and kP are per motor tick/s.
    // kS and kP are team-tuned on the robot in the Intake + Index + Shooter bench test,
    // November 20, 2026, at about 14 V (procedure in doc/ShooterVelocityTuning.md).
    // kV is refit December 7, 2026 from three bench measurements: free speed 6154 RPM at
    // 13.6 V (6129-6179) and 5350 RPM at 11.75 V (5430-5464 RPM at 12 V), plus the 3000 RPM
    // hold at 0.499 displayed power and 13.7 V while spinning = 0.570 at the 12 V reference.
    // The free-speed fit kV = (1 - kS) / v_free gives 0.000376-0.000379 across that spread,
    // i.e. 0.566-0.571 at 1400 ticks/s, bracketing the measured 0.570, so the hold confirms
    // kV = 0.000378 with kS 0.04; the implied free speed is about 5440 RPM at 12 V. The
    // earlier 0.000366 omitted the kS offset at the hold (0.552 commanded at 3000 RPM,
    // implying 5621 RPM free at 12 V).
    // Unloaded fit: loaded sag and recovery still need the bench trials.
    // PIDF F and the headroom estimate keep the 2026-11-20 6100 RPM-at-14 V fit, so they
    // deliberately do not use the same free speed as this fusion fit.
    // Both competition TeleOps and the bench test start from these.
    public static final double INITIAL_FUSION_KS = 0.04;
    public static final double INITIAL_FUSION_KV = 0.000378;
    public static final double INITIAL_FUSION_KP = 0.0021;
    public static final double MAX_FUSION_KS = 0.3;
    public static final double MAX_FUSION_KV = 0.002;
    public static final double MAX_FUSION_KP = 0.02;

    /** True when the speed error is large enough that the fusion controller is in its bang-bang zone. */
    public static boolean fusionUsesBangBang(double targetTicksPerSecond, double measuredTicksPerSecond) {
        return Double.isFinite(targetTicksPerSecond) && Double.isFinite(measuredTicksPerSecond)
                && targetTicksPerSecond != 0 && Math.abs(targetTicksPerSecond - measuredTicksPerSecond)
                > FUSION_BANG_BANG_ERROR_TICKS_PER_SECOND;
    }

    /**
     * Fusion flywheel power. Speed error above 80 ticks/s: bang-bang, full power when slow and
     * zero power (FLOAT coast) when fast. Inside that band: kS + kV * target + kP * error, scaled
     * by 12 V / battery so the same gains hold as the battery sags. The command never opposes the
     * target direction, so the flywheel is never reverse-power braked. A zero target or any
     * non-finite input commands zero. Supports either commanded direction.
     */
    public static double fusionPower(double targetTicksPerSecond, double measuredTicksPerSecond,
            double batteryVolts, double kS, double kV, double kP) {
        if (!RobotMath.finite(targetTicksPerSecond, measuredTicksPerSecond, kS, kV, kP)
                || targetTicksPerSecond == 0) return 0;
        double direction = Math.signum(targetTicksPerSecond);
        // Positive when the wheel is slower than commanded, in the commanded direction.
        double error = (targetTicksPerSecond - measuredTicksPerSecond) * direction;
        if (error > FUSION_BANG_BANG_ERROR_TICKS_PER_SECOND) return direction;
        if (error < -FUSION_BANG_BANG_ERROR_TICKS_PER_SECOND) return 0;
        double voltage = Double.isFinite(batteryVolts) && batteryVolts >= 9 && batteryVolts <= 16
                ? batteryVolts : BareMotorSpecifications.REFERENCE_VOLTAGE_VOLTS;
        double power = (kS + kV * Math.abs(targetTicksPerSecond) + kP * error)
                * BareMotorSpecifications.REFERENCE_VOLTAGE_VOLTS / voltage;
        return direction * Math.max(0, Math.min(1, power));
    }

    public static double feedforward(double batteryVolts, double scale) {
        double voltage = Double.isFinite(batteryVolts) && batteryVolts >= 9 && batteryVolts <= 16
                ? batteryVolts : BareMotorSpecifications.REFERENCE_VOLTAGE_VOLTS;
        double boundedScale = Double.isFinite(scale) ? Math.max(.5, Math.min(1.5, scale)) : 1;
        return BASE_F * BareMotorSpecifications.REFERENCE_VOLTAGE_VOLTS / voltage * boundedScale;
    }
    public static double estimatedFreeSpeedUsage(double outputRpm, double batteryVolts) {
        double volts = Double.isFinite(batteryVolts) && batteryVolts >= 9 && batteryVolts <= 16
                ? batteryVolts : BareMotorSpecifications.REFERENCE_VOLTAGE_VOLTS;
        // The 6100 RPM observation is motor-shaft; convert output RPM through the belt to compare.
        return Math.abs(ShooterSpeed.motorRpm(outputRpm)) / ShooterSpeed.REPORTED_MAX_OBSERVED_RPM
                * ShooterSpeed.REPORTED_MEASUREMENT_VOLTAGE_VOLTS / volts;
    }
}
