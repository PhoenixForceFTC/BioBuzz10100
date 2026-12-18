package org.firstinspires.ftc.teamcode;

/** Initial hub velocity PIDF gains, voltage-compensated feedforward and the
 * bang-bang + feedforward fusion law (final team bench values December 17, 2026:
 * kS 0.06, kV 0.00034500184133738, kP 0.00325, bang-bang threshold 45 motor ticks/s).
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
    // Reported installed-speed fit: 4700 flywheel RPM = 6580 motor RPM at 14.05 V. Normalize BASE_F
    // to 12 V; this assumes linear voltage scaling and still requires loaded validation.
    public static final double FULL_SCALE_OUTPUT = 32767.0;
    public static final double BASE_F = FULL_SCALE_OUTPUT
            / (ShooterSpeed.REPORTED_MAX_OBSERVED_RPM / 60 * ShooterSpeed.MOTOR_TICKS_PER_REV)
            * ShooterSpeed.REPORTED_MEASUREMENT_VOLTAGE_VOLTS
            / BareMotorSpecifications.REFERENCE_VOLTAGE_VOLTS;

    // ---- Bang-bang + feedforward fusion (competition flywheel controller) ----
    /** Above this absolute speed error the fusion controller is bang-bang: full power when slow, coast when fast. */
    public static final double FUSION_BANG_BANG_ERROR_TICKS_PER_SECOND = 45.0;
    /** Upper bound for the live bench threshold: motor ticks/s at the 6580 motor RPM conversion max. */
    public static final double MAX_FUSION_BANG_BANG_ERROR_TICKS_PER_SECOND =
            ShooterSpeed.MOTOR_MAX_RPM / 60 * ShooterSpeed.MOTOR_TICKS_PER_REV;
    // Motor power (0..1) at the 12 V reference; kV and kP are per motor tick/s.
    // Loaded 4-ball rapid-fire bench tune, December 17, 2026, at 0.7 transfer power (kS unchanged; replacing the
    // same day's earlier kV 0.00036136164133738, kP 0.0015 and 60 ticks/s threshold, and before that kS 0.04,
    // kV 0.000378, kP 0.0021). Three 3230 RPM volleys at about 12.4 V dipped to 3031-3061 RPM.
    // Earlier history: kS and kP were team-tuned in the Intake + Index + Shooter bench test
    // November 20, 2026 at about 14 V (procedure in doc/ShooterVelocityTuning.md). kV was refit
    // December 7, 2026 from free speed (6154 RPM at 13.6 V and 5350 RPM at 11.75 V) plus the
    // 3000 RPM hold; that earlier fit implied about 5440 motor RPM at the 12 V reference.
    // PIDF F and the headroom estimate use the reported installed-speed fit (4700 flywheel RPM
    // = 6580 motor RPM at 14.05 V); the fusion kV also sits close to that ceiling.
    // These exact values still need charged-battery trials and a check that every ball scores.
    // Both competition TeleOps, autonomous and the bench test start from these.
    public static final double INITIAL_FUSION_KS = 0.06;
    public static final double INITIAL_FUSION_KV = 0.00034500184133738;
    public static final double INITIAL_FUSION_KP = 0.00325;
    public static final double MAX_FUSION_KS = 0.3;
    public static final double MAX_FUSION_KV = 0.002;
    public static final double MAX_FUSION_KP = 0.02;

    /** True when the speed error is large enough that the fusion controller is in its bang-bang zone. */
    public static boolean fusionUsesBangBang(double targetTicksPerSecond, double measuredTicksPerSecond) {
        return fusionUsesBangBang(targetTicksPerSecond, measuredTicksPerSecond,
                FUSION_BANG_BANG_ERROR_TICKS_PER_SECOND);
    }

    /** Same check with a caller-supplied threshold (live bench tuning); an invalid threshold is never bang-bang. */
    public static boolean fusionUsesBangBang(double targetTicksPerSecond, double measuredTicksPerSecond,
                                             double errorThresholdTicksPerSecond) {
        return Double.isFinite(targetTicksPerSecond) && Double.isFinite(measuredTicksPerSecond)
                && Double.isFinite(errorThresholdTicksPerSecond) && errorThresholdTicksPerSecond >= 0
                && targetTicksPerSecond != 0 && Math.abs(targetTicksPerSecond - measuredTicksPerSecond)
                > errorThresholdTicksPerSecond;
    }

    /**
     * Fusion flywheel power. Speed error above the bang-bang threshold (45 ticks/s by default): full power when slow
     * and zero power (FLOAT coast) when fast. Inside that band: kS + kV * target + kP * error, scaled by
     * 12 V / battery so the same gains hold as the battery sags. The command never opposes the target direction,
     * so the flywheel is never reverse-power braked. A zero target, invalid threshold or any non-finite input
     * commands zero. Supports either commanded direction.
     */
    public static double fusionPower(double targetTicksPerSecond, double measuredTicksPerSecond,
            double batteryVolts, double kS, double kV, double kP) {
        return fusionPower(targetTicksPerSecond, measuredTicksPerSecond, batteryVolts, kS, kV, kP,
                FUSION_BANG_BANG_ERROR_TICKS_PER_SECOND);
    }

    /** Same law with a caller-supplied bang-bang activation threshold in motor ticks/s (live bench tuning). */
    public static double fusionPower(double targetTicksPerSecond, double measuredTicksPerSecond,
            double batteryVolts, double kS, double kV, double kP, double errorThresholdTicksPerSecond) {
        if (!RobotMath.finite(targetTicksPerSecond, measuredTicksPerSecond, kS, kV, kP,
                errorThresholdTicksPerSecond) || errorThresholdTicksPerSecond < 0
                || targetTicksPerSecond == 0) return 0;
        double direction = Math.signum(targetTicksPerSecond);
        // Positive when the wheel is slower than commanded, in the commanded direction.
        double error = (targetTicksPerSecond - measuredTicksPerSecond) * direction;
        if (error > errorThresholdTicksPerSecond) return direction;
        if (error < -errorThresholdTicksPerSecond) return 0;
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
        // The reported maximum is 4700 flywheel RPM (6580 motor RPM at 14.05 V); convert output RPM
        // through the belt to compare on either side.
        return Math.abs(ShooterSpeed.motorRpm(outputRpm)) / ShooterSpeed.REPORTED_MAX_OBSERVED_RPM
                * ShooterSpeed.REPORTED_MEASUREMENT_VOLTAGE_VOLTS / volts;
    }
}
