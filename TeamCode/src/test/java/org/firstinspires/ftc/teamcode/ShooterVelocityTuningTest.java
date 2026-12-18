package org.firstinspires.ftc.teamcode;

import org.junit.Test;
import static org.junit.Assert.*;

public class ShooterVelocityTuningTest {
    private static final double KS = .05, KV = .0004, KP = .001;
    private static double fusion(double target, double measured, double volts) {
        return ShooterVelocityTuning.fusionPower(target, measured, volts, KS, KV, KP);
    }
    @Test public void fusionUsesFullPowerOnlyAboveFortyFiveTicksPerSecondError() {
        double target = 1300; // motor ticks/s, about 2786 flywheel RPM
        assertEquals(45, ShooterVelocityTuning.FUSION_BANG_BANG_ERROR_TICKS_PER_SECOND, 0);
        // Slow by more than 45 ticks/s: full power in the commanded direction.
        for (double measured : new double[] {-100, 0, 900, 1254.9}) {
            assertTrue(ShooterVelocityTuning.fusionUsesBangBang(target, measured));
            assertEquals(1, fusion(target, measured, 12), 0);
            assertEquals(-1, fusion(-target, -measured, 12), 0);
        }
        // Fast by more than 45 ticks/s: coast at zero power, never reverse-power braking.
        for (double measured : new double[] {1345.1, 1600, 2500}) {
            assertTrue(ShooterVelocityTuning.fusionUsesBangBang(target, measured));
            assertEquals(0, fusion(target, measured, 12), 0);
            assertEquals(0, fusion(-target, -measured, 12), 0);
        }
        // Exactly 45 ticks/s of error is still inside the feedforward band.
        for (double measured : new double[] {1255, 1280, 1300, 1320, 1345}) {
            assertFalse(ShooterVelocityTuning.fusionUsesBangBang(target, measured));
            double expected = KS + KV * target + KP * (target - measured);
            assertEquals(expected, fusion(target, measured, 12), 1e-12);
            assertEquals(-expected, fusion(-target, -measured, 12), 1e-12);
            assertTrue(expected > 0 && expected < 1);
        }
    }
    @Test public void fusionAcceptsACustomBangBangThresholdWithinItsBound() {
        // 6580 motor RPM (4700 flywheel RPM through the 20T:28T belt) / 60 * 28 ticks/rev.
        assertEquals(6580.0 / 60 * 28, ShooterVelocityTuning.MAX_FUSION_BANG_BANG_ERROR_TICKS_PER_SECOND, 1e-9);
        double target = 1300;
        // Custom threshold 100: just outside is bang-bang, exactly 100 is still feedforward.
        assertTrue(ShooterVelocityTuning.fusionUsesBangBang(target, 1199, 100));
        assertFalse(ShooterVelocityTuning.fusionUsesBangBang(target, 1200, 100));
        assertTrue(ShooterVelocityTuning.fusionUsesBangBang(target, 1401, 100));
        assertFalse(ShooterVelocityTuning.fusionUsesBangBang(target, 1400, 100));
        assertEquals(1, ShooterVelocityTuning.fusionPower(target, 1199, 12, KS, KV, KP, 100), 0);
        assertEquals(0, ShooterVelocityTuning.fusionPower(target, 1401, 12, KS, KV, KP, 100), 0);
        double expected = KS + KV * target + KP * 100;
        assertEquals(expected, ShooterVelocityTuning.fusionPower(target, 1200, 12, KS, KV, KP, 100), 1e-12);
        for (double invalid : new double[] {Double.NaN, Double.POSITIVE_INFINITY, -1})
            assertEquals(0, ShooterVelocityTuning.fusionPower(target, target, 12, KS, KV, KP, invalid), 0);
        assertFalse(ShooterVelocityTuning.fusionUsesBangBang(target, target, Double.NaN));
        assertFalse(ShooterVelocityTuning.fusionUsesBangBang(target, target, -1));
        // A huge threshold keeps even a large error in the feedforward/P band (until clipped power).
        assertEquals(1, ShooterVelocityTuning.fusionPower(target, 0, 12, KS, KV, KP, 2800), 1e-12);
    }
    @Test public void fusionFeedforwardCompensatesBatteryAndStaysWithinMotorLimits() {
        double atTarget = KS + KV * 1300;
        assertEquals(atTarget * 12 / 10, fusion(1300, 1300, 10), 1e-12);
        assertEquals(atTarget * 12 / 14, fusion(1300, 1300, 14), 1e-12);
        // An invalid battery reading uses the 12 V reference instead of scaling the command.
        for (double volts : new double[] {0, 8.9, 16.1, Double.NaN, Double.POSITIVE_INFINITY})
            assertEquals(atTarget, fusion(1300, 1300, volts), 1e-12);
        assertEquals(1, ShooterVelocityTuning.fusionPower(2500, 2500, 12, .3, .002, 0), 0);
        assertEquals(-1, ShooterVelocityTuning.fusionPower(-2500, -2500, 12, .3, .002, 0), 0);
        // Inside the band a correction larger than the feedforward stops at zero; it never reverses.
        assertEquals(0, ShooterVelocityTuning.fusionPower(40, 120, 12, 0, 0, .001), 0);
        assertEquals(0, ShooterVelocityTuning.fusionPower(-40, -120, 12, 0, 0, .001), 0);
    }
    @Test public void fusionStopAndInvalidInputsNeverPowerMotor() {
        // A zero target coasts: it never reverse-brakes a spinning flywheel.
        assertEquals(0, fusion(0, 2000, 12), 0);
        assertEquals(0, fusion(0, -2000, 12), 0);
        assertFalse(ShooterVelocityTuning.fusionUsesBangBang(0, 2000));
        for (double invalid : new double[] {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY}) {
            assertEquals(0, fusion(1300, invalid, 12), 0);
            assertEquals(0, fusion(invalid, 0, 12), 0);
            assertFalse(ShooterVelocityTuning.fusionUsesBangBang(1300, invalid));
            assertFalse(ShooterVelocityTuning.fusionUsesBangBang(invalid, 0));
            assertEquals(0, ShooterVelocityTuning.fusionPower(1300, 1300, 12, invalid, KV, KP), 0);
            assertEquals(0, ShooterVelocityTuning.fusionPower(1300, 1300, 12, KS, invalid, KP), 0);
            assertEquals(0, ShooterVelocityTuning.fusionPower(1300, 1300, 12, KS, KV, invalid), 0);
        }
    }
    @Test public void defaultFusionGainsAreTheTeamTunedValuesWithinTheirLimits() {
        // Loaded 4-ball bench tune, December 17, 2026.
        assertEquals(0.06, ShooterVelocityTuning.INITIAL_FUSION_KS, 0);
        assertEquals(0.00034500184133738, ShooterVelocityTuning.INITIAL_FUSION_KV, 0);
        assertEquals(0.00325, ShooterVelocityTuning.INITIAL_FUSION_KP, 0);
        assertTrue(ShooterVelocityTuning.INITIAL_FUSION_KS <= ShooterVelocityTuning.MAX_FUSION_KS);
        assertTrue(ShooterVelocityTuning.INITIAL_FUSION_KV <= ShooterVelocityTuning.MAX_FUSION_KV);
        assertTrue(ShooterVelocityTuning.INITIAL_FUSION_KP <= ShooterVelocityTuning.MAX_FUSION_KP);
    }
    @Test public void feedforwardMatchesConfiguredMotorSpeedAndCompensatesBatterySag() {
        double base = 32767.0 / (6580.0 / 60 * 28) * 14.05 / 12;
        assertEquals(base, ShooterVelocityTuning.feedforward(12, 1), 1e-9);
        assertEquals(base * 12 / 10, ShooterVelocityTuning.feedforward(10, 1), 1e-9);
        assertEquals(base * 12 / 14, ShooterVelocityTuning.feedforward(14, 1), 1e-9);
        assertEquals(base * 1.1, ShooterVelocityTuning.feedforward(12, 1.1), 1e-9);
    }
    @Test public void invalidVoltageFallsBackAndTuningAdjustmentsAreBounded() {
        double base = ShooterVelocityTuning.BASE_F;
        for (double v : new double[] {0, -1, Double.NaN, Double.POSITIVE_INFINITY})
            assertEquals(base, ShooterVelocityTuning.feedforward(v, 1), 1e-9);
        assertEquals(base * 1.5, ShooterVelocityTuning.feedforward(12, 10), 1e-9);
        assertEquals(base * .5, ShooterVelocityTuning.feedforward(12, -1), 1e-9);
        assertEquals(base, ShooterVelocityTuning.feedforward(12, Double.NaN), 1e-9);
    }
    @Test public void fullSpeedTargetUsesTheConfiguredMaximumWithoutReserve() {
        assertEquals(1, ShooterVelocityTuning.estimatedFreeSpeedUsage(
                ShooterSpeed.REPORTED_MAX_OBSERVED_FLYWHEEL_RPM,
                ShooterSpeed.REPORTED_MEASUREMENT_VOLTAGE_VOLTS), 1e-9);
        assertEquals(14.05 / 14.0, ShooterVelocityTuning.estimatedFreeSpeedUsage(
                ShooterSpeed.FLYWHEEL_MAX_TARGET_RPM, 14), 1e-9);
        assertEquals(4700.0, ShooterSpeed.REPORTED_MAX_OBSERVED_FLYWHEEL_RPM, 1e-9);
        assertEquals(4700.0, ShooterSpeed.FLYWHEEL_MAX_TARGET_RPM, 1e-9);
        assertEquals(6580.0, ShooterSpeed.REPORTED_MAX_OBSERVED_RPM, 1e-9);
        assertTrue(ShooterVelocityTuning.estimatedFreeSpeedUsage(ShooterSpeed.FLYWHEEL_MAX_TARGET_RPM, 10) > 1);
        assertEquals(0, ShooterVelocityTuning.estimatedFreeSpeedUsage(0, 12), 0);
    }
}
