package org.firstinspires.ftc.teamcode;

import org.junit.Test;
import static org.junit.Assert.*;

public class ShooterSpeedTest {
    private static final double MAX_FLYWHEEL_RPM = 4700.0;
    private static final double MAX_MOTOR_RPM = MAX_FLYWHEEL_RPM * 28 / 20; // 6580.0
    @Test public void outputRpmConvertsToMotorEncoderVelocityAndBack() {
        assertEquals(MAX_FLYWHEEL_RPM, ShooterSpeed.FLYWHEEL_MAX_RPM, 1e-9);
        assertEquals(MAX_FLYWHEEL_RPM, ShooterSpeed.FLYWHEEL_MAX_TARGET_RPM, 1e-9);
        assertEquals(MAX_FLYWHEEL_RPM, ShooterSpeed.REPORTED_MAX_OBSERVED_FLYWHEEL_RPM, 1e-9);
        assertEquals(MAX_MOTOR_RPM, ShooterSpeed.MOTOR_MAX_RPM, 1e-9);
        assertEquals(MAX_MOTOR_RPM, ShooterSpeed.REPORTED_MAX_OBSERVED_RPM, 1e-9);
        assertEquals(6580.0, ShooterSpeed.MOTOR_MAX_RPM, 1e-9);
        assertEquals(14.05, ShooterSpeed.REPORTED_MEASUREMENT_VOLTAGE_VOLTS, 0);
        assertEquals(20.0 / 28, ShooterSpeed.FLYWHEEL_REVS_PER_MOTOR_REV, 1e-12);
        assertEquals(28.0 / 20, ShooterSpeed.MOTOR_REVS_PER_FLYWHEEL_REV, 1e-12);
        assertEquals(20, ShooterSpeed.MOTOR_PULLEY_TEETH, 0);
        assertEquals(28, ShooterSpeed.FLYWHEEL_PULLEY_TEETH, 0);
        // The 4700 flywheel RPM cap is 6580 motor RPM and 3070.667 motor encoder ticks/s.
        double maximumTicks = MAX_MOTOR_RPM / 60 * 28;
        assertEquals(maximumTicks, ShooterSpeed.motorTicksPerSecond(MAX_FLYWHEEL_RPM), 1e-9);
        assertEquals(2800.0 / 20 * 28 / 60 * 28, ShooterSpeed.motorTicksPerSecond(2800), 1e-9);
        assertEquals(6000.0 * 20 / 28, ShooterSpeed.flywheelRpm(2800), 1e-9);
        assertEquals(2800, ShooterSpeed.flywheelRpm(2800.0 / 20 * 28 / 60 * 28), 1e-9);
        for (double rpm : new double[] {-4700, -3400, -1000, 0, 1000, 2800, 3400, 4200, 4700})
            assertEquals(rpm, ShooterSpeed.flywheelRpm(ShooterSpeed.motorTicksPerSecond(rpm)), 1e-9);
    }
    @Test public void impossibleTargetsAreClippedAndInvalidTargetsStop() {
        double maximumTicks = MAX_MOTOR_RPM / 60 * 28;
        assertEquals(maximumTicks, ShooterSpeed.motorTicksPerSecond(MAX_FLYWHEEL_RPM + 1), 1e-9);
        assertEquals(maximumTicks, ShooterSpeed.motorTicksPerSecond(7000), 1e-9);
        assertEquals(-maximumTicks, ShooterSpeed.motorTicksPerSecond(-7000), 1e-9);
        assertEquals(0, ShooterSpeed.motorTicksPerSecond(Double.NaN), 0);
        assertEquals(0, ShooterSpeed.motorTicksPerSecond(Double.POSITIVE_INFINITY), 0);
    }
    @Test public void calibrationRejectsUnreachableFlywheelRpm() {
        ShotCalibration notebook = new ShotCalibration();
        assertEquals(2133.3333333333335, notebook.rpm(), 1e-9);
        assertThrows(IllegalArgumentException.class, () -> notebook.configure(24, MAX_FLYWHEEL_RPM + 1, 0));
        assertThrows(IllegalArgumentException.class, () -> new ShotProfile("too-fast", true,
                new ShotProfile.Row(1, 0, 3000), new ShotProfile.Row(2, 0, MAX_FLYWHEEL_RPM + 1)));
        notebook.configure(24, MAX_FLYWHEEL_RPM, 0);
        assertEquals(MAX_FLYWHEEL_RPM, notebook.rpm(), 1e-9);
        ShotProfile fullSpeed = new ShotProfile("full-speed", true,
                new ShotProfile.Row(1, 0, 3800), new ShotProfile.Row(2, 0, MAX_FLYWHEEL_RPM));
        assertEquals(MAX_FLYWHEEL_RPM, fullSpeed.sample(2).rpm, 1e-9);
        assertEquals(100, TurretSubsystem.SHOOTER_READY_TOLERANCE_RPM, 0);
        assertEquals(160, TurretSubsystem.SHOOTER_LOOSE_READY_TOLERANCE_RPM, 0);
        assertTrue(TurretSubsystem.SHOOTER_LOOSE_READY_TOLERANCE_RPM
                > TurretSubsystem.SHOOTER_READY_TOLERANCE_RPM);
        assertEquals(2800, TurretSubsystem.SHOOTER_DEFAULT_TARGET_RPM, 1e-9);
        assertEquals(BareMotorSpecifications.CONFIGURED_FREE_SPEED_RPM, MecanumDrivetrain.BARE_MOTOR_MAX_RPM, 0);
        assertEquals(MAX_MOTOR_RPM, TurretSubsystem.SHOOTER_MOTOR_MAX_RPM, 1e-9);
        assertEquals(MAX_FLYWHEEL_RPM, TurretSubsystem.SHOOTER_MAX_RPM, 1e-9);
        assertEquals(20, TurretSubsystem.SHOOTER_MOTOR_PULLEY_TEETH, 0);
        assertEquals(28, TurretSubsystem.SHOOTER_FLYWHEEL_PULLEY_TEETH, 0);
    }
}
