package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Open-loop intake on Expansion Hub motor port 1. The intake has no encoder: port 1's encoder input
 * carries the turret Through-Bore encoder, so this class never resets the channel or reads it as speed.
 */
public class IntakeSubsystem {

    public static final String HW_INTAKE_MOTOR = "intake_motor";
    public static final double MOTOR_MAX_RPM = 1620.0;
    // External gearing: 10-tooth motor gear driving the 8-tooth intake gear.
    public static final double MOTOR_GEAR_TEETH = 10.0;
    public static final double INTAKE_GEAR_TEETH = 8.0;
    // Positive power turns the motor CCW when viewed facing the output shaft.
    public static final DcMotor.Direction MOTOR_DIRECTION = DcMotor.Direction.FORWARD;
    // 20 Hz is fast enough to see a ball's current bump without hammering the hub's ADC round-trip.
    public static final double CURRENT_SAMPLE_SECONDS = 0.05;

    private final DcMotorEx motor;
    private double currentAmps = Double.NaN, lastCurrentSample = Double.NEGATIVE_INFINITY;
    private double commandedPower = 0.0;

    public IntakeSubsystem(HardwareMap hardwareMap) {
        motor = NamedHardware.requireMotor(hardwareMap, HW_INTAKE_MOTOR);
        motor.setPower(0.0);
        motor.setDirection(MOTOR_DIRECTION);
        // Turret yaw feedback shares this channel: never STOP_AND_RESET_ENCODER or regulate on it.
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void setIntakePower(double power) { setIntakePower(power, System.nanoTime()*1e-9); }

    /** Same command with the control loop's clock, so ball-current sampling follows simulated time too. */
    public void setIntakePower(double power, double now) {
        commandedPower = Range.clip(power, -1.0, 1.0);
        motor.setPower(commandedPower);
        if (now-lastCurrentSample >= CURRENT_SAMPLE_SECONDS) {
            currentAmps = motor.getCurrent(org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit.AMPS);
            lastCurrentSample = now;
        }
    }

    public double getCommandedPower() { return commandedPower; }
    /** Latest sampled motor current, or NaN before the first 20 Hz sample. */
    public double getCurrentAmps() { return currentAmps; }

    /**
     * GP1 right bumper intakes forward; left bumper reverses. Both bumpers held together reverse at full power:
     * the competition purge, which also reverses the transfer (see {@link CompetitionShotPipeline}).
     */
    public void setBumperInputs(boolean rightBumper, boolean leftBumper) {
        setIntakePower(leftBumper ? -1.0 : rightBumper ? 1.0 : 0.0);
    }

    public void stop() {
        commandedPower = 0; motor.setPower(0);
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Intake current (A, 20 Hz)", currentAmps);
        telemetry.addData("Intake Power", "%+.2f (open loop)", commandedPower);
    }
}
