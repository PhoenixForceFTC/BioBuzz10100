package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import java.util.function.DoubleSupplier;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Side linear slide: a single Axon MAX+ in continuous mode on Expansion Hub servo port 5, powered from
 * the 6 V servo injector since 2026-12-14 (it previously ran on the Hub rail), with its analog feedback
 * (white signal wire) on Control Hub analog port 1. Drives fully down or fully up, or jogs slowly between them.
 * The shot blocker is permanently attached to the slide and has no servo (the claw was removed).
 *
 * <p>The 6 V supply gives the rated Axon MAX+ shaft speed (521.74 deg/s) instead of the 4.8 V
 * Hub-rail speed (428.57 deg/s), about 22% faster. The analog feedback is a 0-3.3 V absolute angle
 * over one turn and does not change with the servo supply; turns are counted from INIT. The slide
 * must be fully down when the OpMode is initialized.
 */
public class LinearSlideSubsystem {

    public static final String HW_SLIDE_SERVO = "slide_servo";
    public static final String HW_SLIDE_ENCODER = "slide_encoder";
    public static final String SERVO_MODEL = "Axon MAX+ (continuous mode)";
    // Set both so that positive power raises the slide and the counted position increases going up.
    // The slide rises when the servo turns COUNTERCLOCKWISE viewed from its face, and the Axon's analog angle
    // FALLS going up (2026-11-20), so the encoder is inverted. On the robot (2026-11-20), REVERSE drove the slide
    // DOWN into its bottom stop (the angle rose, then it stalled), so this Axon raises the slide with FORWARD.
    public static final DcMotorSimple.Direction SERVO_DIRECTION = DcMotorSimple.Direction.FORWARD;
    public static final boolean ENCODER_INVERTED = true;
    // Full CR power maps to the Axon's programmed pulse limits.
    public static final int MIN_PULSE_US = AxonMaxPlus.MIN_PULSE_US;
    public static final int MAX_PULSE_US = AxonMaxPlus.MAX_PULSE_US;
    /** Driver-view label: GP1 B raises and X lowers; GP2 right click raises and left click lowers. */
    public static final String DRIVER_LABEL = "Slide (B/RS up, X/LS down)";

    private final CRServo servo;
    private final AnalogInput encoder;
    private final DoubleSupplier clock;
    private final LinearSlideController controller = new LinearSlideController(ENCODER_INVERTED);
    private double voltage, rawDeg;

    public LinearSlideSubsystem(HardwareMap hardwareMap) {
        this(hardwareMap, () -> System.nanoTime() * 1e-9);
    }

    public LinearSlideSubsystem(HardwareMap hardwareMap, DoubleSupplier clock) {
        this.clock = clock;
        servo = hardwareMap.get(CRServo.class, HW_SLIDE_SERVO);
        encoder = hardwareMap.get(AnalogInput.class, HW_SLIDE_ENCODER);
        servo.setDirection(SERVO_DIRECTION);
        if (servo instanceof PwmControl) {
            ((PwmControl) servo).setPwmRange(new PwmControl.PwmRange(MIN_PULSE_US, MAX_PULSE_US));
        }
        servo.setPower(0.0);
        readEncoder();
        controller.zero(rawDeg);
    }

    private void readEncoder() {
        // The Axon analog output is 0-3.3 V over one turn and is independent of the servo supply, so the
        // 6 V injector does not change this scale; maxVoltage is the Control Hub's analog reference.
        voltage = encoder.getVoltage();
        double max = encoder.getMaxVoltage();
        double fraction = max > 0 ? voltage / max : 0.0;
        rawDeg = Math.max(0.0, Math.min(1.0, fraction)) * 360.0;
    }

    /** Call once per loop, after {@code RobotLoop.begin()}. Reads the encoder and writes servo power. */
    public void update() {
        readEncoder();
        servo.setPower(controller.update(clock.getAsDouble(), rawDeg));
    }

    /**
     * INIT loop only: the slide is fully down by definition, so every INIT reading becomes the zero and the last
     * one before START is the down position. The slide stays unpowered. (The robot's first read at construction
     * returned 0 V, so the constructor's zero alone is not trustworthy.)
     */
    public void trackWithoutDriving() {
        readEncoder();
        controller.zero(rawDeg);
        servo.setPower(0.0);
    }

    public void toggle() { controller.toggle(clock.getAsDouble()); }
    public void raise() { controller.raise(clock.getAsDouble()); }
    public void lower() { controller.lower(clock.getAsDouble()); }

    /** Fine control, every loop: stick -1..1 (positive = up); {@code inhibit} while a raise/lower button is held. */
    public void jog(double stick, boolean inhibit) { controller.jog(stick, inhibit, clock.getAsDouble()); }

    /** Test only: open-loop power with no limits; NaN = released (unpowered until the next toggle). */
    public void setManualPower(double power) { controller.setManualPower(power, clock.getAsDouble()); }

    /** Test only: declare the current position fully down. */
    public void rezero() {
        readEncoder();
        controller.zero(rawDeg);
        controller.lower(clock.getAsDouble());
    }

    public void stop() {
        controller.stop();
        servo.setPower(0.0);
    }

    public boolean isUpCommanded() { return controller.isUpCommanded(); }
    public double getPositionDeg() { return controller.getPositionDeg(); }
    public LinearSlideController.State getState() { return controller.getState(); }

    public void addDriverTelemetry(Telemetry telemetry) {
        LinearSlideController.State state = controller.getState();
        if (state == LinearSlideController.State.FAULT) {
            // Separate extend / home buttons: pressing either retries, so name the one that repeats the move.
            telemetry.addData(DRIVER_LABEL, "FAULT: %s | B/RS raises, X/LS lowers (was moving %s)",
                    controller.getFaultReason(), controller.isUpCommanded() ? "UP" : "DOWN");
        } else {
            telemetry.addData(DRIVER_LABEL, "%s | %.0f / %.0f deg%s", state,
                    controller.getPositionDeg(), controller.targetDeg(),
                    LinearSlideController.TRAVEL_MEASURED ? "" : " | TRAVEL NOT MEASURED");
        }
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Slide Servo", "%s | 6 V injector | %.1f deg/s rated",
                SERVO_MODEL, LinearSlideController.RATED_SERVO_DEG_PER_SECOND);
        telemetry.addData("Slide State", "%s%s", controller.getState(),
                controller.getFaultReason().isEmpty() ? "" : ": " + controller.getFaultReason());
        telemetry.addData("Slide Position / Target (deg)", "%.1f / %.1f",
                controller.getPositionDeg(), controller.targetDeg());
        telemetry.addData("Slide Turns (rev)", "%.2f", controller.getPositionDeg() / 360.0);
        telemetry.addData("Slide Encoder (V, raw deg)", "%.3f V | %.1f deg", voltage, rawDeg);
        telemetry.addData("Slide Power", "%+.2f", controller.getPower());
        telemetry.addData("Slide Max Travel (deg)", "%.1f (%s)", controller.getMaxTravelDeg(),
                LinearSlideController.TRAVEL_MEASURED ? "measured" : "PLACEHOLDER");
        telemetry.addData("Slide Rated Full Travel (s)", "%.2f at full power (unloaded, unmeasured)",
                LinearSlideController.RATED_FULL_TRAVEL_SECONDS);
    }
}
