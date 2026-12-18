package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import java.util.function.DoubleSupplier;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Gate with its signal on Expansion Hub servo port 3 and its power from the 6 V servo injector
 * (injector-powered since 2026-12-14; it previously ran on the Hub rail).
 *
 * <p>Hardware history: a goBILDA 2000 Series Dual Mode Super Speed (2000-0025-0004) was replaced by an
 * Axon MINI+ on 2026-12-13. The gate keeps the same opening direction (clockwise from the output shaft,
 * opening still increasing PWM) with a 100-degree swing. The MINI+'s 355-degree span puts that swing at
 * 0.5-&gt;0.2183098592. Closed stays at the servo's electrical center (0.5), and the horn must be splined
 * so that center closes the gate.</p>
 */
public class GateSubsystem {

    public static final String HW_GATE_SERVO = "gate_servo";
    public static final String SERVO_MODEL = "Axon MINI+ (H25T, 355 deg positional)";
    // Axon programmer settings: positional (servo) mode, 355 degrees over 500..2500 us.
    // https://docs.axon-robotics.com/archive/mini and https://docs.axon-robotics.com/archive/programmer
    public static final int MIN_PULSE_US = AxonMiniPlus.MIN_PULSE_US;
    public static final int MAX_PULSE_US = AxonMiniPlus.MAX_PULSE_US;
    public static final double SERVO_TRAVEL_DEG = AxonMiniPlus.PROGRAMMED_TRAVEL_DEG;
    public static final Servo.Direction SERVO_DIRECTION = Servo.Direction.REVERSE;
    // Closed/home is the servo's electrical center: 177.5 deg, position 0.5.
    public static final double CLOSED_ANGLE_DEG = SERVO_TRAVEL_DEG / 2.0;
    // Gate swing: 100 degrees, always opening in the same direction (clockwise from the output shaft).
    public static final double GATE_OPEN_TRAVEL_DEG = 100.0;
    // Logical position angles are BEFORE the REVERSE direction: closed 177.5 deg -> open 77.5 deg.
    // REVERSE maps logical 0.5 -> 0.2183098592 to physical 0.5 -> 0.7816901408: 1500 -> 2063 us,
    // which is 177.5 deg -> 277.5 deg (100 deg CW) in the increasing-PWM-clockwise convention.
    public static final double OPEN_ANGLE_DEG = CLOSED_ANGLE_DEG - GATE_OPEN_TRAVEL_DEG;
    public static final double CLOSED_POSITION = CLOSED_ANGLE_DEG / SERVO_TRAVEL_DEG;
    public static final double OPEN_POSITION = OPEN_ANGLE_DEG / SERVO_TRAVEL_DEG;
    /** Physical shaft angles after REVERSE: the physical shaft travels 177.5 -> 277.5 deg (closed -> open). */
    public static final double CLOSED_PHYSICAL_ANGLE_DEG = SERVO_TRAVEL_DEG - CLOSED_ANGLE_DEG;
    public static final double OPEN_PHYSICAL_ANGLE_DEG = SERVO_TRAVEL_DEG - OPEN_ANGLE_DEG;
    public static final double CLOSED_PHYSICAL_POSITION = 1.0 - CLOSED_POSITION;
    public static final double OPEN_PHYSICAL_POSITION = 1.0 - OPEN_POSITION;
    public static final double TRIGGER_DEADBAND = 0.1;
    // The gate is powered from the 6 V injector, so the 6.0 V column applies
    // (0.090 s/60 deg -> 0.15 s for the 100-degree swing). The team accepted this rated 6 V travel
    // as the real gate delay instead of a separate loaded stopwatch measurement.
    public static final double SECONDS_PER_60_DEG_AT_6V = AxonMiniPlus.SECONDS_PER_60_DEG_AT_6V;
    public static final double RATED_OPEN_TRAVEL_SECONDS = GATE_OPEN_TRAVEL_DEG
            / 60.0 * SECONDS_PER_60_DEG_AT_6V;
    // Extra pause after the rated gate swing before the transfer runs (2026-12-18): 0.10 s.
    public static final double EXTRA_FEED_PAUSE_AFTER_OPEN_SECONDS = 0.10;
    // Command-to-feed delay = Axon MINI+ 6 V rated 100-degree travel (0.15 s) plus the 0.10 s pause
    // after the gate is open, not the old 0.10 s tuned on the faster goBILDA (0.043 s/60 deg).
    // There is no gate position feedback.
    public static final double FEED_DELAY_AFTER_OPEN_COMMAND_SECONDS = RATED_OPEN_TRAVEL_SECONDS
            + EXTRA_FEED_PAUSE_AFTER_OPEN_SECONDS;

    private final Servo servo;
    private boolean open = false;
    private final DoubleSupplier clock;
    private final double feedDelaySeconds;
    private double openedAt;

    public GateSubsystem(HardwareMap hardwareMap) {
        this(hardwareMap, () -> System.nanoTime() * 1e-9);
    }

    public GateSubsystem(HardwareMap hardwareMap, DoubleSupplier clock) {
        this(hardwareMap, clock, FEED_DELAY_AFTER_OPEN_COMMAND_SECONDS);
    }

    /** Per-OpMode feed delay override; other callers keep the shared default. */
    public GateSubsystem(HardwareMap hardwareMap, double feedDelaySeconds) {
        this(hardwareMap, () -> System.nanoTime() * 1e-9, feedDelaySeconds);
    }

    public GateSubsystem(HardwareMap hardwareMap, DoubleSupplier clock, double feedDelaySeconds) {
        if (!Double.isFinite(feedDelaySeconds) || feedDelaySeconds < 0)
            throw new IllegalArgumentException("Invalid gate feed delay");
        this.clock = clock;
        this.feedDelaySeconds = feedDelaySeconds;
        servo = hardwareMap.get(Servo.class, HW_GATE_SERVO);
        if (!(servo instanceof PwmControl)) {
            throw new IllegalArgumentException(HW_GATE_SERVO + " must support PwmControl to configure 500-2500 us PWM");
        }
        servo.setDirection(SERVO_DIRECTION);
        ((PwmControl) servo).setPwmRange(new PwmControl.PwmRange(MIN_PULSE_US, MAX_PULSE_US));
        close();
    }

    public void setOpen(boolean open) {
        boolean opening = open && !this.open;
        this.open = open;
        // Immediate full target for maximum available servo speed; no software ramp.
        servo.setPosition(open ? OPEN_POSITION : CLOSED_POSITION);
        if (opening) openedAt = clock.getAsDouble();
    }

    public void close() {
        setOpen(false);
    }

    /** Gate is commanded open and its command-to-feed delay has elapsed; no position feedback. */
    public boolean isOpenForFeeding() {
        return open && clock.getAsDouble() - openedAt >= feedDelaySeconds;
    }

    public boolean isOpenCommanded() { return open; }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Gate Servo", SERVO_MODEL);
        telemetry.addData("Gate Power", "6 V servo injector (signal from Expansion Hub port 3)");
        telemetry.addData("Gate PWM Range (us)", "%d - %d | %s",
                MIN_PULSE_US, MAX_PULSE_US, SERVO_DIRECTION);
        telemetry.addData("Gate Positions", "closed %.4f / open %.4f",
                CLOSED_POSITION, OPEN_POSITION);
        telemetry.addData("Gate Open Travel (deg)", GATE_OPEN_TRAVEL_DEG);
        telemetry.addData("Gate Rated Open Travel (s)", "%.3f (6.0 V catalog, unmeasured)",
                RATED_OPEN_TRAVEL_SECONDS);
        telemetry.addData("Gate Command-to-Feed Delay (s)", feedDelaySeconds);
        telemetry.addData("Gate Feed Allowed", isOpenForFeeding());
        telemetry.addData("Gate Target Logical Angle (deg, pre-REVERSE)", "%.1f (%s)",
                open ? OPEN_ANGLE_DEG : CLOSED_ANGLE_DEG, open ? "OPEN" : "CLOSED");
        telemetry.addData("Gate Target Physical Shaft Angle (deg)", "%.1f (%s)",
                open ? OPEN_PHYSICAL_ANGLE_DEG : CLOSED_PHYSICAL_ANGLE_DEG, open ? "OPEN" : "CLOSED");
    }
}
