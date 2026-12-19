package org.firstinspires.ftc.teamcode;

/**
 * Hardware-free slide control: counts Axon analog turns and drives toward fully down (0) or
 * fully up ({@link #MAX_TRAVEL_DEG}), or jogs slowly between them and
 * holds there. Positive power and positive position both mean UP.
 * The slide servo has been powered from the 6 V servo injector since 2026-12-14, so the timeout
 * and rated-travel figures below use the Axon MAX+ 6.0 V speed, not the old 4.8 V Hub-rail speed.
 * Called once per loop; never blocks.
 */
public final class LinearSlideController {

    public enum State { DOWN, MOVING_UP, UP, MOVING_DOWN, JOG, MANUAL, FAULT }

    // Servo-output degrees from fully down (the angle read at INIT) to fully up, counterclockwise viewed from the
    // servo face, during which the analog angle falls. Set 2026-11-20: 1.75 turns (630 deg), then the team found the
    // slide can move another 70 deg, so 700 deg (about 1.94 turns).
    public static final double MAX_TRAVEL_DEG = 630.0 + 70.0;
    public static final boolean TRAVEL_MEASURED = true;

    /** Axon MAX+ rated shaft speed on the slide's 6 V injector supply (deg/s). */
    public static final double RATED_SERVO_DEG_PER_SECOND = AxonMaxPlus.DEGREES_PER_SECOND_AT_6V;
    /** Unloaded full travel at the rated 6 V speed (s); the controller timeout keeps a 4x margin. */
    public static final double RATED_FULL_TRAVEL_SECONDS = MAX_TRAVEL_DEG / RATED_SERVO_DEG_PER_SECOND;

    // Proportional power per degree of error; 100 deg of error requests full power.
    public static final double KP_POWER_PER_DEG = 0.01;
    public static final double MAX_POWER = 1.0;
    // Smallest power used while moving, so the CR servo does not stall in its neutral deadband.
    public static final double MIN_MOVING_POWER = 0.10;
    public static final double TOLERANCE_DEG = 3.0;
    // Once settled, only correct again after drifting this far.
    public static final double HOLD_RECOVER_DEG = 2 * TOLERANCE_DEG;
    // Extra power while holding UP, if the slide sags under gravity. 0 = unpowered hold.
    public static final double HOLD_POWER_UP = 0.0;
    // Never drive further past either end than this.
    public static final double LIMIT_MARGIN_DEG = 10.0;

    // Fine control (GP2 left stick Y): power rises from MIN_MOVING_POWER just past the deadband to this at full stick,
    // about 157 deg/s rated and 4.5 s for full travel (unloaded).
    public static final double JOG_MAX_POWER = 0.30;
    // Wide enough that clicking the same stick (slide down) does not jog.
    public static final double JOG_STICK_DEADBAND = 0.15;

    // Faults. A stall is less than STALL_MIN_PROGRESS_DEG of travel within STALL_WINDOW_SECONDS.
    public static final double STALL_WINDOW_SECONDS = 0.5;
    public static final double STALL_MIN_PROGRESS_DEG = 5.0;
    // Moving this far the wrong way means SERVO_DIRECTION / ENCODER_INVERTED disagree.
    public static final double WRONG_WAY_DEG = 30.0;
    // Overall limit: 1 s plus the travel at a quarter of the rated Axon MAX+ speed on the 6 V injector
    // (521.74 deg/s; the old 4.8 V Hub rail was 428.57 deg/s). At 6 V this is 6.37 s instead of 7.53 s,
    // and the unloaded full-travel time is 1.34 s instead of 1.63 s.
    public static final double TIMEOUT_SPEED_FRACTION = 0.25;
    public static final double MOVE_TIMEOUT_SECONDS =
            1.0 + MAX_TRAVEL_DEG / (TIMEOUT_SPEED_FRACTION * RATED_SERVO_DEG_PER_SECOND);
    // The analog angle is ambiguous past half a turn per loop.
    public static final double MAX_UNWRAP_STEP_DEG = 180.0;
    // Longest loop gap whose possible motion is still under the half-turn unwrap limit.
    public static final double MAX_LOOP_GAP_SECONDS = MAX_UNWRAP_STEP_DEG / RATED_SERVO_DEG_PER_SECOND;

    private final boolean encoderInverted;
    private final double maxTravelDeg;
    private final double moveTimeoutSeconds;
    private boolean hasReading = false;
    private double previousRawDeg;
    private double lastUpdateAt = Double.NaN;
    private double positionDeg;
    private boolean upCommanded = false;
    private State state = State.DOWN;
    private double power = 0.0;
    private double manualPower = Double.NaN;
    private boolean moving = false;
    private boolean jogging = false;
    private double jogPower = 0.0, jogHoldDeg = 0.0;
    private boolean jogDriving = false; // false once the release position is captured
    private boolean jogArmed = false; // the stick must be seen centered before it may jog
    private double moveStartedAt, moveStartError;
    private double progressCheckAt, progressCheckPositionDeg;
    private String faultReason = "";

    public LinearSlideController(boolean encoderInverted) {
        this(encoderInverted, MAX_TRAVEL_DEG, MOVE_TIMEOUT_SECONDS);
    }

    LinearSlideController(boolean encoderInverted, double maxTravelDeg, double moveTimeoutSeconds) {
        if (!(maxTravelDeg > 0) || !(moveTimeoutSeconds > 0))
            throw new IllegalArgumentException("Invalid slide travel or timeout");
        this.encoderInverted = encoderInverted;
        this.maxTravelDeg = maxTravelDeg;
        this.moveTimeoutSeconds = moveTimeoutSeconds;
    }

    /** Declares the current analog angle as fully down (position 0). */
    public void zero(double rawDeg) {
        previousRawDeg = rawDeg;
        lastUpdateAt = Double.NaN;
        positionDeg = 0.0;
        hasReading = true;
    }

    public void toggle(double now) { command(!upCommanded, now); }
    public void raise(double now) { command(true, now); }
    public void lower(double now) { command(false, now); }

    private void command(boolean up, double now) {
        upCommanded = up;
        manualPower = Double.NaN;
        faultReason = "";
        endJog();
        moving = true;
        moveStartedAt = progressCheckAt = now;
        progressCheckPositionDeg = positionDeg;
        moveStartError = Math.abs(targetDeg() - positionDeg);
        state = up ? State.MOVING_UP : State.MOVING_DOWN;
    }

    /**
     * Fine control, called every loop: stick -1..1, positive = up. Stays inside 0..max travel and holds the position
     * where the stick is released. While {@code inhibit} is set (a raise/lower button is held) the stick is ignored.
     * After that, a raise/lower command, a fault or START, the stick must return to center before it jogs again.
     */
    public void jog(double stick, boolean inhibit, double now) {
        if (inhibit) {
            jogArmed = false;
            jogPower = 0.0;
            return;
        }
        double deflection = Math.min(1.0, Math.abs(stick));
        if (!(deflection > JOG_STICK_DEADBAND)) { // also catches NaN
            jogArmed = true;
            jogPower = 0.0;
            return;
        }
        if (!jogArmed) return;
        double fraction = (deflection - JOG_STICK_DEADBAND) / (1.0 - JOG_STICK_DEADBAND);
        double requested = Math.copySign(MIN_MOVING_POWER + fraction * (JOG_MAX_POWER - MIN_MOVING_POWER), stick);
        if (!jogging || requested * jogPower <= 0) { // new jog or reversal: restart the stall window
            progressCheckAt = now;
            progressCheckPositionDeg = positionDeg;
        }
        jogging = true;
        jogDriving = true;
        jogPower = requested;
        upCommanded = requested > 0;
        moving = false;
        manualPower = Double.NaN;
        faultReason = "";
        state = State.JOG;
    }

    private void endJog() {
        jogging = false;
        jogArmed = false;
        jogPower = 0.0;
    }

    /**
     * Test only: open-loop power with no limits, for finding the top. NaN releases the stick:
     * the slide stays unpowered where it is (no drive back to the old target) until the next command.
     */
    public void setManualPower(double power, double now) {
        if (Double.isNaN(power)) {
            if (!Double.isNaN(manualPower)) manualPower = 0.0;
            return;
        }
        endJog();
        manualPower = Math.max(-1.0, Math.min(1.0, power));
        moving = false;
        faultReason = "";
        state = State.MANUAL;
    }

    /** Stops output until the next command. */
    public void stop() {
        endJog();
        moving = false;
        manualPower = Double.NaN;
        power = 0.0;
        if (state != State.FAULT) state = upCommanded ? State.UP : State.DOWN;
    }

    /** Unwraps one analog reading (counts turns) without computing power. */
    public void observe(double rawDeg) {
        if (!hasReading) zero(rawDeg);
        double delta = rawDeg - previousRawDeg;
        while (delta > MAX_UNWRAP_STEP_DEG) delta -= 360.0;
        while (delta < -MAX_UNWRAP_STEP_DEG) delta += 360.0;
        previousRawDeg = rawDeg;
        positionDeg += encoderInverted ? -delta : delta;
    }

    /** Unwraps one analog reading and returns this loop's CR servo power. */
    public double update(double now, double rawDeg) {
        // A gap long enough for more than half a turn (about 0.345 s at the rated speed) would fold
        // the analog wrap into the wrong turn and shift the position by 360 deg: fault instead.
        if (hasReading && Double.isFinite(lastUpdateAt) && now > lastUpdateAt) {
            double gap = now - lastUpdateAt;
            if (gap > MAX_LOOP_GAP_SECONDS) {
                lastUpdateAt = now;
                return fault(String.format(java.util.Locale.US,
                        "loop gap %.3f s exceeds slide unwrap limit %.3f s: position ambiguous",
                        gap, MAX_LOOP_GAP_SECONDS));
            }
        }
        lastUpdateAt = now;
        observe(rawDeg);
        if (!Double.isNaN(manualPower)) return power = manualPower;
        if (state == State.FAULT) return power = 0.0;
        if (jogging) return updateJog(now);

        double error = targetDeg() - positionDeg;
        if (moving) {
            if (Math.abs(error) <= TOLERANCE_DEG) {
                moving = false;
            } else if (Math.abs(error) > moveStartError + WRONG_WAY_DEG) {
                return fault("moving wrong way: check SERVO_DIRECTION / ENCODER_INVERTED");
            } else if (now - moveStartedAt > moveTimeoutSeconds) {
                return fault(String.format(java.util.Locale.US, "not there after %.1f s", moveTimeoutSeconds));
            } else if (now - progressCheckAt >= STALL_WINDOW_SECONDS) {
                if (Math.abs(positionDeg - progressCheckPositionDeg) < STALL_MIN_PROGRESS_DEG)
                    return fault("stalled: jam, unplugged servo or unplugged encoder");
                progressCheckAt = now;
                progressCheckPositionDeg = positionDeg;
            }
        }

        if (moving) {
            state = upCommanded ? State.MOVING_UP : State.MOVING_DOWN;
            power = proportional(error);
        } else {
            state = upCommanded ? State.UP : State.DOWN;
            // Settled: hold, and only nudge back after a noticeable drift (no timeout here).
            power = Math.abs(error) > HOLD_RECOVER_DEG ? proportional(error)
                    : upCommanded ? HOLD_POWER_UP : 0.0;
        }
        if (positionDeg > maxTravelDeg + LIMIT_MARGIN_DEG && power > 0) power = 0.0;
        if (positionDeg < -LIMIT_MARGIN_DEG && power < 0) power = 0.0;
        return power;
    }

    private double updateJog(double now) {
        if (jogDriving) jogHoldDeg = Math.max(0.0, Math.min(maxTravelDeg, positionDeg));
        if (jogPower == 0.0) { // released: hold here, and only nudge back after a noticeable drift
            jogDriving = false;
            double error = jogHoldDeg - positionDeg;
            return power = Math.abs(error) > HOLD_RECOVER_DEG ? proportional(error) : 0.0;
        }
        double remainingDeg = jogPower > 0 ? maxTravelDeg - positionDeg : positionDeg;
        if (remainingDeg <= 0) { // at the end of travel: no power, so no stall either
            progressCheckAt = now;
            progressCheckPositionDeg = positionDeg;
            return power = 0.0;
        }
        if (now - progressCheckAt >= STALL_WINDOW_SECONDS) {
            if (Math.abs(positionDeg - progressCheckPositionDeg) < STALL_MIN_PROGRESS_DEG)
                return fault("stalled: jam, unplugged servo or unplugged encoder");
            progressCheckAt = now;
            progressCheckPositionDeg = positionDeg;
        }
        // Slow down close to the end, like a full raise or lower.
        return power = Math.copySign(Math.min(Math.abs(jogPower), Math.abs(proportional(remainingDeg))), jogPower);
    }

    private double proportional(double error) {
        double magnitude = Math.max(MIN_MOVING_POWER, Math.min(MAX_POWER, Math.abs(KP_POWER_PER_DEG * error)));
        return Math.copySign(magnitude, error);
    }

    private double fault(String reason) {
        endJog();
        moving = false;
        state = State.FAULT;
        faultReason = reason;
        return power = 0.0;
    }

    public double targetDeg() { return jogging ? jogHoldDeg : upCommanded ? maxTravelDeg : 0.0; }
    public double getPositionDeg() { return positionDeg; }
    public double getPower() { return power; }
    public State getState() { return state; }
    public String getFaultReason() { return faultReason; }
    public boolean isUpCommanded() { return upCommanded; }
    public double getMaxTravelDeg() { return maxTravelDeg; }
}
