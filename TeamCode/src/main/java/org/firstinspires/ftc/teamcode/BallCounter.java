package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.Locale;

/**
 * Estimates how many balls are in the intake / transfer queue for the intake status light. It is an operator
 * aid only: the transfer still uses the confirmed full sensor for its loading interlocks, and no shot decision
 * depends on this count.
 *
 * <p>Each new ball makes the distance sensor blip as it passes the fourth-ball position; the fourth ball then
 * holds it HIGH. A ball also briefly raises the intake motor current above its free-run draw. Both are counted
 * independently and the larger count is shown, so a missed sensor blip or a weak current bump does not lose a
 * ball and one ball is never counted twice. A confirmed full sensor is authoritative (four).
 *
 * <p>Any real feed (automatic, timed or manual) assumes all four balls leave: both counts reset to zero and the
 * outgoing HIGH is ignored until the sensor reads LOW again. Reverse intake never counts a ball, and it drops a
 * current-only ball that never reached the sensor. The current baseline is learned while the intake free-runs,
 * so the spike threshold follows battery voltage and motor drag.
 */
public final class BallCounter {
    public static final int CAPACITY = TransferSubsystem.QUEUE_CAPACITY_BALLS;

    /** Intake free-run current is learned with these per-sample rates (20 Hz sampling) while no ball is near. */
    public static final double BASELINE_DOWN_ALPHA = 0.20, BASELINE_UP_ALPHA = 0.02;
    /** Ignore the first fraction of a second after collection (re)starts: motor inrush is not a ball. */
    public static final double CURRENT_ARM_SECONDS = 0.20;
    /** A ball raises the intake current at least this far above free-run (and above the absolute floor). */
    public static final double SPIKE_DELTA_AMPS = 1.0, SPIKE_MIN_AMPS = 1.5;
    /** Hysteresis: a current spike ends below this fraction of its trigger. */
    public static final double SPIKE_RELEASE_FRACTION = 0.6;
    /** Two current spikes closer than this are one ball; the baseline waits this long after an event. */
    public static final double CURRENT_BALL_COOLDOWN_SECONDS = 0.25, BASELINE_CALM_SECONDS = 0.5;
    /** A sensor blip this soon after the previous one is the same ball rattling under the sensor. */
    public static final double SENSOR_BALL_COOLDOWN_SECONDS = 0.20;
    /** A forward command below this is not pulling a ball in. */
    public static final double FORWARD_POWER_MIN = 0.1;

    /** Bench / Dashboard overrides; the defaults are the tuning constants above. */
    public double spikeDeltaAmps = SPIKE_DELTA_AMPS;
    public double spikeMinAmps = SPIKE_MIN_AMPS;

    private int sensorBalls, currentBalls;
    private boolean sensorHigh, feeding, masked, full;
    private boolean counting;
    private double countingSince = Double.NaN;
    private double baseline = Double.NaN;
    private boolean spike;
    private double lastSensorBall = Double.NEGATIVE_INFINITY, lastCurrentBall = Double.NEGATIVE_INFINITY;
    private double lastEventAt = Double.NEGATIVE_INFINITY;
    private String lastEvent = "none";

    /**
     * One control-loop sample.
     *
     * @param sensorHigh  the digital full sensor's raw state (HIGH near a ball)
     * @param full        the transfer's confirmed full state (0.5 s continuous HIGH)
     * @param feeding     {@link FiringCoordinator#feeding()}: a shot is actually moving balls
     * @param intakePower the commanded intake power, -1 reverse to +1 forward
     * @param intakeAmps  the latest intake motor current, or NaN when no sample is available
     */
    public void update(double now, boolean sensorHigh, boolean full, boolean feeding,
                       double intakePower, double intakeAmps) {
        boolean rose = sensorHigh && !this.sensorHigh;
        this.sensorHigh = sensorHigh;
        this.full = full;

        if (feeding && !this.feeding) reset(now);
        this.feeding = feeding;
        if (!sensorHigh) masked = false;

        boolean forward = intakePower > FORWARD_POWER_MIN;
        if (intakePower < -FORWARD_POWER_MIN && currentBalls > sensorBalls)
            currentBalls = sensorBalls; // A reversed ball never reached the sensor.

        boolean canCount = forward && !feeding && !masked;
        if (canCount && !counting) {
            countingSince = now;
            baseline = Double.NaN;
            spike = false;
        }
        counting = canCount;
        if (!canCount) {
            countingSince = Double.NaN;
            spike = false;
        }

        if (canCount && rose && now - lastSensorBall >= SENSOR_BALL_COOLDOWN_SECONDS) {
            sensorBalls = Math.min(CAPACITY, sensorBalls + 1);
            lastSensorBall = lastEventAt = now;
            lastEvent = "sensor";
        }

        boolean armed = canCount && !Double.isNaN(countingSince)
                && now - countingSince >= CURRENT_ARM_SECONDS;
        // A missing current sample must not be treated as zero, or the learned baseline would be dragged down.
        boolean haveAmps = Double.isFinite(intakeAmps);
        double amps = haveAmps ? intakeAmps : Double.NaN;
        if (armed && haveAmps && Double.isNaN(baseline)) baseline = amps;
        double trigger = Double.isNaN(baseline) ? Double.POSITIVE_INFINITY
                : Math.max(baseline + spikeDeltaAmps, spikeMinAmps);
        boolean bumped = armed && haveAmps && amps > trigger;
        if (bumped && !spike) {
            spike = true;
            if (now - lastCurrentBall >= CURRENT_BALL_COOLDOWN_SECONDS && currentBalls < CAPACITY) {
                currentBalls++;
                lastCurrentBall = lastEventAt = now;
                lastEvent = "current";
            }
        } else if (haveAmps && amps < trigger * SPIKE_RELEASE_FRACTION) {
            // A missing sample tells us nothing; keep the spike latched until a real low sample arrives.
            spike = false;
        }
        if (armed && haveAmps && !bumped && !spike && !Double.isNaN(baseline)
                && now - lastEventAt >= BASELINE_CALM_SECONDS) {
            double alpha = amps < baseline ? BASELINE_DOWN_ALPHA : BASELINE_UP_ALPHA;
            baseline += alpha * (amps - baseline);
        }
    }

    private void reset(double now) {
        sensorBalls = currentBalls = 0;
        lastSensorBall = lastCurrentBall = lastEventAt = now;
        lastEvent = "shot";
        spike = false;
        // The fourth ball holds the sensor HIGH as the shot starts: wait for real space before counting again.
        masked = sensorHigh;
    }

    /** Balls believed to be in the robot, 0..{@link #CAPACITY}; a confirmed full queue shows four. */
    public int count() {
        if (full && !masked && !feeding) return CAPACITY;
        return Math.min(CAPACITY, Math.max(sensorBalls, currentBalls));
    }

    public int sensorBalls() { return sensorBalls; }
    public int currentBalls() { return currentBalls; }
    public boolean masked() { return masked; }
    public double baselineAmps() { return baseline; }
    public String lastEvent() { return lastEvent; }

    /** Verbose diagnostics; the compact light is {@link #count()}. */
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Balls in robot", "%d / %d (sensor %d, current %d%s)", count(), CAPACITY,
                sensorBalls, currentBalls, masked ? ", waiting for LOW" : "");
        telemetry.addData("Ball counter", "free-run %s A | last %s",
                Double.isNaN(baseline) ? "--" : String.format(Locale.US, "%.2f", baseline), lastEvent);
    }
}
