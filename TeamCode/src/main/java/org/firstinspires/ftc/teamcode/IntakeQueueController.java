package org.firstinspires.ftc.teamcode;

/**
 * Automatic queue-based intake direction; either bumper overrides and opposing bumpers stop. One exception: the
 * {@code purge} request (GP1 RB + LB held together) reverses at full power instead of stopping, so the intake
 * carries the same direction as the transfer's purge (see {@link TransferSubsystem#REVERSE_POWER}).
 */
public final class IntakeQueueController {
    /** Automatic intake power once the transfer confirms four balls: stop, never reverse. */
    public static final double FULL_QUEUE_INTAKE_POWER = 0.0;
    /** GP1 RB + LB held together: full reverse, paired with the transfer's {@link TransferSubsystem#REVERSE_POWER}. */
    public static final double PURGE_INTAKE_POWER = -1.0;

    private final double fullQueuePower;

    public IntakeQueueController() { this(FULL_QUEUE_INTAKE_POWER); }

    public IntakeQueueController(double fullQueuePower) {
        if (!Double.isFinite(fullQueuePower) || fullQueuePower < -1 || fullQueuePower > 1)
            throw new IllegalArgumentException("Invalid full-queue intake power");
        this.fullQueuePower = fullQueuePower;
    }

    public double update(boolean full, boolean forwardBumper, boolean reverseBumper) {
        return update(full, forwardBumper, reverseBumper, false);
    }

    /** Pause ordinary collection for firing/inhibit; explicit direction overrides remain available. */
    public double update(boolean full, boolean forwardBumper, boolean reverseBumper, boolean pauseAutomatic) {
        if (forwardBumper || reverseBumper) return (forwardBumper ? 1 : 0) - (reverseBumper ? 1 : 0);
        return pauseAutomatic ? 0 : full ? fullQueuePower : 1;
    }

    /**
     * With {@code purge} (GP1 RB + LB held together) the intake reverses at full power, whatever the bumpers or
     * the queue say. The caller keeps feed inhibit able to refuse the purge.
     */
    public double update(boolean full, boolean forwardBumper, boolean reverseBumper, boolean pauseAutomatic,
                         boolean purge) {
        return purge ? PURGE_INTAKE_POWER : update(full, forwardBumper, reverseBumper, pauseAutomatic);
    }
}
