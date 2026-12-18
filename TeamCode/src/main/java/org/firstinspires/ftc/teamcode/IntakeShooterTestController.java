package org.firstinspires.ftc.teamcode;

/**
 * Bench intake/index/shooter controls running the competition TeleOp's shooting policy (ported 2026-11-19).
 *
 * <p>Shared with {@link MecanumTeleOp} through {@link CompetitionFeedController}: CONTINUOUS feed only (no
 * staggered mode), automatic RT + LT shots qualified for {@link #READY_STABLE_SECONDS} that keep feeding while the
 * looser feed-continuation check holds, an explicit manual feed that bypasses readiness, an operator inhibit that
 * wins over every feed, and automatic collection / stage-1 loading paused while shooting with the bumper overrides
 * retained.
 *
 * <p>Firing uses the competition coordinator ({@link CompetitionFeedController#firing()}, matched 2026-11-21): the
 * gate opens first and transfer stage 1 starts after the gate delay, and readiness uses the competition
 * {@link ShotReadiness#angleReady} yaw check with no turret-rate requirement. Bench-only differences: motor controls
 * arm only after Back, B, bumpers and triggers are released; Back stops and disarms; the flywheel runs at the
 * selected RPM only while RT is held and is otherwise off (the competition TeleOp's
 * {@link MecanumTeleOp#FLYWHEEL_IDLE_RPM} idle is not used here). Without odometry or a camera the yaw target is
 * the operator's manual turret command rather than the competition auto-aim solution.
 */
public final class IntakeShooterTestController {
    public static final double READY_STABLE_SECONDS = CompetitionFeedController.READY_STABLE_SECONDS;
    public static final double RPM_COARSE_STEP = 100.0;
    public static final double RPM_FINE_STEP = 10.0;
    public static final double TRANSFER_POWER_STEP = 0.1;

    // The competition coordinator: continuous timing; stage 1 starts after the gate-to-transfer delay.
    private final FiringCoordinator firing = CompetitionFeedController.firing();
    private final CompetitionFeedController feedControl = new CompetitionFeedController();
    private final IntakeQueueController intakeControl = new IntakeQueueController();
    private boolean armed, active, spinFlywheel, inhibited, forward, reverse, purge;
    private boolean autoShotReady, shootingBusy, feedStage1, closedGateStage1, manualRequest;

    /** Competition yaw readiness ({@link ShotReadiness#angleReady}): error only, no turret-rate requirement. */
    public static boolean isYawReady(double errorDeg) {
        return ShotReadiness.angleReady(errorDeg);
    }

    /**
     * Feed continuation, the competition loose check: the yaw error and hood still hold and the flywheel is
     * within {@link TurretSubsystem#SHOOTER_LOOSE_READY_TOLERANCE_RPM} of its target, with no turret-rate limit.
     */
    public static boolean isLooseReady(double yawErrorDeg, boolean hoodSettled, double selectedRpm,
                                       double measuredRpm) {
        return RobotMath.finite(yawErrorDeg, selectedRpm, measuredRpm)
                && ShotReadiness.angleReady(yawErrorDeg) && hoodSettled && selectedRpm > 0
                && Math.abs(measuredRpm - selectedRpm) <= TurretSubsystem.SHOOTER_LOOSE_READY_TOLERANCE_RPM;
    }

    /** One press-edge RPM change: coarse +/-100 and fine +/-10, clamped to 0..max flywheel RPM. */
    public static double stepRpm(double rpm, boolean coarseUp, boolean coarseDown, boolean fineUp, boolean fineDown) {
        double delta = ((coarseUp ? 1 : 0) - (coarseDown ? 1 : 0)) * RPM_COARSE_STEP
                + ((fineUp ? 1 : 0) - (fineDown ? 1 : 0)) * RPM_FINE_STEP;
        double next = (Double.isFinite(rpm) ? rpm : 0) + delta;
        return Math.max(0, Math.min(TurretSubsystem.SHOOTER_MAX_RPM, next));
    }

    /** One press-edge transfer-power change: +0.10 up, -0.10 down, clamped to 0..1. */
    public static double stepTransferPower(double power, boolean up, boolean down) {
        double base = Double.isFinite(power) ? power : TransferSubsystem.TRANSFER_POWER;
        double next = base + ((up ? 1 : 0) - (down ? 1 : 0)) * TRANSFER_POWER_STEP;
        return Math.max(0, Math.min(1, Math.round(next * 100.0) / 100.0));
    }

    /**
     * @param load        RB (either gamepad): force intake and stage-1 loading forward
     * @param reverseHeld LB (either gamepad): reverse intake only and pause stage-1 loading
     * @param purgeHeld   GP1 RB + LB together: reverse the intake and stage 1 together at full power (purge)
     * @param spin        GP1 RT: run the flywheel at the selected RPM and prepare the automatic shot
     * @param feed        GP1 LT: with RT, fire automatically once ready
     * @param manualFeed  GP1 B or GP2 RT: feed immediately, readiness bypassed
     * @param inhibit     GP2 LT: force the gate closed and stop the transfer; overrides every feed
     * @param stop        GP1 Back, rehome or a controller switch: stop outputs and disarm until controls are released
     */
    public void update(double now, boolean load, boolean reverseHeld, boolean spin, boolean feed,
                       boolean manualFeed, boolean inhibit, boolean stop, boolean homed,
                       boolean tightReady, boolean looseReady) {
        update(now, load, reverseHeld, spin, feed, manualFeed, inhibit, stop, homed, tightReady, looseReady, false);
    }

    /**
     * @param purge GP1 RB + LB held together: the intake and stage 1 (both linked motors) reverse together at full
     *              power, like competition. GP2 LT still stops the transfer.
     */
    public void update(double now, boolean load, boolean reverseHeld, boolean spin, boolean feed,
                       boolean manualFeed, boolean inhibit, boolean stop, boolean homed,
                       boolean tightReady, boolean looseReady, boolean purgeHeld) {
        if (stop) armed = false;
        else if (!load && !reverseHeld && !spin && !feed && !manualFeed) armed = true;
        active = armed && !stop;
        spinFlywheel = active && spin;
        inhibited = inhibit;
        forward = active && load;
        reverse = active && reverseHeld;
        purge = active && purgeHeld && !inhibit;
        boolean autoRequest = spinFlywheel && feed;
        manualRequest = active && manualFeed;

        feedControl.updateSelection(now, firing);
        // Same firing call as the competition ShotCoordinator; a stopped or unarmed bench inhibits like GP2 LT.
        firing.update(now, autoRequest, manualRequest, inhibit || !active, false, homed, tightReady, looseReady,
                homed ? "Waiting for flywheel" : "Waiting for turret home");
        autoShotReady = spinFlywheel && homed && tightReady && !inhibit;
        feedStage1 = feedControl.feedStage1(now, firing);
        closedGateStage1 = feedControl.closedGateStage1(firing) && !inhibit && !reverse;
        shootingBusy = autoRequest || manualRequest || firing.gateOpen()
                || firing.state() == FiringCoordinator.State.RECOVERY;
    }

    public boolean armed() { return armed; }
    /** Armed with RT held: run the selected RPM. Otherwise the bench flywheel is off (no idle). */
    public boolean spinFlywheel() { return spinFlywheel; }
    /** RT held and the shot would qualify now (drives the GP1 rumble and shooter light like competition). */
    public boolean autoShotReady() { return autoShotReady; }
    public boolean manualFeedRequested() { return manualRequest; }
    public boolean shootingBusy() { return shootingBusy; }
    /** Competition continuous: the transfer feeds whenever firing is feeding, after the gate delay. */
    public boolean feedTransfer(boolean gateReady) { return feedControl.feedTransfers(firing, gateReady); }
    public boolean feedStage1() { return feedStage1; }
    /** Never true in continuous mode; kept so the transfer logic matches the competition loop. */
    public boolean closedGateStage1() { return closedGateStage1; }
    /** Competition loading pause: inhibit, any shot activity or reverse, plus a stopped/unarmed bench. */
    public boolean pauseLoading() {
        return !purge && !closedGateStage1 && (!active || inhibited || shootingBusy || reverse);
    }
    /** Competition RB override: stage 1 loads past full while forward is held without reverse. */
    public boolean forceStage1Loading() { return !purge && (closedGateStage1 || (forward && !reverse)); }
    /** GP1 RB + LB purge: reverse stage 1 with the intake (see {@link TransferSubsystem#REVERSE_POWER}). */
    public boolean reverseTransfer() { return purge; }
    public double intakePower(boolean full) {
        return active ? intakeControl.update(full, forward, reverse, inhibited || shootingBusy, purge) : 0.0;
    }
    public FiringCoordinator firing() { return firing; }
}
