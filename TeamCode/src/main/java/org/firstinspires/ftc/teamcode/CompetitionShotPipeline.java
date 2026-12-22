package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.teamcode.opmodes.teleop.MecanumTeleOp;

/**
 * Competition TeleOp's shot, feed, transfer and intake arbitration as one shared coordinator. {@link MecanumTeleOp}
 * drives it from the gamepads (RT aims the turret, hood/RPM always follow the shot table, RT + LT automatic fire,
 * GP1 A / GP2 RT manual feed, GP2 LT inhibit, bumpers);
 * {@link PlannerRobot} drives it from path-planner steps (volley, aim, spin, shoot, intake, transfer, gate), so a
 * planner auto aims, spins up, waits for readiness and feeds with exactly the code TeleOp uses. Zenith autos
 * ({@link AutonomousOutputCoordinator}) use its {@link #feed} (gate, transfer and intake arbitration) and
 * {@link #holdManualRpmWithoutSolution} with their own latched step requests.
 *
 * <p>Plain class: no hardware of its own, no loops, no sleep(). Per loop, in TeleOp's order:
 * <ol>
 *   <li>{@link #beginLoop} (keeps the firing coordinator in competition continuous mode);</li>
 *   <li>after {@code turret.update()} and any manual yaw: {@link #aim}, then the caller's
 *       {@code turret.applyYawCommand()} (or {@link #aimUnavailable} when there is no turret);</li>
 *   <li>{@link #feed}: gate, transfer and intake from this loop's firing state.</li>
 * </ol>
 */
public final class CompetitionShotPipeline {
    /** Idle flywheel output RPM when no calibrated automatic solution is available. */
    public static final double FLYWHEEL_IDLE_RPM = 3000.0;
    /** Competition TeleOps and planner autos regulate the flywheel with bang-bang + feedforward fusion. */
    public static final TurretSubsystem.ShooterController FLYWHEEL_CONTROLLER =
            TurretSubsystem.ShooterController.BANG_BANG_FUSION;

    /**
     * Competition turret setup shared by both TeleOps, planner autos and Zenith autos: TeleOp's flywheel controller
     * ({@link #FLYWHEEL_CONTROLLER}) and the through-bore encoder yaw correction. Call once in INIT after construction.
     */
    public static void configureTurret(TurretSubsystem turret) {
        turret.setShooterController(FLYWHEEL_CONTROLLER);
        turret.setEncoderCorrectionEnabled(true);
    }

    /** One loop's shot requests. TeleOp fills it from the gamepads every loop; planner steps from their state. */
    public static final class Request {
        /**
         * Automatic solution requested (any active automatic channel; see also the channel flags below).
         * TeleOp: GP1 RT aims the turret; hood and RPM remain automatic on release.
         */
        public boolean aim;
        /**
         * Channels automatic aim controls. TeleOp: yaw while GP1 RT is held, hood and RPM always.
         * Planner aim-only / spin-up-only clear some.
         */
        public boolean controlYaw = true, controlHood = true, controlRpm = true;
        /** TeleOp GP1 RT + LT: feed once the turret, hood and flywheel are ready and stable (either release cancels). */
        public boolean automaticFeed;
        /** TeleOp GP1 A / GP2 RT: continuous feed now, readiness bypassed, transfer at full power. */
        public boolean manualFeed;
        /** TeleOp GP2 LT: gate closed and transfer stopped; overrides firing. */
        public boolean inhibit;
        /** TeleOp RB (forced forward, past full) / LB (reverse). */
        public boolean intakeForward, intakeReverse;
        /**
         * TeleOp GP1 RB + LB held together: the purge. The intake and stage 1 (both linked motors) reverse
         * together at full power, overriding loading, feeds and the other intake requests. The gate and the
         * firing state keep their own rules. GP2 LT inhibit still wins; bumpers on other pads stay a stop for
         * collection.
         */
        public boolean reverseIntakeAndTransfer;
        /** TeleOp's automatic collection: forward while the queue has space. False pauses it (planner intake OFF). */
        public boolean intakeAutomatic = true;
        /** Scale on the arbitrated intake power (TeleOp 1). */
        public double intakePowerScale = 1.0;
        /** Pause stage-1 loading (planner transfer HOLD; TeleOp false). */
        public boolean holdLoading;
        /** Hold the gate open outside a shot (planner gate OPEN; TeleOp false). Inhibit still closes it. */
        public boolean gateHeldOpen;
        /** Flywheel output RPM when not automatically setting RPM, or when automatic RPM has no calibrated solution. */
        public double manualRpm = FLYWHEEL_IDLE_RPM;
    }

    private final CompetitionFeedController feedControl = new CompetitionFeedController();
    private final IntakeQueueController intakeControl = new IntakeQueueController();
    private boolean shotReady;
    private double intakePower;

    /** Call first, before the turret update: keeps firing in competition continuous mode. */
    public void beginLoop(double now, FiringCoordinator firing) {
        feedControl.updateSelection(now, firing);
    }

    /**
     * TeleOp's aim pipeline, after {@code turret.update()} and manual yaw: the manual flywheel speed while not
     * automatically setting RPM, the auto-aim trims, {@link ShotCoordinator#update} (aim, readiness and the firing
     * state machine), and the idle-RPM fallback when automatic RPM has no calibrated solution. TeleOp keeps the
     * hood/RPM channels active without RT (the yaw channel remains RT-gated). The caller writes the yaw servos next
     * with {@code turret.applyYawCommand()}.
     */
    public void aim(double now, TurretSubsystem turret, ShotCoordinator shots, MotionSample sample,
                    AutoAimAdjustments trims, Request request) {
        boolean automatic = request.aim || request.controlHood || request.controlRpm;
        if (!request.controlRpm) turret.setShooterRpm(request.manualRpm);
        shots.setAutoAimAdjustments(now, trims);
        shots.update(now, sample, automatic, request.automaticFeed, request.manualFeed, request.inhibit, false,
                request.controlYaw, request.controlHood, request.controlRpm);
        holdManualRpmWithoutSolution(turret, shots, automatic, request.controlRpm, request.manualRpm);
        shotReady = shots.automaticTrackingReady();
    }

    /**
     * TeleOp's automatic-RPM rule, shared with Zenith autos ({@link AutonomousOutputCoordinator}): while automatic
     * aim owns the RPM but has no calibrated (aimable) solution, the flywheel holds the idle/manual RPM instead of
     * whatever it last had, so a readiness-bypassed feed (GP1 A, or a volley's FIRE fallback) never meets a stopped
     * flywheel. TeleOp applies this whether or not RT is held. Call right after {@link ShotCoordinator#update}.
     */
    public static void holdManualRpmWithoutSolution(TurretSubsystem turret, ShotCoordinator shots, boolean automatic,
                                                    boolean controlRpm, double manualRpm) {
        if (automatic && controlRpm && !shots.solution().aimable) turret.setShooterRpm(manualRpm);
    }

    /** No turret / shot coordinator: manual feed still works (TeleOp's fallback). */
    public void aimUnavailable(double now, FiringCoordinator firing, Request request) {
        firing.update(now, false, request.manualFeed, request.inhibit, false, false, false, false, "Turret unavailable");
        shotReady = false;
    }

    /**
     * Gate, transfer and intake from this loop's firing state (TeleOp's rules): the gate follows the firing
     * coordinator, stage 1 feeds for the whole feed and otherwise loads until full, and automatic collection
     * pauses while shooting and stops on a confirmed full queue. A GP1 purge
     * ({@link Request#reverseIntakeAndTransfer}) reverses the intake and stage 1 together at full power.
     *
     * @param readTransferSensors true: {@code transfer.update()} reads the queue sensor now (TeleOp); false: the
     *                            caller already called {@code transfer.readSensors()} this loop (autonomous)
     */
    public void feed(double now, FiringCoordinator firing, GateSubsystem gate, TransferSubsystem transfer,
                     IntakeSubsystem intake, Request request, boolean readTransferSensors) {
        boolean openGate = firing.gateOpen();
        boolean feedStage1 = feedControl.feedStage1(now, firing);
        // Never true in continuous mode; kept so the transfer logic matches the shared coordinator.
        boolean closedGateStage1 = feedControl.closedGateStage1(firing)
                && !request.inhibit && !request.intakeReverse;
        // GP1 RB + LB: the intake and stage 1 reverse together at full power; GP2 LT still refuses it.
        boolean purge = request.reverseIntakeAndTransfer && !request.inhibit;
        gate.setOpen(openGate || (request.gateHeldOpen && !request.inhibit));
        boolean shootingBusy = request.automaticFeed || request.manualFeed || openGate
                || firing.state() == FiringCoordinator.State.RECOVERY;
        boolean feedBalls = feedControl.feedTransfers(firing, gate.isOpenForFeeding());
        boolean pauseLoading = !purge && !closedGateStage1
                && (request.inhibit || shootingBusy || request.intakeReverse || request.holdLoading);
        boolean forceStage1 = !purge && (closedGateStage1 || (request.intakeForward && !request.intakeReverse));
        // A forced (readiness-bypassed) feed runs the transfer at full power; ordinary shots use the shot power.
        if (readTransferSensors) transfer.update(now, feedBalls, pauseLoading, feedStage1, forceStage1, purge,
                request.manualFeed);
        else transfer.updateCached(now, feedBalls, pauseLoading, feedStage1, forceStage1, purge, request.manualFeed);
        intakePower = intakeControl.update(transfer.isFull(), request.intakeForward, request.intakeReverse,
                request.inhibit || shootingBusy || !request.intakeAutomatic, purge);
        intake.setIntakePower(intakePower * (purge ? 1.0 : request.intakePowerScale), now);
    }

    /** TeleOp's "shot ready" (lights, rumble): current turret / hood / RPM checks; firing adds the stable interval. */
    public boolean shotReady() { return shotReady; }
    /** Arbitrated intake direction from the last {@link #feed}: 1 forward, -1 reverse (or purge), 0 stopped. */
    public double intakePower() { return intakePower; }
}
