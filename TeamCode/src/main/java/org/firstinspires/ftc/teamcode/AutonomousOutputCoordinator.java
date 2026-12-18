package org.firstinspires.ftc.teamcode;

import java.util.HashMap;
import java.util.Map;

/**
 * Latched desired outputs, independent of Ivy's temporary command locks. No hardware reads. Each loop the latched
 * step requests are handed to the competition TeleOp's own arbitration ({@link CompetitionShotPipeline}): the shot
 * coordinator for aim and firing, then {@link CompetitionShotPipeline#feed} for gate, transfer and intake, so a
 * Zenith step does what the matching TeleOp control does.
 */
public final class AutonomousOutputCoordinator {
    public enum Mode { MANUAL, AUTO, OFF }
    private final Map<String, Long> generations = new HashMap<>();
    private Mode yaw = Mode.MANUAL, hood = Mode.MANUAL, flywheel = Mode.OFF;
    private boolean loading, automaticFeed, manualFeed, gateOnly, inhibited, intakeForced;
    private double intakePower, rpm;
    /**
     * Fallback flywheel RPM for automatic RPM without a calibrated solution, initialized to the competition idle
     * target ({@link CompetitionShotPipeline#FLYWHEEL_IDLE_RPM}): the last positive RPM an autonomous step set.
     */
    private double manualRpm = CompetitionShotPipeline.FLYWHEEL_IDLE_RPM;
    // The final TeleOp's shot / feed / transfer / intake arbitration: continuous feed (gate and transfer together),
    // automatic collection paused while shooting or inhibited, reverse intake pausing stage-1 loading.
    private final CompetitionShotPipeline pipeline = new CompetitionShotPipeline();
    private final CompetitionShotPipeline.Request request = new CompetitionShotPipeline.Request();
    private final AutoAimAdjustments trims = new AutoAimAdjustments();
    private AutonomousShotPresets.Preset preset;

    /** A timed command may clean up only channels it still owns. */
    public Map<String, Long> claim(String... channels) {
        Map<String, Long> lease = new HashMap<>();
        for (String channel : channels) {
            long next = generations.getOrDefault(channel, 0L) + 1;
            generations.put(channel, next); lease.put(channel, next);
        }
        return lease;
    }
    public boolean owns(Map<String, Long> lease, String channel) {
        return lease != null && lease.containsKey(channel) && lease.get(channel).equals(generations.get(channel));
    }
    /**
     * Intake request: positive = TeleOp's automatic collection at that power (stops on a confirmed full queue,
     * pauses while shooting or inhibited); negative = TeleOp LB at that power (reverse, pauses stage-1 loading,
     * allowed on a full queue); 0 = off. Ends {@link #intakeForce}.
     */
    public void intake(double power) { intakePower = power; intakeForced = false; }
    /**
     * TeleOp RB: intake and stage-1 loading forward, past a confirmed full queue. Latched until the next intake
     * request or {@link #stopAll}; feed inhibit, a requested feed or a gate-only opening still pause stage 1.
     */
    public void intakeForce() { intakePower = 1; intakeForced = true; }
    public boolean intakeForced() { return intakeForced; }
    public double requestedIntakePower() { return intakePower; }
    public void loading(boolean enabled) { loading = enabled; }
    public boolean loading() { return loading; }
    public void aim(boolean spin) {
        preset = null; yaw = hood = Mode.AUTO; flywheel = spin ? Mode.AUTO : Mode.OFF;
        clearFeed();
    }
    public void aimOff() { yaw = hood = Mode.MANUAL; flywheel = Mode.OFF; rpm = 0; preset = null; trims.reset(); clearFeed(); }
    /** TeleOp's GP2 auto-aim trims (yaw deg, hood deg, RPM), clipped to {@link AutoAimAdjustments}' bounds. */
    public void trims(double yawDeg, double hoodDeg, double rpmTrim) { trims.set(yawDeg, hoodDeg, rpmTrim); }
    /** The latched trims, read-only use (tests and telemetry). */
    AutoAimAdjustments currentTrims() { return trims; }
    public void manualYaw() { yaw = Mode.MANUAL; preset = null; automaticFeed = false; }
    public void manualHood() { hood = Mode.MANUAL; preset = null; automaticFeed = false; }
    public void rpm(double value) {
        flywheel = value == 0 ? Mode.OFF : Mode.MANUAL; rpm = value; preset = null; automaticFeed = false;
        if (value > 0) manualRpm = value;
    }
    /** The RPM automatic aim holds without a calibrated solution (competition TeleOp's idle fallback). */
    public double manualRpm() { return manualRpm; }
    public void prepare(AutonomousShotPresets.Preset value) {
        preset = value; yaw = hood = Mode.MANUAL; flywheel = Mode.MANUAL; rpm = value.outputRpm; clearFeed();
    }
    public void requestAutomaticFeed() { automaticFeed = true; manualFeed = gateOnly = false; }
    public void requestManualFeed() { manualFeed = true; automaticFeed = gateOnly = false; }
    public void gateOnly() { clearFeed(); gateOnly = true; loading = false; }
    public void clearFeed() { automaticFeed = manualFeed = gateOnly = false; }
    public void inhibit(boolean value) { inhibited = value; clearFeed(); }
    public void stopAll() {
        intake(0); loading = false; aimOff();
        claim("drive", "intake", "transfer", "gate", "turretYaw", "hood", "flywheel", "depollinator", "pollenCamera", "limelight",
                "slide", "lights");
    }
    public Mode yawMode() { return yaw; }
    public Mode hoodMode() { return hood; }
    public Mode flywheelMode() { return flywheel; }
    public boolean aiming() { return yaw == Mode.AUTO || hood == Mode.AUTO || flywheel == Mode.AUTO; }
    public boolean automaticFeed() { return automaticFeed && !inhibited &&
            (preset != null || (yaw == Mode.AUTO && hood == Mode.AUTO && flywheel == Mode.AUTO)); }
    public boolean manualFeed() { return manualFeed && !inhibited; }
    public boolean feedRequested() { return automaticFeed || manualFeed; }
    public boolean inhibited() { return inhibited; }
    public boolean gateOnlyRequested() { return gateOnly && !inhibited; }

    /** Apply resolved mechanism requests once, after this loop's scheduler execution. */
    public void apply(double now, MotionSample sample, TurretSubsystem turret, ShotCoordinator shots,
                      FiringCoordinator firing, GateSubsystem gate, TransferSubsystem transfer, IntakeSubsystem intake) {
        pipeline.beginLoop(now, firing); // keeps the shared firing coordinator in continuous mode
        if (shots != null) {
            if (preset != null) shots.updatePreset(now, sample, preset, automaticFeed(), manualFeed(), inhibited);
            else {
                shots.setAutoAimAdjustments(now, trims);
                shots.update(now, sample, aiming(), automaticFeed(), manualFeed(), inhibited,
                    flywheel == Mode.OFF, yaw == Mode.AUTO, hood == Mode.AUTO, flywheel == Mode.AUTO);
                // Automatic RPM with no calibrated solution holds the idle fallback, never a stopped flywheel.
                CompetitionShotPipeline.holdManualRpmWithoutSolution(turret, shots, aiming(), flywheel == Mode.AUTO,
                        manualRpm);
            }
            if (flywheel == Mode.MANUAL) turret.setShooterRpm(rpm);
        } else firing.update(now, false, manualFeed(), inhibited, false, false, false, false, "No shooting hardware");
        // Same-loop servo write of the yaw target resolved above.
        if (turret != null) turret.applyYawCommand(now);
        // Gate, transfer and intake with TeleOp's own rules (cached sensors: BioBuzzRobot read them this loop).
        pipeline.feed(now, firing, gate, transfer, intake, feedRequest(), false);
    }

    /** This loop's latched step requests in TeleOp's terms ({@link CompetitionShotPipeline.Request}). */
    private CompetitionShotPipeline.Request feedRequest() {
        // A pending feed request keeps shooting "busy" (TeleOp LT / A held): automatic collection and loading pause.
        request.automaticFeed = automaticFeed;
        request.manualFeed = manualFeed;
        request.inhibit = inhibited;
        // intakeForce = RB; a negative request = LB at that power; a positive one = automatic collection at that power.
        request.intakeForward = intakeForced;
        request.intakeReverse = !intakeForced && intakePower < 0;
        request.intakeAutomatic = !intakeForced && intakePower > 0;
        request.intakePowerScale = intakeForced ? 1 : Math.abs(intakePower);
        // Stage-1 loading is a latched step choice in autos (loadOn / loadOff; TeleOp always loads). The force (RB)
        // loads without it, and a gate-only opening never loads balls through the open gate.
        request.holdLoading = (!loading && !intakeForced) || gateOnlyRequested();
        request.gateHeldOpen = gateOnlyRequested();
        return request;
    }
}
