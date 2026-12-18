package org.firstinspires.ftc.teamcode;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.pedropathing.math.Pose;
import org.horizon36596.zenith.ivy.AutoContext;
import org.horizon36596.zenith.ivy.NamedCommands;
import java.util.Arrays;
import java.util.HashSet;
import java.util.Map;
import java.util.Set;
import java.util.function.BiFunction;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;

/** Validated INIT factories. Units, resources, defaults and bounds also appear in autos/robot.json. */
public final class AutonomousCommands {
    public enum TargetFrame { FIELD, AUTHORED }
    /** Hive cell to aim at: a fixed side, or NEAREST = TeleOp RT's rule (own cell on the robot's half, re-selected). */
    public enum TargetSide { AUDIENCE, FAR, NEAREST }
    /** What a finished volley leaves running: aim + spin, TeleOp's idle RPM, or everything stopped. */
    public enum VolleyAfter { KEEP, IDLE, OFF }
    /** Same defaults as the path planner's volley (T.FEED_SECONDS, T.READY_TIMEOUT_S). */
    static final double VOLLEY_FEED_SECONDS = FallbackAutoController.FEED_SECONDS;
    static final double VOLLEY_READY_TIMEOUT_SECONDS = FallbackAutoController.SPIN_UP_TIMEOUT_SECONDS;
    /** Default bounded wait for the slide and the mid-route tag relocalization (s). */
    static final double SLIDE_TIMEOUT_SECONDS = 5, RELOCALIZE_TIMEOUT_SECONDS = 3;
    private TargetSide selectedSide; // last target latched by select(); null until the first selection
    private final BioBuzzRobot robot;
    private final AutonomousOutputCoordinator out;
    public AutonomousCommands(BioBuzzRobot robot) {
        this.robot = robot; out = robot.outputs;
    }
    public void register() {
        command("intakeOn", "intake", "", (a,c) -> instant(() -> out.intake(1), "intake"));
        command("intakeOff", "intake", "", (a,c) -> instant(() -> out.intake(0), "intake"));
        command("intakeReverse", "intake", "", (a,c) -> instant(() -> out.intake(-1), "intake"));
        command("intakeSet", "intake", "power", (a,c) -> {
            double power = number(a,"power",null,-1,1);
            return instant(() -> out.intake(power), "intake");
        });
        command("intakeRun", "intake", "power,seconds", (a,c) -> {
            double power = number(a,"power",null,-1,1);
            return timed(seconds(a), () -> out.intake(power), () -> false, null,
                    lease -> { if (out.owns(lease,"intake")) { out.intake(0); robot.intake.stop(); } }, false, "intake");
        });
        // TeleOp GP1/GP2 RB: intake AND stage-1 loading forward past a confirmed full queue, until the next intake step.
        command("intakeForce", "intake,transfer", "", (a,c) -> instant(out::intakeForce, "intake","transfer"));
        command("loadOn", "transfer", "", (a,c) -> instant(() -> out.loading(true), "transfer"));
        command("loadOff", "transfer", "", (a,c) -> instant(() -> out.loading(false), "transfer"));
        command("transferStop", "transfer,gate", "", (a,c) -> instant(this::stopFeed, "transfer","gate"));
        command("loadUntilFull", "intake,transfer", "seconds", (a,c) -> timed(seconds(a),
                () -> { out.intake(1); out.loading(true); }, robot.transfer::isFull, null, lease -> {
                    RobotShutdown.stopAll(
                            out.owns(lease,"intake") ? () -> { out.intake(0); robot.intake.stop(); } : null,
                            out.owns(lease,"transfer") ? () -> { out.loading(false); robot.transfer.pause(); } : null);
                }, true, "intake","transfer"));
        command("feedManual", "transfer,gate", "seconds", (a,c) -> feed(seconds(a), false, null));
        command("feedStop", "transfer,gate", "", (a,c) -> instant(this::stopFeed, "transfer","gate"));
        command("gateOpen", "gate,transfer", "seconds", (a,c) -> timed(seconds(a),
                () -> { stopFeed(); out.gateOnly(); }, () -> false, null,
                this::cleanupFeed, false, "gate","transfer"));
        command("gateClose", "gate,transfer", "", (a,c) -> instant(this::stopFeed, "gate","transfer"));
        command("feedInhibit", "gate,transfer", "", (a,c) -> instant(() -> { out.inhibit(true); stopFeed(); }, "gate","transfer"));
        command("feedResume", "gate,transfer", "", (a,c) -> instant(() -> out.inhibit(false), "gate","transfer"));
        command("depollinatorDeploy", "depollinator", "", (a,c) -> instant(robot.depollinator::deploy, "depollinator"));
        command("depollinatorHome", "depollinator", "", (a,c) -> instant(robot.depollinator::home, "depollinator"));
        // TeleOp GP2 right / left stick click: linear slide (fixed shot blocker) fully up / fully down.
        command("slideRaise", "slide", "", (a,c) -> instant(() -> robot.slide.raise(), "slide"));
        command("slideLower", "slide", "", (a,c) -> instant(() -> robot.slide.lower(), "slide"));
        command("waitSlideSettled", "slide", "timeoutSeconds", (a,c) -> {
            double timeout = number(a,"timeoutSeconds",SLIDE_TIMEOUT_SECONDS,.001,28);
            return timed(timeout, () -> {}, () -> robot.slideSettled() && !robot.slideFault(), robot::slideFault,
                    lease -> {}, true, "slide");
        });

        // TeleOp GP2 X: a new yaw reference also clears the auto-aim trims (MecanumTeleOp: aimAdjustments.reset()).
        command("turretHome", "turretYaw,gate,transfer", "timeoutSeconds", (a,c) -> timed(timeout(a),
                () -> { out.manualYaw(); out.trims(0,0,0); stopFeed(); robot.turret.homeTurretAndZeroEncoder(robot.now()); },
                robot.turret::isHomed, robot.turret::hasHomingFault,
                lease -> { if (out.owns(lease,"turretYaw") && !robot.turret.isHomed()) robot.turret.holdYaw(); },
                true, "turretYaw","gate","transfer"));
        command("turretSetYaw", "turretYaw", "yawDeg", (a,c) -> {
            double yaw = number(a,"yawDeg",null,TurretSubsystem.ROTATION_MIN_ANGLE_DEG,TurretSubsystem.ROTATION_MAX_ANGLE_DEG);
            return instant(() -> yaw(yaw), "turretYaw");
        });
        command("turretAdjustYaw", "turretYaw", "deltaDeg", (a,c) -> {
            double delta = number(a,"deltaDeg",null,
                    -2 * TurretSubsystem.ROTATION_MAX_ANGLE_DEG, 2 * TurretSubsystem.ROTATION_MAX_ANGLE_DEG);
            return instant(() -> yaw(range("adjusted yawDeg",robot.turret.getTargetYawDegrees()+delta,
                    TurretSubsystem.ROTATION_MIN_ANGLE_DEG,TurretSubsystem.ROTATION_MAX_ANGLE_DEG)), "turretYaw");
        });
        command("turretHold", "turretYaw", "", (a,c) -> instant(() -> {
            out.manualYaw(); robot.turret.holdYaw(); }, "turretYaw"));
        command("waitTurretReady", "turretYaw", "timeoutSeconds", (a,c) -> timed(timeout(a), () -> {},
                this::turretReady, robot.turret::hasHomingFault, lease -> {}, true, "turretYaw"));
        command("hoodSet", "hood", "travelDeg", (a,c) -> {
            double hood = number(a,"travelDeg",null,0,30);
            return instant(() -> hood(hood), "hood");
        });
        command("hoodAdjust", "hood", "deltaDeg", (a,c) -> {
            double delta = number(a,"deltaDeg",null,-30,30);
            return instant(() -> hood(range("adjusted hood travelDeg",robot.turret.getTargetPitchDegrees()+delta,0,30)), "hood");
        });
        command("hoodHome", "hood", "", (a,c) -> instant(() -> hood(0), "hood"));
        command("waitHoodReady", "hood", "timeoutSeconds", (a,c) -> timed(timeout(a), () -> {},
                robot.turret::isHoodTracking, null, lease -> {}, true, "hood"));
        command("flywheelSetRpm", "flywheel", "rpm", (a,c) -> {
            double rpm = number(a,"rpm",null,0,TurretSubsystem.SHOOTER_MAX_RPM);
            return instant(() -> { out.rpm(rpm); robot.turret.setShooterRpm(rpm); }, "flywheel");
        });
        command("flywheelSpinUp", "flywheel", "rpm,timeoutSeconds", (a,c) -> {
            double rpm = number(a,"rpm",null,1,TurretSubsystem.SHOOTER_MAX_RPM);
            @SuppressWarnings("unchecked") Map<String,Long>[] owner = new Map[1];
            Command spin = timed(timeout(a), () -> { out.rpm(rpm); robot.turret.setShooterRpm(rpm); },
                    robot.turret::isShooterAtSpeed, null, lease -> owner[0] = lease, true, "flywheel");
            return afterEnd(spin, reason -> {
                if (out.owns(owner[0],"flywheel") && (reason != EndCondition.NATURALLY || !robot.turret.isShooterAtSpeed())) {
                    out.rpm(0); robot.turret.stopShooter();
                }
            });
        });
        command("flywheelStop", "flywheel,gate,transfer", "", (a,c) -> instant(() -> {
            out.rpm(0); stopFeed(); robot.turret.stopShooter(); }, "flywheel","gate","transfer"));
        // TeleOp's idle flywheel speed from START (CompetitionShotPipeline.FLYWHEEL_IDLE_RPM).
        command("flywheelIdle", "flywheel", "", (a,c) -> instant(() -> {
            out.rpm(CompetitionShotPipeline.FLYWHEEL_IDLE_RPM);
            robot.turret.setShooterRpm(CompetitionShotPipeline.FLYWHEEL_IDLE_RPM); }, "flywheel"));
        command("selectTarget", "turretYaw,hood,flywheel,gate,transfer", "side,frame", (a,c) -> {
            TargetSide side = side(a,c);
            return instant(() -> select(side), "turretYaw","hood","flywheel","gate","transfer");
        });
        command("aim", "turretYaw,hood,flywheel,gate,transfer", "side,frame,spin", (a,c) -> {
            TargetSide side = side(a,c);
            boolean spin = bool(a,"spin",true);
            return instant(() -> { select(side); out.aim(spin); }, "turretYaw","hood","flywheel","gate","transfer");
        });
        command("aimOff", "turretYaw,hood,flywheel,gate,transfer", "", (a,c) -> instant(() -> {
            out.aimOff(); robot.turret.holdYaw(); robot.turret.stopShooter(); stopFeed();
        }, "turretYaw","hood","flywheel","gate","transfer"));
        // TeleOp GP2 auto-aim trims (RS-X yaw, D-pad hood, Y/A RPM; D-pad Right = all zero) for aim/shoot/volley.
        command("aimTrim", "turretYaw,hood,flywheel", "yawTrimDeg,hoodTrimDeg,rpmTrim", (a,c) -> {
            double[] trims = trims(a);
            return instant(() -> out.trims(trims[0],trims[1],trims[2]), "turretYaw","hood","flywheel");
        });
        command("shoot", "turretYaw,hood,flywheel,gate,transfer", "seconds", (a,c) -> feed(seconds(a), true, null));
        command("prepareShotPreset", "turretYaw,hood,flywheel,gate,transfer", "preset", (a,c) -> {
            AutonomousShotPresets.Preset preset = preset(a);
            return instant(() -> prepare(preset), "turretYaw","hood","flywheel","gate","transfer");
        });
        command("shootPreset", "turretYaw,hood,flywheel,gate,transfer", "preset,seconds", (a,c) ->
                feed(seconds(a), true, preset(a)));
        command("volley", "turretYaw,hood,flywheel,gate,transfer", "side,frame,seconds,readyTimeoutSeconds,onTimeout,after,yawTrimDeg,hoodTrimDeg,rpmTrim,latestStartS", (a,c) -> {
            TargetSide side = side(a,c);
            double feedSeconds = number(a,"seconds",VOLLEY_FEED_SECONDS,.001,28);
            double readyTimeout = number(a,"readyTimeoutSeconds",VOLLEY_READY_TIMEOUT_SECONDS,0,28);
            PlannerVolley.TimeoutAction onTimeout = NamedCommands.argEnum(a,"volley","onTimeout",
                    PlannerVolley.TimeoutAction.class,PlannerVolley.TimeoutAction.FIRE);
            VolleyAfter after = NamedCommands.argEnum(a,"volley","after",VolleyAfter.class,VolleyAfter.KEEP);
            double[] trims = trims(a);
            // 0 = automatic: the global deadline minus the feed time, so a late volley is skipped, not cut off mid-feed.
            double latestStart = number(a,"latestStartS",0.0,0,PedroConfiguration.MAX_AUTONOMOUS_SECONDS);
            if (latestStart == 0) latestStart = Math.max(0, PedroConfiguration.MAX_AUTONOMOUS_SECONDS - feedSeconds);
            return volley(side,feedSeconds,readyTimeout,onTimeout,after,trims,latestStart);
        });
        command("driveHold", "drive", "xIn,yIn,headingRad,seconds", (a,c) -> {
            Pose pose = pose(a,c);
            return timed(seconds(a), () -> { robot.drive.stop(); robot.follower().hold(pose); },
                    () -> false, null, lease -> { if (out.owns(lease,"drive")) robot.drive.stop(); }, false, "drive");
        });
        command("driveStop", "drive", "", (a,c) -> instant(robot.drive::stop, "drive"));
        command("setFieldPose", "drive,gate,transfer", "xIn,yIn,headingRad", (a,c) -> {
            Pose pose = pose(a,c);
            return instant(() -> {
                stopFeed();
                if (robot.shots != null) robot.shots.invalidateReference(robot.now());
                robot.drive.setFieldPose(pose);
            }, "drive","gate","transfer");
        });
        // TeleOp GP2 D-pad Left's Limelight refinement, mid-route with the robot stopped (as in INIT: 5 consistent
        // hive-tag frames, at most 0.15 m, translation only). Success writes the refined pose into Pinpoint once.
        command("relocalize", "drive,turretYaw,limelight,gate,transfer", "timeoutSeconds", (a,c) -> {
            double timeout = number(a,"timeoutSeconds",RELOCALIZE_TIMEOUT_SECONDS,.001,28);
            if (!BioBuzzRobot.TAG_RELOCALIZATION_ENABLED)
                throw new IllegalArgumentException("relocalize requires BioBuzzRobot.TAG_RELOCALIZATION_ENABLED");
            return relocalize(timeout);
        });
        // Status lights (TeleOp's colors otherwise): one color on all three for `seconds`; a new fault still blinks red.
        command("lightsShow", "lights", "color,seconds", (a,c) -> {
            RobotStatusLights.Color color = NamedCommands.argEnum(a,"lightsShow","color",RobotStatusLights.Color.class,null);
            if (color == null) throw new IllegalArgumentException("lightsShow: color is required");
            double seconds = seconds(a);
            return instant(() -> robot.showLights(color, seconds), "lights");
        });
        command("collectPollen", "drive,intake,transfer,gate,pollenCamera", "seconds", (a,c) -> {
            // Refuse clearly while pollen calibration is ineligible instead of driving stage-1 loading.
            String ineligible = robot.vision == null ? "Pollen camera unavailable" : robot.vision.calibrationIneligibility();
            if (ineligible != null)
                throw new IllegalArgumentException("collectPollen: pollen calibration ineligible: " + ineligible);
            return collect(number(a,"seconds",28.0,.001,28));
        });
        command("pollenVisionEnable", "pollenCamera", "", (a,c) -> instant(() -> {
            robot.vision.setEnabled(true); robot.pollenSnapshot=null;
        }, "pollenCamera"));
        command("pollenVisionDisable", "pollenCamera,drive,intake,transfer,gate", "", (a,c) -> instant(() -> {
            robot.vision.setEnabled(false); robot.pollenSnapshot=null; robot.drive.stop(); out.intake(0); stopFeed();
        }, "pollenCamera","drive","intake","transfer","gate"));
        command("limelightSetPipeline", "limelight,gate,transfer", "pipeline", (a,c) -> {
            // Only pipeline 0 is documented/configured on this robot.
            double pipeline = number(a,"pipeline",0.0,0,0);
            return instant(() -> {
                stopFeed();
                robot.turret.setLimelightPipeline((int)pipeline);
                robot.shots.invalidateReference(robot.now());
            }, "limelight","gate","transfer");
        });
        command("stopAll", "*", "", (a,c) -> instant(robot::stopOutputs, supportedChannels()));
        conditions();
    }
    private void command(String name, String resources, String params, BiFunction<Map<String,Object>,AutoContext,Command> factory) {
        String[] required = resources.equals("*") ? supportedChannels() : split(resources);
        Set<String> allowed = new HashSet<>(Arrays.asList(split(params)));
        NamedCommands.register(name, (args,ctx) -> {
            robot.profile.require(name, required);
            for (String key : args.keySet()) if (!allowed.contains(key))
                throw new IllegalArgumentException(name + ": unknown argument '" + key + "'");
            if (!name.equals("stopAll") && Arrays.asList(required).contains("pollenCamera") && robot.vision == null)
                throw new IllegalArgumentException(name + " requires the C270 pollen camera initialized during INIT");
            if (!name.equals("stopAll") && Arrays.asList(required).contains("limelight") && (robot.turret == null || !robot.turret.hasLimelight()))
                throw new IllegalArgumentException(name + " requires a configured Limelight");
            if (!name.equals("stopAll") && Arrays.asList(required).contains("slide") && robot.slide == null)
                throw new IllegalArgumentException(name + " requires the linear slide (slide_servo + slide_encoder) configured");
            return factory.apply(args,ctx);
        });
    }
    private static String[] split(String value) { return value.isEmpty() ? new String[0] : value.split(","); }
    private String[] supportedChannels() {
        return robot.profile == AutonomousProfile.FULL_ROBOT
                ? split("drive,intake,transfer,gate,depollinator,turretYaw,hood,flywheel,pollenCamera,limelight,slide,lights")
                : split("drive,intake,transfer,gate,pollenCamera");
    }
    private Object[] requirements(String... resources) {
        Object[] result = new Object[resources.length];
        for (int i=0;i<resources.length;i++) result[i] = resources[i].equals("drive") ? robot.drive : resources[i];
        return result;
    }
    private Command instant(Runnable action, String... resources) {
        return new CommandBuilder().requiring(requirements(resources))
                .setStart(() -> { out.claim(resources); action.run(); }).setDone(() -> true);
    }
    private Command timed(double seconds, Runnable start, BooleanSupplier success, BooleanSupplier fault,
                          Consumer<Map<String,Long>> cleanup, boolean waitForSuccess, String... resources) {
        long[] since = {0}; boolean[] ended = {false};
        @SuppressWarnings("unchecked") Map<String,Long>[] lease = new Map[1];
        return new CommandBuilder().requiring(requirements(resources))
                .setStart(() -> { since[0]=robot.nanoTime(); ended[0]=false; lease[0]=out.claim(resources); start.run(); })
                .setDone(() -> success.getAsBoolean() || (fault != null && fault.getAsBoolean())
                        || (robot.nanoTime()-since[0])*1e-9 >= seconds)
                .setEnd(reason -> {
                    if (ended[0]) return;
                    ended[0]=true;
                    boolean failed = fault != null && fault.getAsBoolean();
                    boolean succeeded = success.getAsBoolean();
                    try { cleanup.accept(lease[0]); }
                    catch (RuntimeException failure) {
                        robot.outcome("FAULT", "Cleanup failed: " + failure.getMessage()); throw failure;
                    }
                    if (reason != EndCondition.NATURALLY) robot.outcome("CANCELLED", "Interrupted bounded action");
                    else if (failed) robot.outcome("FAULT", "Mechanism fault");
                    else if (waitForSuccess && !succeeded) robot.outcome("TIMEOUT", "Readiness/full timeout");
                    else robot.outcome("SUCCESS", waitForSuccess ? "Predicate satisfied" : "Duration elapsed");
                });
    }
    private void stopFeed() {
        out.clearFeed(); out.loading(false);
        RobotShutdown.stopAll(() -> robot.firing.stop(robot.now()), robot.gate::close, robot.transfer::pause);
    }
    private void cleanupFeed(Map<String,Long> lease) {
        RobotShutdown.stopAll(
                out.owns(lease,"gate") ? () -> { out.clearFeed(); robot.firing.stop(robot.now()); robot.gate.close(); } : null,
                out.owns(lease,"transfer") ? () -> { out.loading(false); robot.transfer.pause(); } : null);
    }
    private static Command afterEnd(Command command, Consumer<EndCondition> after) {
        boolean[] ended = {false};
        return new CommandBuilder().requiring(command.requirements())
                .setStart(() -> { ended[0]=false; command.start(); }).setExecute(command::execute).setDone(command::done)
                .setEnd(reason -> {
                    if (ended[0]) return;
                    ended[0]=true;
                    command.end(reason); after.accept(reason);
                });
    }
    private void yaw(double value) { out.manualYaw(); robot.turret.setTargetYawDegrees(value); }
    private void hood(double value) { out.manualHood(); robot.turret.setPitchAngleDegrees(value); }
    private void select(TargetSide side) {
        stopFeed();
        boolean nearest = side == TargetSide.NEAREST;
        TurretSubsystem.HiveSide cell = nearest ? nearestSide() : TurretSubsystem.HiveSide.valueOf(side.name());
        // NEAREST: ShotCoordinator re-selects the own cell on the robot's half every update, exactly like TeleOp RT.
        robot.shots.setFollowNearestCell(nearest);
        robot.shots.select(TeleOpFieldReference.target(robot.alliance,cell));
        robot.shots.invalidateReference(robot.now());
        selectedSide = side;
    }
    /** TeleOp's cell rule now: own cell on the robot's half of the field; AUDIENCE until the pose is known. */
    private TurretSubsystem.HiveSide nearestSide() {
        MotionSample pose = robot.drive != null && robot.drive.ready(robot.now()) ? robot.drive.sample() : null;
        TurretSubsystem.HiveSide side = pose == null ? null : TeleOpFieldReference.nearestSide(pose.y, null);
        return side == null ? TurretSubsystem.HiveSide.AUDIENCE : side;
    }
    /**
     * TeleOp's full auto-shoot (GP1 RT + LT), the same sequence as the path planner's volley: aim at the hive cell
     * with automatic yaw/hood/RPM, wait up to {@code readyTimeout} for the shared firing coordinator's readiness,
     * feed for {@code feedSeconds}, then apply {@code after}. Not ready in time: FIRE feeds anyway with readiness
     * bypassed (TeleOp GP1 A) but only with a homed turret; SKIP feeds nothing. Feed inhibit always wins. Counts
     * time, never balls. Past {@code latestStart} on the match clock (default: the global deadline minus the feed time) it
     * is skipped before the gate opens. A side already latched by {@code aim}/{@code selectTarget} is kept, so a pre-aim during
     * a path is not discarded and readiness is not requalified. The yaw/hood/RPM trims are TeleOp's GP2 auto-aim
     * trims; they apply from this volley until the next volley or {@code aimOff}.
     */
    private Command volley(TargetSide side, double feedSeconds, double readyTimeout,
                           PlannerVolley.TimeoutAction onTimeout, VolleyAfter after, double[] trims, double latestStart) {
        String[] resources = split("turretYaw,hood,flywheel,gate,transfer");
        PlannerVolley sequence = new PlannerVolley();
        boolean[] ended = {false}, manualRequested = {false}, tooLate = {false};
        @SuppressWarnings("unchecked") Map<String,Long>[] lease = new Map[1];
        return new CommandBuilder().requiring(requirements(resources))
                .setStart(() -> {
                    ended[0] = false; manualRequested[0] = false; tooLate[0] = false;
                    lease[0] = out.claim(resources);
                    if (selectedSide != side) select(side); else stopFeed();
                    out.aim(true); out.trims(trims[0],trims[1],trims[2]); out.requestAutomaticFeed();
                    sequence.start(robot.now(), feedSeconds, readyTimeout, onTimeout, true);
                })
                .setExecute(() -> {
                    // Time guard: the gate may not open once the feed could not finish before the global deadline.
                    // Only while still aiming; a feed already under way runs on and the deadline stops it.
                    if (sequence.phase() == PlannerVolley.Phase.AIMING && robot.elapsedSeconds() > latestStart) {
                        tooLate[0] = true; sequence.cancel("too late");
                    }
                    // Reads the firing state from the previous loop, before this loop's output coordinator apply().
                    sequence.update(robot.now(), robot.firing.feeding(), robot.turret.isHomed());
                    if (sequence.manualFeed() && !manualRequested[0]) { manualRequested[0] = true; out.requestManualFeed(); }
                })
                .setDone(sequence::finished)
                .setEnd(reason -> {
                    if (ended[0]) return;
                    ended[0] = true;
                    boolean natural = reason == EndCondition.NATURALLY;
                    boolean inhibited = out.inhibited();
                    PlannerVolley.Phase phase = sequence.phase();
                    String note = sequence.note();
                    boolean forced = manualRequested[0];
                    if (!natural) sequence.cancel("interrupted");
                    try {
                        cleanupFeed(lease[0]);
                        if (natural && out.owns(lease[0],"flywheel")) applyVolleyAfter(after);
                    } catch (RuntimeException failure) {
                        robot.outcome("FAULT", "Cleanup failed: " + failure.getMessage()); throw failure;
                    }
                    if (!natural) robot.outcome("CANCELLED", "Interrupted volley");
                    else if (inhibited) robot.outcome("INHIBITED", "Feed inhibit");
                    else if (tooLate[0]) robot.outcome("TIMEOUT", String.format(java.util.Locale.US,
                            "SKIPPED: too late, past %.1f s on the match clock (the feed needs %.1f s before the %.0f s deadline)",
                            latestStart, feedSeconds, PedroConfiguration.MAX_AUTONOMOUS_SECONDS));
                    else if (phase == PlannerVolley.Phase.SKIPPED) robot.outcome("TIMEOUT", note);
                    else if (forced) robot.outcome("TIMEOUT", "Fed before READY (ready timeout); readiness bypassed");
                    else robot.outcome("SUCCESS", "Volley fed " + feedSeconds + " s");
                });
    }
    /**
     * Mid-route tag relocalization (TeleOp GP2 D-pad Left's refinement; the same state machine as the INIT start-pose
     * refinement). The drive stops and feeding is cleared; the turret looks at the raised hive cell on the robot's half
     * while {@link ShotCoordinator} collects frames. SUCCESS writes the refined pose into Pinpoint once; TIMEOUT keeps the
     * current pose. Automatic aiming is released (yaw MANUAL) so the refinement owns the turret; the next aim/volley
     * re-latches it.
     */
    private Command relocalize(double timeout) {
        String[] resources = split("drive,turretYaw,limelight,gate,transfer");
        AutoStartRelocalization[] state = new AutoStartRelocalization[1];
        MotionSample[] seed = new MotionSample[1];
        boolean[] applied = {false}, ended = {false};
        long[] since = {0};
        return new CommandBuilder().requiring(requirements(resources))
                .setStart(() -> {
                    ended[0] = false; applied[0] = false; seed[0] = null; since[0] = robot.nanoTime();
                    out.claim(resources); stopFeed(); out.manualYaw(); robot.drive.stop();
                    state[0] = new AutoStartRelocalization();
                })
                .setExecute(() -> {
                    if (applied[0]) return;
                    double t = robot.now();
                    // Reads the refinement status from the previous loop's shot update (outputs.apply), like INIT.
                    switch (state[0].update(robot.turret.isHomed(), robot.drive.ready(t),
                            robot.shots.fieldRehomePending(), robot.shots.fieldRehomeStatus())) {
                        case REQUEST_REFINEMENT:
                            seed[0] = robot.drive.sample();
                            robot.shots.requestFieldRehomeRefinement(t, AutoStartRelocalization.landmarkFor(seed[0].y));
                            break;
                        case APPLY_REFINED_POSE:
                            MotionSample refined = robot.shots.pose();
                            robot.drive.setFieldPose(BioBuzzRobot.pedroPose(refined));
                            state[0].applied(Math.hypot(refined.x - seed[0].x, refined.y - seed[0].y)
                                    * PedroConfiguration.INCHES_PER_METER);
                            applied[0] = true; robot.routeRelocalized = true;
                            break;
                        default:
                            break;
                    }
                })
                .setDone(() -> applied[0] || (robot.nanoTime() - since[0]) * 1e-9 >= timeout)
                .setEnd(reason -> {
                    if (ended[0]) return;
                    ended[0] = true;
                    if (!applied[0]) robot.shots.cancelFieldRehomeRefinement(
                            reason == EndCondition.NATURALLY ? "relocalize timed out" : "relocalize interrupted");
                    if (reason != EndCondition.NATURALLY) robot.outcome("CANCELLED", "Interrupted relocalize");
                    else if (applied[0]) robot.outcome("SUCCESS", "Relocalized: " + state[0].status());
                    else robot.outcome("TIMEOUT", "Relocalize timed out, pose kept: " + state[0].status());
                });
    }
    private static double[] trims(Map<String,Object> a) {
        return new double[]{number(a,"yawTrimDeg",0.0,-AutoAimAdjustments.MAX_YAW_DEG,AutoAimAdjustments.MAX_YAW_DEG),
                number(a,"hoodTrimDeg",0.0,-AutoAimAdjustments.MAX_HOOD_DEG,AutoAimAdjustments.MAX_HOOD_DEG),
                number(a,"rpmTrim",0.0,-AutoAimAdjustments.MAX_RPM,AutoAimAdjustments.MAX_RPM)};
    }
    private void applyVolleyAfter(VolleyAfter after) {
        if (after == VolleyAfter.KEEP) return;
        out.aimOff(); robot.turret.holdYaw();
        if (after == VolleyAfter.IDLE) out.rpm(CompetitionShotPipeline.FLYWHEEL_IDLE_RPM);
        else robot.turret.stopShooter();
    }
    private void prepare(AutonomousShotPresets.Preset preset) {
        stopFeed(); out.prepare(preset);
        robot.turret.setTargetYawDegrees(preset.yawDeg); robot.turret.setPitchAngleDegrees(preset.hoodTravelDeg);
        robot.turret.setShooterRpm(preset.outputRpm);
    }
    private Command feed(double seconds, boolean automatic, AutonomousShotPresets.Preset preset) {
        String[] resources = automatic ? split("turretYaw,hood,flywheel,gate,transfer") : split("gate,transfer");
        int[] attempts = {0};
        Command result = timed(seconds, () -> {
            stopFeed(); attempts[0] = robot.firing.feedAttempts();
            if (automatic) {
                if (preset != null) prepare(preset); else out.aim(true);
                out.requestAutomaticFeed();
            } else out.requestManualFeed();
        }, () -> false, null, lease -> {
            cleanupFeed(lease);
        }, false, resources);
        // Preserve an inhibited outcome after timed()'s normal completion bookkeeping.
        return afterEnd(result, reason -> {
                    boolean blocked = out.inhibited() || (automatic && robot.firing.feedAttempts() == attempts[0]);
                    if (reason == EndCondition.NATURALLY && blocked)
                        robot.outcome("INHIBITED", automatic && robot.shots != null ? robot.shots.solution().reason : "Feed inhibit");
                });
    }
    private Command collect(double seconds) {
        PollenNavigator navigator = new PollenNavigator(PollenVision.CONFIG);
        PollenPathFollower navigation = new PollenPathFollower(robot.drive);
        Command duration = timed(seconds, () -> {
            stopFeed(); navigation.stop();
            MotionSample p=robot.drive.sample(); navigator.start(robot.nanoTime(),p.x*1000,p.y*1000);
            out.loading(false); // Stage-1 loading starts only after hardware/calibration are ready.
        }, navigator::isFinished, null, lease -> {
            navigator.stop(robot.nanoTime());
            RobotShutdown.stopAll(
                    out.owns(lease,"drive") ? navigation::stop : null,
                    out.owns(lease,"intake") ? () -> { out.intake(0); robot.intake.stop(); } : null,
                    out.owns(lease,"transfer") && out.owns(lease,"gate") ? this::stopFeed : null);
        }, false, "drive","intake","transfer","gate","pollenCamera");
        Command collection = new CommandBuilder().requiring(duration.requirements()).setStart(duration::start)
                .setExecute(() -> {
                    long now=robot.nanoTime(); MotionSample p=robot.drive.sample();
                    PollenVision.Snapshot snapshot = robot.pollenSnapshot;
                    boolean hardwareReady = robot.drive.ready(now*1e-9) && snapshot != null && snapshot.cameraReady;
                    boolean calibrationReady = snapshot != null && snapshot.calibrationEligible;
                    navigator.update(now, snapshot == null ? null : snapshot.target,
                            p.x*1000,p.y*1000,Math.toDegrees(p.heading), hardwareReady, calibrationReady,
                            snapshot == null ? "Pollen snapshot unavailable" : snapshot.calibrationStatus,
                            robot.transfer.isFull());
                    out.loading(navigator.isActive());
                    out.intake(navigator.getIntakePower()); robot.collectionStatus=navigator.getState()+": "+navigator.getStatus();
                    navigation.update(navigator,now);
                }).setDone(duration::done).setEnd(reason -> {
                    PollenNavigator.State state = navigator.getState();
                    String status = navigator.getStatus();
                    duration.end(reason);
                    if (reason == EndCondition.NATURALLY) robot.outcome(
                            state == PollenNavigator.State.FAULT ? "FAULT" :
                            state == PollenNavigator.State.COMPLETE ? "SUCCESS" : "TIMEOUT", status);
                });
        return afterEnd(collection, reason -> {});
    }
    private boolean turretReady() {
        return robot.turret != null && robot.turret.isHomed()
                && ShotReadiness.pointingReady(robot.turret.getTargetYawDegrees(), robot.turret.getEncoderAngleDegrees());
    }
    private void condition(String name, BooleanSupplier predicate) { NamedCommands.registerCondition(name,predicate); }
    private void conditions() {
        condition("queueFull", robot.transfer::isFull);
        condition("queueSensorHigh", robot.transfer::isSensorHigh);
        condition("loadingActive", robot.transfer::isLoading);
        condition("feedingActive", robot.transfer::isFeeding);
        condition("gateFeedDelayElapsed", robot.gate::isOpenForFeeding);
        condition("feedInhibited", out::inhibited);
        condition("localizationReady", () -> robot.drive.ready(robot.now()));
        condition("driveIdle", () -> robot.drive.idle());
        condition("turretHomed", () -> robot.turret != null && robot.turret.isHomed());
        condition("turretAtTarget", this::turretReady);
        condition("hoodTrackingEstimated", () -> robot.turret != null && robot.turret.isHoodTracking());
        condition("flywheelAtSpeed", () -> robot.turret != null && robot.turret.isShooterAtSpeed());
        condition("aimReady", () -> robot.shots != null && robot.shots.solution().aimable);
        condition("shotReady", () -> robot.shots != null && robot.shots.validForFeeding() && turretReady()
                && robot.turret.isHoodTracking() && robot.turret.isShooterAtSpeed());
        condition("pollenVisible", () -> robot.pollenSnapshot != null && robot.pollenSnapshot.autonomousReady && robot.pollenSnapshot.target != null);
        condition("pollenCameraReady", () -> robot.pollenSnapshot != null && robot.pollenSnapshot.cameraReady);
        condition("limelightFresh", () -> robot.turret != null && robot.turret.getVisionResult() != null
                && robot.turret.getVisionResult().isValid() && robot.turret.getVisionResult().getStaleness() >= 0
                && robot.turret.getVisionResult().getStaleness() <= TurretSubsystem.LIMELIGHT_MAX_STALENESS_MS);
        condition("selectedGoalTagVisible", () -> robot.turret != null && robot.turret.getVisionTag() != null);
        condition("depollinatorDeployedCommanded", () -> robot.depollinator != null && robot.depollinator.isDeployedCommanded());
        condition("depollinatorHomeCommanded", () -> robot.depollinator != null && !robot.depollinator.isDeployedCommanded());
        condition("depollinatorSettledEstimated", () -> robot.depollinator != null && robot.depollinator.isSettledEstimated());
        condition("slideUp", () -> robot.slide != null && robot.slide.getState() == LinearSlideController.State.UP);
        condition("slideDown", () -> robot.slide != null && robot.slide.getState() == LinearSlideController.State.DOWN);
        condition("slideFault", robot::slideFault);
        condition("relocalized", () -> robot.routeRelocalized
                || robot.relocalization.state() == AutoStartRelocalization.State.REFINED);
        condition("commandFailed", robot::commandFailed);
        // The success side of commandFailed (false before any bounded result): lets a branch put the expected path on
        // its then side, which is the side the Zenith preview takes for a condition it cannot read.
        condition("commandSucceeded", () -> robot.lastOutcome().equals("SUCCESS"));
        condition("matchTimeLow", () -> robot.running && robot.remainingSeconds() <= BioBuzzRobot.MATCH_TIME_LOW_SECONDS);
    }
    public static double range(String label, double value, double min, double max) {
        if (!Double.isFinite(value) || value < min || value > max)
            throw new IllegalArgumentException(label + " must be finite in [" + min + ", " + max + "]");
        return value;
    }
    static double number(Map<String,Object> args, String key, Double fallback, double min, double max) {
        Object value=args.get(key);
        if (value == null && !args.containsKey(key) && fallback != null) return range(key,fallback,min,max);
        if (!(value instanceof Number)) throw new IllegalArgumentException(key + " must be a number");
        return range(key,((Number)value).doubleValue(),min,max);
    }
    private static boolean bool(Map<String,Object> args, String key, boolean fallback) {
        if (!args.containsKey(key)) return fallback;
        if (!(args.get(key) instanceof Boolean)) throw new IllegalArgumentException(key + " must be boolean");
        return (Boolean)args.get(key);
    }
    private static double seconds(Map<String,Object> args) { return number(args,"seconds",null,.001,28); }
    private static double timeout(Map<String,Object> args) { return number(args,"timeoutSeconds",5.0,.001,28); }
    private static AutonomousShotPresets.Preset preset(Map<String,Object> args) {
        return AutonomousShotPresets.require(NamedCommands.argString(args,"preset","preset"));
    }
    private static Pose pose(Map<String,Object> args, AutoContext context) {
        return context.alliance(new Pose(number(args,"xIn",null,-72,72),number(args,"yIn",null,-72,72),
                number(args,"headingRad",0.0,-2*Math.PI,2*Math.PI)));
    }
    private static TargetSide side(Map<String,Object> args, AutoContext context) {
        TargetSide side=NamedCommands.argEnum(args,"target","side",TargetSide.class,TargetSide.AUDIENCE);
        TargetFrame frame=NamedCommands.argEnum(args,"target","frame",TargetFrame.class,TargetFrame.FIELD);
        if (side == TargetSide.NEAREST) return side; // Follows the robot's half at run time; no frame transform.
        return TargetSide.valueOf(transformSide(TurretSubsystem.HiveSide.valueOf(side.name()),frame,
                context.alliance(Pose.zero()).heading()).name());
    }
    static TurretSubsystem.HiveSide transformSide(TurretSubsystem.HiveSide side, TargetFrame frame, double transformedZeroHeading) {
        return frame == TargetFrame.AUTHORED && Math.abs(RobotMath.wrap(transformedZeroHeading)) > Math.PI/2
                ? (side == TurretSubsystem.HiveSide.AUDIENCE ? TurretSubsystem.HiveSide.FAR : TurretSubsystem.HiveSide.AUDIENCE) : side;
    }
}
