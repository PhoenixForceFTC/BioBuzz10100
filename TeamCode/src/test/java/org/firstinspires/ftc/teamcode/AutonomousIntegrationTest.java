package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.pedropathing.math.Pose;
import org.horizon36596.zenith.AutoFile;
import org.horizon36596.zenith.AutoSource;
import org.horizon36596.zenith.Json;
import org.horizon36596.zenith.ivy.NamedCommands;
import org.horizon36596.zenith.ivy.AutoContext;
import org.horizon36596.zenith.ivy.AutoBuilder;
import org.horizon36596.zenith.ivy.ZenithRobot;
import org.horizon36596.simloop.fakehardware.*;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.json.*;
import org.junit.*;
import java.io.File;
import java.nio.file.Files;
import java.lang.reflect.Proxy;
import java.util.*;
import static org.junit.Assert.*;

/** Real factories/controllers with independent fake motor dynamics; no physical motion/calibration claim. */
public class AutonomousIntegrationTest {
    private long now = System.nanoTime();
    private final FakeHardwareMap map = new FakeHardwareMap();
    private final FakeDigitalChannel full = new FakeDigitalChannel();
    private final FakeExternalEncoder yawEncoder = new FakeExternalEncoder(6000, TurretSubsystem.TURRET_TICKS_PER_REV);
    private final FakeCRServo slideServo = new FakeCRServo();
    private final FakeAnalogInput slideEncoder = new FakeAnalogInput();
    /** Independent slide model: upward shaft travel from fully down (deg); the analog angle falls going up. */
    private double slideShaftDeg;
    private static final double SLIDE_DOWN_RAW_DEG = 45.6;
    private BioBuzzRobot robot;
    private CompetitionAutonomousTest.World context;
    private FakeMotor motor(String name) {
        FakeMotor motor = new FakeMotor(2800, 8, 28);
        map.register(name,motor); return motor;
    }
    private void materialHardware() {
        motor("intake_motor"); motor("transfer_motor_1"); motor("transfer_motor_2");
        map.register("distance_sensor",full); map.register("gate_servo",new FakeServo());
    }
    @Before public void setup() {
        Scheduler.reset(); NamedCommands.reset();
        materialHardware();
        for (String name : new String[]{"leftfront","rightfront","leftback","rightback"}) motor(name);
        map.register("pinpoint",new FakeGoBildaPinpoint());
        for (String name : new String[]{"turret_servo_1","turret_servo_2","turret_pitch","depollinator"})
            map.register(name,new FakeServo());
        motor("turret_motor"); map.register("turret_encoder",yawEncoder);
        map.register(LinearSlideSubsystem.HW_SLIDE_SERVO,slideServo); map.register(LinearSlideSubsystem.HW_SLIDE_ENCODER,slideEncoder);
        for (String name : new String[]{RobotStatusLights.HW_INTAKE,RobotStatusLights.HW_SHOOTER,RobotStatusLights.HW_STATUS})
            map.register(name,new FakeServo());
        slideTick(0);
        robot = new BioBuzzRobot(TurretSubsystem.Alliance.RED,AutonomousProfile.FULL_ROBOT,()->now);
        robot.alliance=TurretSubsystem.Alliance.RED;
        robot.drive=new PedroDrive(map);
        robot.intake=new IntakeSubsystem(map); robot.transfer=new TransferSubsystem(map);
        robot.gate=new GateSubsystem(map,()->now*1e-9);
        robot.depollinator=new DepollinatorSubsystem(map,()->now*1e-9);
        robot.turret=new TurretSubsystem(map,false,()->now*1e-9);
        CompetitionShotPipeline.configureTurret(robot.turret); // Production wiring (BioBuzzRobot.init).
        robot.slide=new LinearSlideSubsystem(map,()->now*1e-9); robot.slide.trackWithoutDriving(); // INIT = fully down.
        robot.lights=new RobotStatusLights(map);
        // Production feed policy (BioBuzzRobot.createShotCoordinator): the final TeleOp's continuous feed. Aim mode stays
        // odometry-only here so the fixtures need no Limelight.
        robot.shots=new ShotCoordinator(robot.turret,TeleOpFieldReference.target(robot.alliance,TurretSubsystem.HiveSide.AUDIENCE),
                ShootingConfiguration.MOUNT,ShootingConfiguration.PROFILE,CompetitionFeedController.firing(),
                ShotCoordinator.AimMode.AUTONOMOUS_ODOMETRY);
        robot.firing=robot.shots.firing();
        context=new CompetitionAutonomousTest.World();
        new AutonomousCommands(robot).register();
    }
    @After public void reset() { Scheduler.reset(); NamedCommands.reset(); }
    private Map<String,Object> args(Object... pairs) {
        Map<String,Object> result=new HashMap<>();
        for (int i=0;i<pairs.length;i+=2) result.put((String)pairs[i],pairs[i+1]);
        return result;
    }
    private Command command(String name,Object... args) { return NamedCommands.build(name,args(args),context); }
    private void set(String name,Object... args) {
        Command c=command(name,args); c.start(); assertTrue(c.done()); c.end(EndCondition.NATURALLY);
    }
    private void tick(double seconds) {
        now+=Math.round(seconds*1e9); map.updateAll(seconds); robot.turret.update(now*1e-9);
        robot.transfer.readSensors(now*1e-9);
        MotionSample pose=ControllerFixtures.pose(now*1e-9,1,-1,0,0,0,0).withReference(1);
        robot.outputs.apply(now*1e-9,pose,robot.turret,robot.shots,robot.firing,robot.gate,robot.transfer,robot.intake);
    }
    /** Moves the slide model by the servo's physical power at the rated Axon MAX+ 6 V injector speed, then writes the analog angle. */
    private void slideTick(double seconds) {
        slideShaftDeg += slideServo.getPhysicalPower() * AxonMaxPlus.DEGREES_PER_SECOND_AT_6V * seconds;
        double raw = ((SLIDE_DOWN_RAW_DEG - slideShaftDeg) % 360 + 360) % 360;
        slideEncoder.setVoltage(raw / 360 * slideEncoder.getMaxVoltage());
    }
    /** One loop of BioBuzzRobot.afterLoop's slide control after START, with the model advancing. */
    private void slideLoop(double seconds) {
        now+=Math.round(seconds*1e9); robot.slide.update(); slideTick(seconds);
    }
    private void home() {
        robot.turret.homeTurretAndZeroEncoder(now*1e-9);
        for (int i=0;i<110;i++) tick(.02);
        assertTrue(robot.turret.getHomingStatus(),robot.turret.isHomed());
    }
    private double power(String name) { return map.get(com.qualcomm.robotcore.hardware.DcMotorEx.class,name).getPower(); }
    // Stage 1 always runs open-loop full power, including loading and the fourth-ball run-on.
    private com.qualcomm.robotcore.hardware.DcMotor.RunMode stage1Mode() {
        return map.get(com.qualcomm.robotcore.hardware.DcMotorEx.class,"transfer_motor_1").getMode();
    }
    private void assertStage1Loading() {
        assertEquals(com.qualcomm.robotcore.hardware.DcMotor.RunMode.RUN_WITHOUT_ENCODER,stage1Mode());
        assertEquals(TransferSubsystem.FULL_POWER,power("transfer_motor_1"),0);
    }
    @Test public void actualRegistryMatchesCatalogAndResourceKeys() throws Exception {
        JSONObject catalog=new JSONObject(new String(Files.readAllBytes(new File("../autos/robot.json").toPath()),"UTF-8"));
        JSONArray commands=catalog.getJSONArray("commands"), conditions=catalog.getJSONArray("conditions");
        Set<String> names=new HashSet<>(), predicates=new HashSet<>();
        for (int i=0;i<commands.length();i++) {
            JSONObject spec=commands.getJSONObject(i); String name=spec.getString("name"); names.add(name);
            Map<String,Object> a=validArgs(spec);
            if (name.startsWith("pollenVision") || name.equals("collectPollen") || name.equals("limelightSetPipeline")
                    || name.equals("relocalize")) { // No pollen camera / Limelight in this fixture: rejected at INIT.
                assertThrows(name,IllegalArgumentException.class,()->NamedCommands.build(name,a,context));
                continue;
            }
            Command built=NamedCommands.build(name,a,context);
            Set<Object> expected=new HashSet<>();
            JSONArray required=spec.getJSONArray("requires");
            for (int j=0;j<required.length();j++) expected.add(required.getString(j).equals("drive") ? robot.drive : required.getString(j));
            assertEquals(name,expected,built.requirements());
        }
        for (int i=0;i<conditions.length();i++) predicates.add(conditions.getJSONObject(i).getString("name"));
        assertEquals(names,new HashSet<>(NamedCommands.commandNames()));
        assertEquals(predicates,new HashSet<>(NamedCommands.conditionNames()));
    }
    private static Set<String> keys(JSONObject object) {
        Set<String> keys=new HashSet<>();
        Iterator<String> iterator=object.keys(); while (iterator.hasNext()) keys.add(iterator.next());
        return keys;
    }
    private Map<String,Object> validArgs(JSONObject spec) throws JSONException {
        Map<String,Object> a=new HashMap<>();
        JSONObject params=spec.optJSONObject("params");
        if (params == null) return a;
        for (String key:keys(params)) {
            JSONObject p=params.getJSONObject(key);
            Object value=p.opt("default");
            if (value == null) {
                String type=p.getString("type");
                if (key.equals("preset")) value="diagnostic-example";
                else if (type.equals("number") || type.equals("integer")) value=p.optDouble("min",0);
                else if (type.equals("boolean")) value=false;
                else value=p.getJSONArray("values").getString(0);
            }
            a.put(key,value);
        }
        return a;
    }
    @Test public void numericArgumentsRejectNonFiniteWrongTypesAndBoundsDuringInit() throws Exception {
        JSONObject catalog=new JSONObject(new String(Files.readAllBytes(new File("../autos/robot.json").toPath()),"UTF-8"));
        JSONArray commands=catalog.getJSONArray("commands");
        for (int i=0;i<commands.length();i++) {
            JSONObject spec=commands.getJSONObject(i); String name=spec.getString("name");
            if (name.equals("collectPollen") || name.equals("limelightSetPipeline") || name.equals("relocalize"))
                continue; // missing hardware separately checked
            JSONObject params=spec.optJSONObject("params");
            if (params == null) continue;
            for (String key:keys(params)) {
                JSONObject p=params.getJSONObject(key);
                if (!p.getString("type").matches("number|integer")) continue;
                for (Object invalid:new Object[]{Double.NaN,Double.POSITIVE_INFINITY,Double.NEGATIVE_INFINITY,
                        p.getDouble("min")-1,p.getDouble("max")+1,"1",null}) {
                    Map<String,Object> a=validArgs(spec); a.put(key,invalid);
                    assertThrows(name+"."+key+"="+invalid,IllegalArgumentException.class,()->NamedCommands.build(name,a,context));
                }
            }
        }
        assertThrows(IllegalArgumentException.class,()->command("intakeOn","unexpected",1));
        assertThrows(IllegalArgumentException.class,()->command("aim","spin","true"));
        assertThrows(IllegalArgumentException.class,()->command("aim","side","UNKNOWN"));
        assertThrows(IllegalArgumentException.class,()->command("shootPreset","preset","missing","seconds",1));
    }
    @Test public void poseReseedCannotRunInParallelWithFeeding() {
        assertThrows(IllegalArgumentException.class, () -> org.horizon36596.zenith.ivy.Parallel.all(
                command("setFieldPose", "xIn",0,"yIn",0,"headingRad",0),
                command("feedManual", "seconds",1)));
    }
    @Test public void conditionWaitTimeoutAndSuccessSurviveFollowingInstantActions() {
        boolean[] predicate = {false};
        NamedCommands.registerCondition("auditReady", () -> predicate[0]);
        for (boolean ready : new boolean[]{false,true}) {
            predicate[0] = ready;
            AutoFile file = AutoFile.parse(Json.parse("{\"formatVersion\":4,\"start\":{\"pose\":{\"xIn\":0,\"yIn\":0}},\"steps\":["
                    + "{\"id\":\"nativeWait\",\"kind\":\"wait\",\"until\":\"auditReady\",\"timeoutS\":0.06},"
                    + "{\"id\":\"followup\",\"kind\":\"command\",\"name\":\"intakeOn\"}]}", "wait"),
                    "wait", Collections.emptyMap());
            robot.observeSteps(file.steps);
            AutoContext runtime = new AutoContext() {
                @Override public com.pedropathing.follower.Follower follower() { return context.follower; }
                @Override public Object drive() { return robot.drive; }
                @Override public Pose alliance(Pose p) { return p; }
                @Override public long nanoTime() { return now; }
                @Override public Command step(String id, Command body) { return robot.step(id,body); }
            };
            Command routine = AutoBuilder.build(file,runtime); Scheduler.schedule(routine);
            for (int i=0;i<20 && Scheduler.isScheduled(routine);i++) { now+=20_000_000; Scheduler.execute(); }
            assertFalse(Scheduler.isScheduled(routine));
            assertEquals(ready ? "SUCCESS" : "TIMEOUT", robot.lastOutcome());
            assertEquals(!ready, NamedCommands.condition("commandFailed").getAsBoolean());
            assertEquals(ready, NamedCommands.condition("commandSucceeded").getAsBoolean());
        }
    }
    @Test public void terminalFailureSurvivesInterruptedCommandCleanup() {
        Command loading = command("loadUntilFull","seconds",1); loading.start();
        robot.terminalOutcome("TIMEOUT","Global autonomous deadline");
        loading.end(com.pedropathing.ivy.behaviors.EndCondition.INTERRUPTED);
        assertEquals("TIMEOUT",robot.lastOutcome());
        assertFalse(robot.outputs.loading()); assertEquals(0,power("intake_motor"),0);
    }
    @Test public void pollenProfileInitializesWithoutTurretLimelightOrDepollinator() {
        FakeHardwareMap pollenMap=new FakeHardwareMap();
        for (String name:new String[]{"leftfront","rightfront","leftback","rightback","intake_motor","transfer_motor_1","transfer_motor_2"})
            pollenMap.register(name,new FakeMotor(2800,8,28));
        pollenMap.register("pinpoint",new FakeGoBildaPinpoint()); pollenMap.register("distance_sensor",new FakeDigitalChannel());
        pollenMap.register("gate_servo",new FakeServo());
        Harness op=new Harness(); op.hardwareMap=pollenMap;
        BioBuzzRobot pollen=BioBuzzRobot.pollenTest(); pollen.init(op); NamedCommands.reset(); pollen.registerCommands(op);
        assertNull(pollen.turret); assertNull(pollen.depollinator);
        pollenMap.get(FakeGoBildaPinpoint.class,"pinpoint").update(1);
        pollen.setStartPose(Pose.zero()); confirmStartPose(pollen.drive);
        assertFalse("Local pollen seed must not grant an absolute field reference",pollen.drive.sample().fieldReferenced);
        assertTrue(pollen.drive.ready(System.nanoTime()*1e-9));
        assertThrows(IllegalArgumentException.class,()->command("turretSetYaw","yawDeg",0));
        assertThrows(IllegalArgumentException.class,()->command("depollinatorDeploy"));
        assertThrows(IllegalArgumentException.class,()->command("collectPollen"));
        command("stopAll"); command("feedManual","seconds",1);
        pollen.onStop(op);
    }
    @Test public void explicitTargetsSurviveBackgroundAimAndStopRetainsYawTracking() {
        home(); set("aim"); tick(.02);
        set("turretSetYaw","yawDeg",25); tick(.02);
        assertEquals(25,robot.turret.getTargetYawDegrees(),0);
        assertEquals(AutonomousOutputCoordinator.Mode.AUTO,robot.outputs.hoodMode());
        set("hoodSet","travelDeg",12); set("flywheelSetRpm","rpm",2500);
        for (int i=0;i<50;i++) tick(.02);
        assertEquals(25,robot.turret.getTargetYawDegrees(),0);
        assertEquals(12,robot.turret.getTargetPitchDegrees(),0);
        assertEquals(2500,robot.turret.getTargetShooterRpm(),0);
        set("aim"); set("flywheelStop"); tick(.02);
        assertEquals(AutonomousOutputCoordinator.Mode.AUTO,robot.outputs.yawMode());
        assertEquals(AutonomousOutputCoordinator.Mode.AUTO,robot.outputs.hoodMode());
        assertEquals(0,robot.turret.getTargetShooterRpm(),0);
        assertFalse(robot.transfer.isFeeding());
    }
    @Test public void relativeAdjustmentsResolveOnceAndRejectUnreachableTargets() {
        set("turretSetYaw","yawDeg",20);
        Command adjust=command("turretAdjustYaw","deltaDeg",5); adjust.start();
        for (int i=0;i<10;i++) { adjust.execute(); tick(.02); }
        assertEquals(25,robot.turret.getTargetYawDegrees(),0);
        set("hoodSet","travelDeg",25);
        assertThrows(IllegalArgumentException.class,()->command("hoodAdjust","deltaDeg",6).start());
        assertEquals(25,robot.turret.getTargetPitchDegrees(),0);
    }
    @Test public void manualFeedStartsGateAndBothStagesTogetherAndAlwaysStopsThem() {
        // Final TeleOp policy (CONTINUOUS only since 2026-11-19): once a feed is authorized, the gate-open command and
        // the full-power transfer (both linked motors) start together, with no gate delay.
        Command feed=command("feedManual","seconds",1); feed.start(); tick(0);
        assertTrue(robot.gate.isOpenCommanded()); assertTrue(robot.transfer.isFeeding());
        assertEquals(TransferSubsystem.FULL_POWER,power("transfer_motor_1"),0); assertEquals(TransferSubsystem.FULL_POWER,power("transfer_motor_2"),0);
        tick(.05);
        assertEquals(TransferSubsystem.FULL_POWER,power("transfer_motor_1"),0); assertEquals(TransferSubsystem.FULL_POWER,power("transfer_motor_2"),0);
        assertEquals(com.qualcomm.robotcore.hardware.DcMotor.RunMode.RUN_WITHOUT_ENCODER,stage1Mode());
        feed.end(EndCondition.INTERRUPTED);
        assertFalse(robot.gate.isOpenCommanded()); assertEquals(0,power("transfer_motor_1"),0); assertEquals(0,power("transfer_motor_2"),0);
        assertTrue(robot.commandFailed());
        assertEquals("CANCELLED",robot.lastOutcome());
    }
    @Test public void productionShotCoordinatorUsesTheFinalTeleOpContinuousFeed() {
        ShotCoordinator production=BioBuzzRobot.createShotCoordinator(robot.turret,TurretSubsystem.Alliance.RED);
        FiringCoordinator firing=production.firing();
        new CompetitionFeedController().updateSelection(0,firing);
        assertTrue("continuous, like both final TeleOps",firing.continuous());
        // A manual feed reaches FEEDING on the first update: no gate delay, gate and transfer together.
        firing.update(0.0,false,true,false,false,false,false,false,"");
        assertEquals(FiringCoordinator.State.FEEDING,firing.state());
        assertTrue(firing.gateOpen()); assertTrue(firing.feeding());
        assertEquals(CompetitionFeedController.FEED_WINDOW_SECONDS,firing.feedWindowSeconds,0);
    }
    @Test public void disjointManualSetpointsDoNotCancelExplicitManualFeeding() {
        Command feed=command("feedManual","seconds",1); feed.start(); tick(0); tick(.26);
        assertTrue(robot.transfer.isFeeding());
        set("turretSetYaw","yawDeg",12); set("hoodSet","travelDeg",4); set("flywheelSetRpm","rpm",2000);
        tick(.02);
        assertTrue(robot.transfer.isFeeding()); assertTrue(robot.gate.isOpenCommanded());
        feed.end(EndCondition.INTERRUPTED); assertFalse(robot.gate.isOpenCommanded());
    }
    @Test public void confirmedFullSurvivesPauseAndAllowsReverseUntilActualFeeding() {
        full.setSimulatedInputState(true); set("loadOn"); set("intakeOn");
        tick(0); tick(.499); assertFalse(robot.transfer.isFull());
        tick(.002); assertTrue(robot.transfer.isFull()); assertEquals(0,power("intake_motor"),0);
        assertStage1Loading(); // Intake stops; stage 1 runs on to seat the ball.
        tick(.498); assertStage1Loading(); assertEquals(0,power("intake_motor"),0);
        tick(.003); assertEquals(0,power("transfer_motor_1"),0); assertEquals(0,power("intake_motor"),0);
        set("transferStop"); full.setSimulatedInputState(false); set("loadOn"); tick(.02);
        assertFalse(robot.transfer.isFull()); assertStage1Loading();
        assertEquals(1,power("intake_motor"),0);
        set("intakeReverse"); tick(.02); assertEquals(-1,power("intake_motor"),0);
        Command feed=command("feedManual","seconds",1); feed.start(); tick(0); tick(.26);
        assertFalse(robot.transfer.isFull()); feed.end(EndCondition.NATURALLY);
    }
    @Test public void inhibitDominatesManualAndGateOnlyAndResumeDoesNotFeed() {
        set("feedInhibit");
        Command feed=command("feedManual","seconds",1); feed.start(); tick(.5);
        assertFalse(robot.gate.isOpenCommanded()); assertFalse(robot.transfer.isFeeding()); feed.end(EndCondition.INTERRUPTED);
        Command gate=command("gateOpen","seconds",1); gate.start(); tick(.5);
        assertFalse(robot.gate.isOpenCommanded()); gate.end(EndCondition.INTERRUPTED);
        set("feedResume"); tick(.5);
        assertFalse(robot.transfer.isFeeding()); assertFalse(robot.gate.isOpenCommanded());
    }
    @Test public void staleTimedCleanupCannotStopReplacementAndRunsOnce() {
        Command old=command("intakeRun","power",1,"seconds",1); old.start(); tick(.02);
        set("intakeSet","power",-.4); old.end(EndCondition.INTERRUPTED); old.end(EndCondition.INTERRUPTED); tick(.02);
        assertEquals(-.4,power("intake_motor"),0);
        Command gate=command("gateOpen","seconds",1); gate.start();
        set("loadOn"); gate.end(EndCondition.INTERRUPTED); tick(.02);
        assertTrue(robot.outputs.loading());
    }
    @Test public void flywheelSpinupRetainsOnlyNaturalSuccessAndStopsOnCancelOrTimeout() {
        Command spin=command("flywheelSpinUp","rpm",2500,"timeoutSeconds",2); spin.start();
        for (int i=0;i<100 && !spin.done();i++) tick(.02);
        assertTrue("Independent fake motor must reach speed before timeout",robot.turret.isShooterAtSpeed());
        spin.end(EndCondition.NATURALLY); tick(.02);
        assertEquals(2500,robot.turret.getTargetShooterRpm(),0);
        Command cancelled=command("flywheelSpinUp","rpm",2500,"timeoutSeconds",2); cancelled.start();
        cancelled.end(EndCondition.INTERRUPTED); tick(.02); assertEquals(0,robot.turret.getTargetShooterRpm(),0);
        Command timeout=command("flywheelSpinUp","rpm",3500,"timeoutSeconds",.001); timeout.start(); tick(.002);
        assertTrue(timeout.done()); timeout.end(EndCondition.NATURALLY);
        assertEquals(0,robot.turret.getTargetShooterRpm(),0); assertTrue(robot.commandFailed());
    }
    @Test public void unmeasuredPresetNeverAutomaticallyFeedsAndOutcomeSurvivesInstantSteps() {
        home();
        Command shot=command("shootPreset","preset","diagnostic-example","seconds",1); shot.start();
        for (int i=0;i<60;i++) { tick(.02); assertFalse(robot.transfer.isFeeding()); }
        assertTrue(shot.done()); shot.end(EndCondition.NATURALLY);
        assertTrue(robot.commandFailed()); set("intakeOff"); assertTrue(robot.commandFailed());
        assertEquals("INHIBITED",robot.lastOutcome());
        assertFalse(NamedCommands.condition("shotReady").getAsBoolean());
        assertFalse(robot.gate.isOpenCommanded());
    }
    /** Steps a volley like the scheduler (execute, then this loop's output apply). Returns true if it ever fed. */
    private boolean runVolley(Command volley, int maxLoops) {
        boolean fed = false;
        for (int i = 0; i < maxLoops && !volley.done(); i++) {
            volley.execute(); tick(.02); fed |= robot.transfer.isFeeding();
        }
        return fed;
    }
    @Test public void volleyHoldsFireUntilReadyTimeoutThenFiresWithHomedTurretAndStopsOutputs() {
        home();
        Command volley=command("volley","seconds",.5,"readyTimeoutSeconds",.3,"onTimeout","FIRE","after","OFF");
        volley.start();
        for (int i=0;i<10;i++) { volley.execute(); tick(.02); assertFalse("held until ready timeout",robot.transfer.isFeeding()); }
        assertFalse(volley.done());
        assertTrue("fed after the ready timeout (readiness bypassed, TeleOp GP1 A)",runVolley(volley,200));
        assertTrue(volley.done()); volley.end(EndCondition.NATURALLY);
        assertEquals("TIMEOUT",robot.lastOutcome()); assertTrue(robot.commandFailed());
        tick(.02);
        assertFalse(robot.gate.isOpenCommanded()); assertFalse(robot.transfer.isFeeding());
        assertEquals(0,power("transfer_motor_1"),0); assertEquals(0,power("transfer_motor_2"),0);
        assertEquals("after=OFF stops the flywheel",0,robot.turret.getTargetShooterRpm(),0);
        assertFalse(robot.outputs.aiming());
    }
    @Test public void volleyNeverFiresWithoutAHomedTurretOrWhenToldToSkip() {
        Command unhomed=command("volley","seconds",.5,"readyTimeoutSeconds",.2,"onTimeout","FIRE");
        unhomed.start();
        assertFalse("never fires in an unknown direction",runVolley(unhomed,100));
        assertTrue(unhomed.done()); unhomed.end(EndCondition.NATURALLY);
        assertEquals("TIMEOUT",robot.lastOutcome());
        home();
        Command skip=command("volley","seconds",.5,"readyTimeoutSeconds",.2,"onTimeout","SKIP");
        skip.start();
        assertFalse(runVolley(skip,100));
        assertTrue(skip.done()); skip.end(EndCondition.NATURALLY);
        assertEquals("TIMEOUT",robot.lastOutcome());
        assertFalse(robot.gate.isOpenCommanded());
    }
    @Test public void volleyInhibitWinsAndCancelStopsFeedingAndReportsCancelled() {
        home(); set("feedInhibit");
        Command inhibited=command("volley","seconds",.4,"readyTimeoutSeconds",.1,"onTimeout","FIRE");
        inhibited.start();
        assertFalse("inhibit dominates even the FIRE fallback",runVolley(inhibited,100));
        assertTrue(inhibited.done()); inhibited.end(EndCondition.NATURALLY);
        assertEquals("INHIBITED",robot.lastOutcome());
        set("feedResume");
        Command cancelled=command("volley","seconds",2,"readyTimeoutSeconds",.1,"onTimeout","FIRE");
        cancelled.start();
        for (int i=0;i<20;i++) { cancelled.execute(); tick(.02); }
        assertTrue(robot.transfer.isFeeding());
        cancelled.end(EndCondition.INTERRUPTED);
        assertFalse(robot.gate.isOpenCommanded()); assertEquals(0,power("transfer_motor_1"),0);
        assertEquals("CANCELLED",robot.lastOutcome());
    }
    @Test public void volleyAfterKeepRetainsAimAndIdleDropsToTeleOpIdleRpm() {
        home();
        Command keep=command("volley","seconds",.2,"readyTimeoutSeconds",.1,"onTimeout","FIRE","after","KEEP");
        keep.start(); runVolley(keep,100); keep.end(EndCondition.NATURALLY); tick(.02);
        assertTrue("KEEP leaves automatic aim + spin running",robot.outputs.aiming());
        assertEquals(AutonomousOutputCoordinator.Mode.AUTO,robot.outputs.flywheelMode());
        Command idle=command("volley","seconds",.2,"readyTimeoutSeconds",.1,"onTimeout","FIRE","after","IDLE");
        idle.start(); runVolley(idle,100); idle.end(EndCondition.NATURALLY); tick(.02);
        assertFalse(robot.outputs.aiming());
        assertEquals(CompetitionShotPipeline.FLYWHEEL_IDLE_RPM,robot.turret.getTargetShooterRpm(),0);
    }
    @Test public void volleyIsSkippedBeforeTheGateOpensWhenTooLateToFinishBeforeTheDeadline() {
        home();
        robot.hasStarted=true;
        // Default latest start = 29 s - seconds: a 2.5 s volley may start until 26.5 s on the match clock.
        robot.started=now-(long)(27.0e9);
        Command late=command("volley","seconds",2.5,"readyTimeoutSeconds",.1,"onTimeout","FIRE");
        late.start();
        assertFalse("no feed once it is too late",runVolley(late,100));
        assertTrue(late.done()); late.end(EndCondition.NATURALLY);
        assertEquals("TIMEOUT",robot.lastOutcome());
        assertFalse(robot.gate.isOpenCommanded());
        // Explicit later limit: the same 27 s clock is allowed, so it feeds.
        robot.started=now-(long)(27.0e9);
        Command allowed=command("volley","seconds",.4,"readyTimeoutSeconds",.1,"onTimeout","FIRE","latestStartS",28);
        allowed.start();
        assertTrue("fed with an explicit latestStartS past the clock",runVolley(allowed,100));
        allowed.end(EndCondition.NATURALLY);
        // Before START the clock reads 0, so the guard never blocks a bench run.
        robot.hasStarted=false;
        Command bench=command("volley","seconds",.4,"readyTimeoutSeconds",.1,"onTimeout","FIRE");
        bench.start();
        assertTrue(runVolley(bench,100)); bench.end(EndCondition.NATURALLY);
    }
    @Test public void volleyLatestStartIsValidatedAndCannotBlockAnAlreadyFeedingVolley() {
        assertThrows(IllegalArgumentException.class,()->command("volley","latestStartS",-1));
        assertThrows(IllegalArgumentException.class,()->command("volley","latestStartS",30));
        home();
        robot.hasStarted=true; robot.started=now-(long)(10.0e9);
        Command v=command("volley","seconds",1.0,"readyTimeoutSeconds",.1,"onTimeout","FIRE","latestStartS",10.5);
        v.start();
        boolean fed=false;
        for (int i=0;i<200 && !v.done();i++) {
            v.execute(); tick(.02); fed|=robot.transfer.isFeeding();
            if (i==20) robot.started=now-(long)(20.0e9); // the clock jumps past latestStartS mid-feed
        }
        assertTrue("a feed already under way is not cancelled by the guard",fed);
        v.end(EndCondition.NATURALLY);
    }
    @Test public void volleyArgumentsAreValidatedDuringInit() {
        assertThrows(IllegalArgumentException.class,()->command("volley","seconds",0));
        assertThrows(IllegalArgumentException.class,()->command("volley","seconds",29));
        assertThrows(IllegalArgumentException.class,()->command("volley","readyTimeoutSeconds",-1));
        assertThrows(IllegalArgumentException.class,()->command("volley","readyTimeoutSeconds",Double.NaN));
        assertThrows(IllegalArgumentException.class,()->command("volley","onTimeout","MAYBE"));
        assertThrows(IllegalArgumentException.class,()->command("volley","after","EXPLODE"));
        assertThrows(IllegalArgumentException.class,()->command("volley","balls",3));
        // TeleOp's GP2 trims are bounded by AutoAimAdjustments (+-10 deg yaw, +-5 deg hood, +-500 RPM).
        assertThrows(IllegalArgumentException.class,()->command("volley","yawTrimDeg",10.5));
        assertThrows(IllegalArgumentException.class,()->command("volley","hoodTrimDeg",-5.5));
        assertThrows(IllegalArgumentException.class,()->command("volley","rpmTrim",501));
        assertNotNull(command("volley","yawTrimDeg",-10,"hoodTrimDeg",5,"rpmTrim",-500));
        assertNotNull(command("volley"));
    }
    @Test public void boundedHomeTimeoutInvalidatesIncompleteHomeAndStopAllPreservesValidHomeAndPosture() {
        Command home=command("turretHome","timeoutSeconds",.1); home.start(); tick(.11);
        assertTrue(home.done()); home.end(EndCondition.NATURALLY); assertFalse(robot.turret.isHomed());
        assertEquals("TIMEOUT",robot.lastOutcome());
        home(); set("depollinatorDeploy"); set("flywheelSetRpm","rpm",2000); tick(.02);
        set("stopAll"); tick(.02);
        assertTrue(robot.turret.isHomed()); assertTrue(robot.depollinator.isDeployedCommanded());
        assertEquals(0,robot.turret.getTargetShooterRpm(),0);
        set("flywheelSetRpm","rpm",1500); tick(.02); assertEquals(1500,robot.turret.getTargetShooterRpm(),0);
    }
    @Test public void targetFrameTransformsOnlyAuthoredSide() {
        for (TurretSubsystem.HiveSide side:TurretSubsystem.HiveSide.values()) {
            assertEquals(side,AutonomousCommands.transformSide(side,AutonomousCommands.TargetFrame.FIELD,Math.PI));
            assertEquals(side,AutonomousCommands.transformSide(side,AutonomousCommands.TargetFrame.AUTHORED,0));
            assertNotEquals(side,AutonomousCommands.transformSide(side,AutonomousCommands.TargetFrame.AUTHORED,Math.PI));
        }
    }
    @Test public void exceptionDuringShutdownPreservesOriginalError() {
        BioBuzzAutoFromFile failing=new BioBuzzAutoFromFile() {
            @Override protected String autoName() { return "failure"; }
            @Override protected ZenithRobot createRobot() { return robot; }
            @Override public void initialize() { throw new IllegalStateException("original"); }
            @Override public void reset() { throw new IllegalStateException("cleanup"); }
        };
        IllegalStateException error=assertThrows(IllegalStateException.class,failing::runOpMode);
        assertEquals("original",error.getMessage()); assertEquals("cleanup",error.getSuppressed()[0].getMessage());
    }
    @Test public void realDriveHoldAndStopLeaveNoLaterFollowerOutput() {
        Command hold=command("driveHold","xIn",12,"yIn",0,"seconds",1);
        hold.start(); robot.follower().update(.02);
        assertEquals(com.pedropathing.follower.Follower.Mode.HOLD,robot.follower().mode());
        assertTrue(power("leftfront")+power("rightfront")+power("leftback")+power("rightback") > 0);
        set("driveStop"); robot.follower().update(.02);
        assertEquals(com.pedropathing.follower.Follower.Mode.IDLE,robot.follower().mode());
        for (String name:new String[]{"leftfront","rightfront","leftback","rightback"}) assertEquals(0,power(name),0);
        hold.end(EndCondition.INTERRUPTED);
    }
    @Test public void knownPoseArgumentsMirrorOnceAndRequireANewSensorSample() {
        map.get(FakeGoBildaPinpoint.class,"pinpoint").update(1); robot.drive.readSensors();
        AutoContext mirrored=new AutoContext() {
            @Override public long nanoTime() { return now; }
            @Override public com.pedropathing.follower.Follower follower() { return robot.follower(); }
            @Override public Object drive() { return robot.drive; }
            @Override public Pose alliance(Pose p) { return robot.mirror(p); }
        };
        NamedCommands.build("setFieldPose",args("xIn",12,"yIn",-24,"headingRad",.2),mirrored).start();
        assertEquals(-12,robot.follower().pose().x(),1e-8); assertEquals(24,robot.follower().pose().y(),1e-8);
        assertEquals(.2+Math.PI,robot.follower().pose().heading(),1e-8);
        assertFalse(robot.drive.ready(System.nanoTime()*1e-9));
        int reads=map.get(FakeGoBildaPinpoint.class,"pinpoint").busReadCount();
        robot.drive.readSensors();
        assertEquals(reads+1,map.get(FakeGoBildaPinpoint.class,"pinpoint").busReadCount());
        assertTrue(robot.drive.sample().fieldReferenced); assertTrue(robot.drive.ready(System.nanoTime()*1e-9));
        robot.follower().update(.02);
        NamedCommands.condition("localizationReady").getAsBoolean();
        assertEquals(reads+1,map.get(FakeGoBildaPinpoint.class,"pinpoint").busReadCount());
        NamedCommands.build("selectTarget",args("side","AUDIENCE","frame","AUTHORED"),mirrored).start();
        assertEquals(TurretSubsystem.HiveSide.FAR,robot.turret.getActiveHiveSide());
        NamedCommands.build("selectTarget",args("side","AUDIENCE","frame","FIELD"),mirrored).start();
        assertEquals(TurretSubsystem.HiveSide.AUDIENCE,robot.turret.getActiveHiveSide());
    }
    @Test public void cleanupFaultAttemptsRemainingOutputsAndRecordsFault() {
        FakeHardwareMap faultMap=new FakeHardwareMap(); boolean[] fail={false};
        FakeMotor first=new FakeMotor(2800,8,28) {
            @Override public void setPower(double power) {
                if (fail[0] && power == 0) throw new IllegalStateException("disconnected stage 1");
                super.setPower(power);
            }
        };
        FakeMotor second=new FakeMotor(2800,8,28);
        faultMap.register("transfer_motor_1",first); faultMap.register("transfer_motor_2",second);
        faultMap.register("distance_sensor",new FakeDigitalChannel());
        robot.transfer=new TransferSubsystem(faultMap);
        Command loading=command("loadUntilFull","seconds",1); loading.start();
        robot.transfer.update(now*1e-9,true,false); fail[0]=true;
        assertThrows(IllegalStateException.class,()->loading.end(EndCondition.INTERRUPTED));
        assertEquals(0,second.getPower(),0); assertTrue(robot.commandFailed());
        assertEquals("FAULT",robot.lastOutcome());
    }
    @Test public void invalidActionInsideUnselectedBranchStillFailsDuringInit() {
        AutoFile file=AutoFile.parse(Json.parse("{\"formatVersion\":4,\"start\":{\"pose\":{\"xIn\":0,\"yIn\":0}},\"steps\":["
                +"{\"kind\":\"branch\",\"condition\":\"queueFull\",\"then\":[{\"kind\":\"command\",\"name\":\"intakeSet\",\"args\":{\"power\":2}}],"
                +"\"else\":[{\"kind\":\"wait\",\"seconds\":0.01}]}]}","badBranch"),"badBranch",Collections.emptyMap());
        assertFalse(robot.transfer.isFull());
        assertThrows(IllegalArgumentException.class,()->AutoBuilder.build(file,context));
    }
    @Test public void localizationFaultRemainsPrimaryWhenMotorCleanupAlsoFails() {
        Harness op=new Harness(); op.hardwareMap=map; robot.init(op);
        robot.intake=new IntakeSubsystem(map) {
            @Override public void stop() { throw new IllegalStateException("intake disconnected during stop"); }
        };
        IllegalStateException failure=assertThrows(IllegalStateException.class,()->robot.periodic(op));
        assertTrue(failure.getMessage().contains("Pinpoint localization"));
        assertEquals("intake disconnected during stop",failure.getSuppressed()[0].getMessage());
        assertEquals("FAULT",robot.lastOutcome());
        assertFalse(robot.gate.isOpenCommanded()); assertEquals(0,power("transfer_motor_2"),0);
    }
    @Test public void autonomousInitAndLocalizationFaultNeverHandAPoseToTeleOp() {
        MotionSample earlier = new MotionSample(System.nanoTime() * 1e-9, .5, .5, 0, 0, 0, 0, 0, .02, true, true, "earlier run");
        AutoPoseHandoff.save(TurretSubsystem.Alliance.RED, earlier);
        Harness op=new Harness(); op.hardwareMap=map; robot.init(op);
        assertFalse(AutoPoseHandoff.take(TurretSubsystem.Alliance.RED, System.nanoTime() * 1e-9).pending());
        AutoPoseHandoff.save(TurretSubsystem.Alliance.RED, earlier);
        IllegalStateException failure=assertThrows(IllegalStateException.class,()->robot.periodic(op));
        assertTrue(failure.getMessage(),failure.getMessage().contains("never READY"));
        assertFalse(AutoPoseHandoff.take(TurretSubsystem.Alliance.RED, System.nanoTime() * 1e-9).pending());
    }
    /** The Pinpoint read stamps the real clock; keep the injected one just ahead so ready() sees a fresh sample. */
    private void aheadOfTheRealClock() { now = Math.max(now, System.nanoTime() + 20_000_000); }
    private static final String[] WHEELS={"leftfront","rightfront","leftback","rightback"};
    /** INIT-like pin: a READY Pinpoint, a field pose written, and a post-write sample with no pending reference. */
    private FakeGoBildaPinpoint seedFieldPose(Harness op) {
        op.hardwareMap=map; robot.init(op);
        FakeGoBildaPinpoint pinpoint=map.get(FakeGoBildaPinpoint.class,"pinpoint");
        pinpoint.update(1);
        robot.drive.readSensors(); robot.drive.setFieldPose(new Pose(0,0,0)); robot.drive.readSensors();
        return pinpoint;
    }
    /**
     * One dropped Pinpoint bulk read is reported NOT_READY / FAULT_BAD_READ for a single cycle (the driver keeps
     * its last good values). That must hold the wheels for the loop and leave the routine running, not end the auto.
     */
    @Test public void oneDiscardedPinpointReadHoldsStillAndResumes() {
        Harness op=new Harness(); FakeGoBildaPinpoint pinpoint=seedFieldPose(op);
        aheadOfTheRealClock(); map.updateAll(.02);
        robot.periodic(op);
        assertTrue("a healthy loop is ready",robot.drive.ready(robot.now()));
        for (String name:WHEELS) map.get(com.qualcomm.robotcore.hardware.DcMotorEx.class,name).setPower(.3);
        pinpoint.corruptNextBulkRead(); // The driver flags this read FAULT_BAD_READ and its data is unusable.
        aheadOfTheRealClock(); map.updateAll(.02);
        robot.periodic(op); // One discarded read: no exception, and the wheels are held.
        assertTrue("the corrupt read reached the grace path",robot.drive.localizationRecovering(robot.now()));
        for (String name:WHEELS) assertEquals(name,0,power(name),0);
        pinpoint.clearFault();
        aheadOfTheRealClock(); map.updateAll(.02);
        robot.periodic(op);
        assertTrue("the routine resumed on the next READY sample",robot.drive.ready(robot.now()));
    }
    /** The same dropout held beyond the grace is still terminal, and the message names the failing status. */
    @Test public void aSustainedPinpointDropoutStillStopsTheRoutineWithItsReason() {
        Harness op=new Harness(); FakeGoBildaPinpoint pinpoint=seedFieldPose(op);
        aheadOfTheRealClock(); map.updateAll(.02);
        robot.periodic(op);
        pinpoint.forceFault(com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.DeviceStatus.NOT_READY);
        now+=20_000_000; map.updateAll(.02);
        robot.periodic(op); // Inside the grace window: absorbed.
        assertTrue(robot.drive.localizationRecovering(robot.now()));
        now+=400_000_000; map.updateAll(.4);
        IllegalStateException failure=assertThrows(IllegalStateException.class,()->robot.periodic(op));
        assertTrue(failure.getMessage(),failure.getMessage().contains("NOT_READY"));
        assertEquals("FAULT",robot.lastOutcome());
    }
    /**
     * The loop as the runtime runs it (periodic, then the scheduled command, then the output step): a discarded
     * read on a live routine must not throw, must brake the wheels for that loop, and the routine must finish.
     */
    @Test public void aDiscardedPinpointReadKeepsALiveRoutineRunning() {
        Harness op=new Harness(); FakeGoBildaPinpoint pinpoint=seedFieldPose(op);
        aheadOfTheRealClock(); map.updateAll(.02); robot.drive.readSensors(); robot.onStart(op);
        int[] ticks={0};
        Command routine=new CommandBuilder().setExecute(() -> ticks[0]++).setDone(() -> ticks[0]>=12);
        Scheduler.schedule(routine);
        for (int i=0;i<25 && Scheduler.isScheduled(routine);i++) {
            aheadOfTheRealClock(); map.updateAll(.02);
            if (i==5) {
                for (String name:WHEELS) map.get(com.qualcomm.robotcore.hardware.DcMotorEx.class,name).setPower(.3);
                pinpoint.corruptNextBulkRead();
            }
            robot.periodic(op);
            if (i==5) {
                assertTrue("the corrupt read reached the grace path",robot.drive.localizationRecovering(robot.now()));
                for (String name:WHEELS) assertEquals("the gap brakes "+name,0,power(name),0);
            }
            Scheduler.execute();
            // afterLoop's output line, including the null pose the grace path produces.
            robot.outputs.apply(now*1e-9,robot.drive.ready(robot.now()) ? robot.drive.sample() : null,
                    robot.turret,robot.shots,robot.firing,robot.gate,robot.transfer,robot.intake);
        }
        assertFalse("the routine finished",Scheduler.isScheduled(routine));
        assertFalse("a discarded read is not a fault","FAULT".equals(robot.lastOutcome()));
        assertTrue(robot.drive.ready(robot.now()));
    }
    /** The grace brakes with the drivetrain only: Pedro's path must still be running afterwards. */
    @Test public void aLocalizationGapBrakesWithoutCancelingTheFollowerPath() {
        Harness op=new Harness(); FakeGoBildaPinpoint pinpoint=seedFieldPose(op);
        aheadOfTheRealClock(); map.updateAll(.02); robot.drive.readSensors();
        robot.drive.follower().follow(robot.drive.atSpeed(Paths.line(new Pose(0,0,0),new Pose(24,0,0)).constant(0),.3));
        for (int i=0;i<4;i++) { aheadOfTheRealClock(); map.updateAll(.02); robot.drive.readSensors(); robot.drive.update(); }
        assertFalse("the path is running",robot.drive.idle());
        pinpoint.corruptNextBulkRead();
        aheadOfTheRealClock(); map.updateAll(.02);
        robot.periodic(op); // Brakes in place and skips this loop's follower update.
        assertTrue("the gap did not cancel the path",robot.drive.follower().following());
        assertFalse(robot.drive.idle());
        aheadOfTheRealClock(); map.updateAll(.02);
        robot.periodic(op);
        assertTrue("the path resumes",robot.drive.follower().following());
    }
    /** Reads like INIT until the seeded pose is written (after the settle time) and confirmed. Real Pinpoint clock. */
    private static void confirmStartPose(PedroDrive drive) {
        long deadline=System.nanoTime()+3_000_000_000L;
        do { drive.readSensors(); Thread.yield(); }
        while (!drive.ready(drive.sample().time) && System.nanoTime()<deadline);
    }
    /** The driver writes X, Y and heading separately and reports no failure: a lost heading must not start a path. */
    @Test public void aLostStartHeadingWriteIsRewrittenBeforeTheDriveIsReady() {
        int[] dropped={0};
        FakeHardwareMap lossy=new FakeHardwareMap();
        for (String name:WHEELS) lossy.register(name,new FakeMotor(2800,8,28));
        FakeGoBildaPinpoint pinpoint=new FakeGoBildaPinpoint() {
            @Override public void setHeading(double heading,org.firstinspires.ftc.robotcore.external.navigation.AngleUnit unit) {
                if (heading!=0 && dropped[0]==0) { dropped[0]++; return; }
                super.setHeading(heading,unit);
            }
        };
        lossy.register("pinpoint",pinpoint);
        PedroDrive drive=new PedroDrive(lossy); pinpoint.update(1);
        drive.setStartPose(new Pose(-6.5,-64.71,Math.PI/2));
        confirmStartPose(drive);
        assertEquals("the first heading write was lost",1,dropped[0]);
        assertTrue(drive.ready(drive.sample().time));
        assertEquals(Math.PI/2,drive.sample().heading,1e-3);
        assertEquals(-6.5,drive.sample().x*PedroConfiguration.INCHES_PER_METER,1e-2);
    }
    /** A pose written during the IMU reset can be lost, so the start pose waits for TeleOp's settle time. */
    @Test public void theStartPoseIsNotWrittenBeforeThePinpointSettles() {
        map.get(FakeGoBildaPinpoint.class,"pinpoint").update(1);
        robot.drive.setStartPose(new Pose(10,20,1));
        for (int i=0;i<3;i++) robot.drive.readSensors();
        assertFalse(robot.drive.sample().fieldReferenced);
        assertFalse(robot.drive.ready(robot.drive.sample().time));
        confirmStartPose(robot.drive);
        assertTrue(robot.drive.ready(robot.drive.sample().time));
        assertEquals(10,robot.drive.sample().x*PedroConfiguration.INCHES_PER_METER,1e-2);
    }
    /** The grace is wall time: a slow loop must not turn one discarded read into a fault, but two in a row do. */
    @Test public void oneDiscardedReadAfterASlowLoopIsNotAFault() {
        Harness op=new Harness(); FakeGoBildaPinpoint pinpoint=seedFieldPose(op);
        aheadOfTheRealClock(); map.updateAll(.02); robot.periodic(op);
        pinpoint.forceFault(com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.DeviceStatus.NOT_READY);
        now+=400_000_000; map.updateAll(.4);
        robot.periodic(op);
        assertTrue(robot.drive.localizationRecovering(robot.now()));
        for (String name:WHEELS) assertEquals(name,0,power(name),0);
        now+=20_000_000; map.updateAll(.02);
        assertThrows(IllegalStateException.class,()->robot.periodic(op));
    }
    /** START re-reads instead of ending the run when the last INIT read was the discarded one. */
    @Test public void startSurvivesADiscardedLastInitRead() {
        BioBuzzRobot live=new BioBuzzRobot(TurretSubsystem.Alliance.RED,AutonomousProfile.FULL_ROBOT,System::nanoTime);
        Harness op=new Harness(); op.hardwareMap=map; live.init(op);
        FakeGoBildaPinpoint pinpoint=map.get(FakeGoBildaPinpoint.class,"pinpoint"); pinpoint.update(1);
        live.drive.setStartPose(new Pose(-6.5,-64.71,Math.PI/2)); confirmStartPose(live.drive);
        pinpoint.corruptNextBulkRead(); live.drive.readSensors();
        assertFalse(live.drive.ready(live.now()));
        pinpoint.clearFault();
        live.onStart(op);
        assertTrue(live.running);
        live.onStop(op);
    }
    @Test public void actualZenithUiSavedRoutineRunsThroughNativeFactoriesAndStops() throws Exception {
        AutoFile file=AutoFile.load(AutoSource.directory(new File("src/test/resources/zenith")),"new-auto");
        robot.observeSteps(file.steps);
        context.pose=file.startPose;
        AutoContext runtime=new AutoContext() {
            @Override public com.pedropathing.follower.Follower follower() { return context.follower; }
            @Override public com.pedropathing.paths.Path atSpeed(com.pedropathing.paths.Path path,double speed) { return context.atSpeed(path,speed); }
            @Override public Object drive() { return robot.drive; }
            @Override public Pose alliance(Pose p) { return p; }
            @Override public long nanoTime() { return now; }
            @Override public Command step(String id,Command body) { return robot.step(id,body); }
        };
        Command routine=AutoBuilder.build(file,runtime); Scheduler.schedule(routine);
        for (int i=0;i<500 && Scheduler.isScheduled(routine);i++) {
            now+=20_000_000; map.updateAll(.02); robot.turret.update(now*1e-9); robot.transfer.readSensors(now*1e-9);
            context.now=now; context.advance(); Scheduler.execute();
            robot.outputs.apply(now*1e-9,ControllerFixtures.pose(now*1e-9,1,-1,0,0,0,0).withReference(1),
                    robot.turret,robot.shots,robot.firing,robot.gate,robot.transfer,robot.intake);
        }
        assertFalse(Scheduler.isScheduled(routine));
        assertEquals(Collections.singletonList(.15),context.speeds);
        assertTrue(context.followed.get(0).getSegments().get(0).curve.getClass().getSimpleName().contains("Bezier"));
        assertEquals("TIMEOUT",robot.lastOutcome()); // False queueFull wait, preserved by stopAll.
        assertFalse(robot.gate.isOpenCommanded()); assertFalse(robot.transfer.isFeeding());
        assertEquals(0,power("intake_motor"),0); assertEquals(0,robot.turret.getTargetShooterRpm(),0);
    }
    @Test public void actualVolleyRoutineRunsThroughNativeBuilderBranchesOnItsOutcomeAndStops() throws Exception {
        home();
        AutoFile file=AutoFile.load(AutoSource.directory(new File("src/test/resources/zenith")),"volley-check");
        robot.observeSteps(file.steps);
        context.pose=file.startPose;
        AutoContext runtime=new AutoContext() {
            @Override public com.pedropathing.follower.Follower follower() { return context.follower; }
            @Override public com.pedropathing.paths.Path atSpeed(com.pedropathing.paths.Path path,double speed) { return context.atSpeed(path,speed); }
            @Override public Object drive() { return robot.drive; }
            @Override public Pose alliance(Pose p) { return p; }
            @Override public long nanoTime() { return now; }
            @Override public Command step(String id,Command body) { return robot.step(id,body); }
        };
        Command routine=AutoBuilder.build(file,runtime); Scheduler.schedule(routine);
        boolean fed=false;
        for (int i=0;i<800 && Scheduler.isScheduled(routine);i++) {
            now+=20_000_000; map.updateAll(.02); robot.turret.update(now*1e-9); robot.transfer.readSensors(now*1e-9);
            context.now=now; context.advance(); Scheduler.execute();
            robot.outputs.apply(now*1e-9,ControllerFixtures.pose(now*1e-9,1,-1,0,0,0,0).withReference(1),
                    robot.turret,robot.shots,robot.firing,robot.gate,robot.transfer,robot.intake);
            fed |= robot.transfer.isFeeding();
        }
        assertFalse(Scheduler.isScheduled(routine));
        assertTrue("the volley fed once its ready timeout elapsed",fed);
        // The fake robot is never READY, so the volley timed out into the readiness-bypassed fire and reported TIMEOUT;
        // the authored commandFailed branch ran and its stopAll left everything stopped.
        assertEquals("TIMEOUT",robot.lastOutcome());
        assertFalse(robot.gate.isOpenCommanded()); assertFalse(robot.transfer.isFeeding());
        assertEquals(0,power("transfer_motor_1"),0); assertEquals(0,robot.turret.getTargetShooterRpm(),0);
    }
    // ---- TeleOp functions added to Zenith 2026-11-23 ----
    private boolean condition(String name) { return NamedCommands.condition(name).getAsBoolean(); }
    private Command runUntilDone(Command command, int maxLoops) {
        command.start();
        for (int i=0;i<maxLoops && !command.done();i++) { slideLoop(.02); command.execute(); }
        assertTrue("bounded step finished",command.done()); command.end(EndCondition.NATURALLY);
        return command;
    }
    @Test public void productionInitUsesTeleOpsFlywheelControllerSlideAndLights() {
        Harness op=new Harness(); op.hardwareMap=map; robot.init(op);
        assertEquals("TeleOp's bang-bang + feedforward fusion",CompetitionShotPipeline.FLYWHEEL_CONTROLLER,
                robot.turret.getShooterController());
        assertNotNull(robot.slide); assertNotNull(robot.lights);
        robot.onStop(op);
        assertEquals(0,slideServo.getPower(),0);
    }
    @Test public void slideStepsRaiseAndLowerLikeTeleOpAndTheWaitReportsSuccess() {
        set("slideRaise"); assertTrue(robot.slide.isUpCommanded());
        runUntilDone(command("waitSlideSettled","timeoutSeconds",5),250);
        assertEquals("SUCCESS",robot.lastOutcome());
        assertTrue(condition("slideUp")); assertFalse(condition("slideDown")); assertFalse(condition("slideFault"));
        assertEquals(LinearSlideController.MAX_TRAVEL_DEG,slideShaftDeg,LinearSlideController.TOLERANCE_DEG+5);
        set("slideLower");
        runUntilDone(command("waitSlideSettled"),250);
        assertEquals("SUCCESS",robot.lastOutcome()); assertTrue(condition("slideDown"));
        assertEquals(0,slideShaftDeg,LinearSlideController.TOLERANCE_DEG+5);
        // stopAll is resumable and keeps the slide's commanded end (positional posture), like the depollinator.
        set("slideRaise"); set("stopAll"); assertTrue(robot.slide.isUpCommanded());
    }
    @Test public void stalledSlideEndsTheWaitAsFaultAndANewStepRetries() {
        set("slideRaise");
        Command wait=command("waitSlideSettled","timeoutSeconds",5); wait.start();
        for (int i=0;i<100 && !wait.done();i++) { now+=20_000_000; robot.slide.update(); wait.execute(); } // model never moves
        assertTrue(wait.done()); wait.end(EndCondition.NATURALLY);
        assertEquals("FAULT",robot.lastOutcome()); assertTrue(condition("slideFault")); assertTrue(robot.commandFailed());
        set("slideLower"); assertFalse("a new slide step retries",condition("slideFault"));
    }
    @Test public void missingSlideRejectsSlideStepsDuringInitButNotStopAll() {
        robot.slide=null;
        for (String name:new String[]{"slideRaise","slideLower","waitSlideSettled"})
            assertThrows(name,IllegalArgumentException.class,()->command(name));
        assertFalse(condition("slideUp")); assertFalse(condition("slideFault"));
        set("stopAll");
    }
    @Test public void intakeForceRunsIntakeAndStage1PastFullUntilTheNextIntakeStep() {
        full.setSimulatedInputState(true); set("loadOn"); set("intakeOn");
        tick(0); tick(.6); assertTrue(robot.transfer.isFull()); tick(.6);
        assertEquals("confirmed full stops TeleOp's automatic intake",0,power("intake_motor"),0);
        assertEquals(0,power("transfer_motor_1"),0);
        set("intakeForce"); tick(.02); tick(1);
        assertEquals("TeleOp RB: intake forward past full",1,power("intake_motor"),0); assertStage1Loading();
        set("loadOff"); tick(.02); assertStage1Loading(); // the force, not automatic loading, runs stage 1
        set("intakeForce"); set("feedInhibit"); tick(.02);
        assertEquals("RB still runs the intake while inhibited",1,power("intake_motor"),0);
        assertEquals("inhibit (GP2 LT) stops the transfer",0,power("transfer_motor_1"),0);
        set("feedResume"); set("intakeOn"); tick(.02);
        assertEquals("the next intake step ends the force",0,power("intake_motor"),0);
        assertEquals(0,power("transfer_motor_1"),0);
        set("intakeForce"); set("stopAll"); tick(.02); assertEquals(0,power("intake_motor"),0);
    }
    // ---- TeleOp parity (doc/ZenithParityAudit.md, 2026-11-23): the auto's gate/transfer/intake requests go through
    // CompetitionShotPipeline.feed, the competition TeleOp's own arbitration, instead of a separate copy. ----
    @Test public void intakeOnIsTeleOpsAutomaticCollectionThatPausesWhileShootingOrInhibited() {
        set("loadOn"); set("intakeOn"); tick(.02);
        assertEquals(1,power("intake_motor"),0);
        Command feed=command("feedManual","seconds",1); feed.start(); tick(.02);
        assertTrue(robot.transfer.isFeeding());
        assertEquals("TeleOp pauses automatic collection while shooting",0,power("intake_motor"),0);
        feed.end(EndCondition.NATURALLY); tick(.02);
        assertEquals("collection resumes after the feed",1,power("intake_motor"),0);
        set("intakeForce");
        Command forcedFeed=command("feedManual","seconds",1); forcedFeed.start(); tick(.02);
        assertEquals("RB (intakeForce) overrides the pause, as in TeleOp",1,power("intake_motor"),0);
        forcedFeed.end(EndCondition.NATURALLY);
        set("intakeOn"); set("feedInhibit"); tick(.02);
        assertEquals("GP2 LT pauses automatic collection",0,power("intake_motor"),0);
        set("feedResume"); tick(.02);
        assertEquals(1,power("intake_motor"),0);
    }
    @Test public void reverseIntakePausesStage1LoadingLikeTeleOpLb() {
        set("loadOn"); set("intakeOn"); tick(.02); assertStage1Loading();
        set("intakeReverse"); tick(.02);
        assertEquals(-1,power("intake_motor"),0);
        assertEquals("LB reverses the intake only and pauses stage-1 loading",0,power("transfer_motor_1"),0);
        set("intakeSet","power",-.5); tick(.02);
        assertEquals(-.5,power("intake_motor"),1e-9); assertEquals(0,power("transfer_motor_1"),0);
        set("intakeSet","power",.5); tick(.02);
        assertEquals("a positive request is automatic collection at that power",.5,power("intake_motor"),1e-9);
        assertStage1Loading();
    }
    @Test public void loadingNeverRunsWhileFeedIsInhibited() {
        set("feedInhibit"); set("loadOn"); set("intakeOn"); tick(.02);
        assertEquals("GP2 LT stops the transfer even with loading latched on",0,power("transfer_motor_1"),0);
        assertEquals(0,power("intake_motor"),0);
        set("feedResume"); tick(.02);
        assertStage1Loading(); assertEquals(1,power("intake_motor"),0);
    }
    @Test public void automaticAimWithoutASolutionHoldsTeleOpsManualRpm() {
        // Turret not homed: no aimable solution, like TeleOp RT before a solution exists.
        set("aim"); tick(.02);
        assertFalse(robot.shots.solution().aimable);
        assertEquals("TeleOp's manual RPM from START, not a stopped flywheel",
                CompetitionShotPipeline.FLYWHEEL_IDLE_RPM,robot.turret.getTargetShooterRpm(),0);
        set("flywheelSetRpm","rpm",2500); set("aim"); tick(.02);
        assertEquals("the routine's last manual RPM",2500,robot.turret.getTargetShooterRpm(),0);
        set("aim","spin",false); tick(.02);
        assertEquals("spin:false still stops the flywheel",0,robot.turret.getTargetShooterRpm(),0);
        set("stopAll"); tick(.02); assertEquals(0,robot.turret.getTargetShooterRpm(),0);
    }
    @Test public void turretHomeClearsAutoAimTrimsLikeTeleOpGp2X() {
        set("aimTrim","yawTrimDeg",2,"hoodTrimDeg",-1,"rpmTrim",50);
        assertEquals(2,robot.outputs.currentTrims().yawDeg(),0);
        Command home=command("turretHome","timeoutSeconds",.1); home.start(); home.end(EndCondition.INTERRUPTED);
        assertEquals(0,robot.outputs.currentTrims().yawDeg(),0);
        assertEquals(0,robot.outputs.currentTrims().hoodDeg(),0);
        assertEquals(0,robot.outputs.currentTrims().rpm(),0);
    }
    /** One output loop 20 ms later with the robot at field Y (m); pose history ignores non-increasing timestamps. */
    private void applyAtFieldY(double yMeters) {
        now+=20_000_000;
        robot.outputs.apply(now*1e-9,ControllerFixtures.pose(now*1e-9,1,yMeters,0,0,0,0).withReference(1),
                robot.turret,robot.shots,robot.firing,robot.gate,robot.transfer,robot.intake);
    }
    @Test public void nearestTargetFollowsTheRobotsHalfLikeTeleOpAndAFixedSideDoesNot() {
        set("aim","side","NEAREST"); assertTrue(robot.shots.followsNearestCell());
        applyAtFieldY(.5);
        assertEquals(TurretSubsystem.HiveSide.FAR,robot.shots.target().side);
        applyAtFieldY(-.5);
        assertEquals(TurretSubsystem.HiveSide.AUDIENCE,robot.shots.target().side);
        assertEquals(TurretSubsystem.Alliance.RED,robot.shots.target().alliance);
        set("aim","side","FAR"); assertFalse(robot.shots.followsNearestCell());
        applyAtFieldY(-.5);
        assertEquals(TurretSubsystem.HiveSide.FAR,robot.shots.target().side);
        set("selectTarget","side","NEAREST","frame","AUTHORED"); assertTrue(robot.shots.followsNearestCell());
    }
    @Test public void flywheelIdleIsTeleOpsIdleRpm() {
        set("flywheelIdle"); tick(.02);
        assertEquals(CompetitionShotPipeline.FLYWHEEL_IDLE_RPM,robot.turret.getTargetShooterRpm(),0);
        assertEquals(AutonomousOutputCoordinator.Mode.MANUAL,robot.outputs.flywheelMode());
        set("aimTrim","yawTrimDeg",2,"hoodTrimDeg",-1,"rpmTrim",50); set("aimTrim");
        assertThrows(IllegalArgumentException.class,()->command("aimTrim","rpmTrim",501));
    }
    @Test public void lightsShowOverridesThenTeleOpColorsReturn() {
        robot.hasStarted=true;
        set("lightsShow","color","GREEN","seconds",1); robot.updateLights(now*1e-9);
        for (String name:new String[]{RobotStatusLights.HW_INTAKE,RobotStatusLights.HW_SHOOTER,RobotStatusLights.HW_STATUS})
            assertEquals(name,RobotStatusLights.Color.GREEN.position,map.get(FakeServo.class,name).getPosition(),1e-9);
        set("intakeReverse"); tick(1.1); robot.updateLights(now*1e-9);
        // The intake light is the estimated ball count (the empty fixture is WHITE), not the intake direction.
        assertEquals("TeleOp's empty-queue color",RobotStatusLights.Color.WHITE.position,
                map.get(FakeServo.class,RobotStatusLights.HW_INTAKE).getPosition(),1e-9);
        assertThrows(IllegalArgumentException.class,()->command("lightsShow","seconds",1));
        assertThrows(IllegalArgumentException.class,()->command("lightsShow","color","PINK","seconds",1));
    }
    @Test public void relocalizeNeedsTheLimelightAndIsRejectedDuringInitWithoutIt() {
        assertFalse(robot.turret.hasLimelight());
        assertThrows(IllegalArgumentException.class,()->command("relocalize","timeoutSeconds",2));
        assertFalse(condition("relocalized"));
    }
    @Test public void teleOpFunctionRoutineRunsThroughNativeBuilderAndStops() throws Exception {
        AutoFile file=AutoFile.load(AutoSource.directory(new File("src/test/resources/zenith")),"teleop-functions-check");
        robot.observeSteps(file.steps);
        context.pose=file.startPose;
        AutoContext runtime=new AutoContext() {
            @Override public com.pedropathing.follower.Follower follower() { return context.follower; }
            @Override public com.pedropathing.paths.Path atSpeed(com.pedropathing.paths.Path path,double speed) { return context.atSpeed(path,speed); }
            @Override public Object drive() { return robot.drive; }
            @Override public Pose alliance(Pose p) { return p; }
            @Override public long nanoTime() { return now; }
            @Override public Command step(String id,Command body) { return robot.step(id,body); }
        };
        Command routine=AutoBuilder.build(file,runtime); Scheduler.schedule(routine);
        boolean slideWentUp=false, forced=false, idle=false;
        full.setSimulatedInputState(true);
        for (int i=0;i<600 && Scheduler.isScheduled(routine);i++) {
            now+=20_000_000; map.updateAll(.02); robot.turret.update(now*1e-9); robot.transfer.readSensors(now*1e-9);
            context.now=now; context.advance(); Scheduler.execute();
            robot.outputs.apply(now*1e-9,ControllerFixtures.pose(now*1e-9,1,-1,0,0,0,0).withReference(1),
                    robot.turret,robot.shots,robot.firing,robot.gate,robot.transfer,robot.intake);
            robot.slide.update(); slideTick(.02);
            slideWentUp |= robot.slide.getState() == LinearSlideController.State.UP;
            forced |= robot.transfer.isFull() && power("intake_motor") == 1;
            idle |= robot.turret.getTargetShooterRpm() == CompetitionShotPipeline.FLYWHEEL_IDLE_RPM;
        }
        assertFalse(Scheduler.isScheduled(routine));
        assertTrue(slideWentUp); assertTrue("intakeForce ran past a confirmed full queue",forced); assertTrue(idle);
        assertTrue(robot.shots.followsNearestCell());
        assertEquals("SUCCESS",robot.lastOutcome()); // The final slideDown condition wait, preserved by stopAll.
        assertTrue(condition("slideDown"));
        assertEquals(0,power("intake_motor"),0); assertEquals(0,robot.turret.getTargetShooterRpm(),0);
    }
    /** One runtime loop: periodic, the scheduler, then afterLoop. */
    private void autoLoop(BioBuzzRobot live, Harness op) {
        aheadOfTheRealClock(); now+=20_000_000; map.updateAll(.02);
        live.periodic(op); Scheduler.execute(); live.afterLoop(op);
    }
    /** The turret's through-bore encoder shares the intake motor's port. */
    private void turretAt(double yawDeg) {
        map.get(FakeMotor.class,"intake_motor").setEncoderMeasuringAnotherMechanism(
                yawDeg*TurretSubsystem.TURRET_TICKS_PER_DEGREE*TurretSubsystem.ENCODER_DIRECTION_SIGN,0);
    }
    /** A started full robot with the turret aimed away from home and the depollinator deployed. */
    private Harness startedAwayFromHome() {
        Harness op=new Harness(); op.watchStopRequests();
        now=System.nanoTime()-5_000_000_000L; // Homing advances the injected clock; stay behind the Pinpoint's real one.
        seedFieldPose(op); home();
        aheadOfTheRealClock(); map.updateAll(.02); robot.drive.readSensors(); robot.onStart(op);
        robot.depollinator.deploy(); robot.turret.setTargetYawDegrees(120); robot.turret.applyYawCommand(now*1e-9);
        turretAt(120);
        robot.turret.update(now*1e-9);
        assertEquals(120,robot.turret.getEncoderAngleDegrees(),.1);
        return op;
    }
    private void assertEndsHome(Harness op) {
        assertFalse("the OpMode waits for the servos to travel",op.stopRequested);
        assertFalse(robot.running); assertFalse(robot.depollinator.isDeployedCommanded());
        assertEquals(0,robot.turret.getTargetYawDegrees(),0);
        for (String name:WHEELS) assertEquals(name,0,power(name),0);
        assertEquals(0,robot.turret.getTargetShooterRpm(),0);
        double began=robot.elapsedSeconds();
        double yaw=120;
        for (int i=0;i<200 && !op.stopRequested;i++) {
            yaw=Math.max(0,yaw-TurretControl.MAX_YAW_DEG_PER_SECOND*.02); turretAt(yaw); // Rated servo travel.
            autoLoop(robot,op);
        }
        assertEquals("the turret arrived before the stop",0,robot.turret.getEncoderAngleDegrees(),.1);
        assertTrue(op.stopRequested);
        assertTrue(robot.elapsedSeconds()-began<=BioBuzzRobot.END_HOMING_SECONDS+.1);
        assertEquals(TurretSubsystem.ROTATION_HOME_SERVO_POS,robot.turret.getLastCommandedRotationServoPos(),1e-6);
        assertEquals(DepollinatorSubsystem.HOME_ANGLE_DEG/DepollinatorSubsystem.SERVO_TRAVEL_DEG,
                map.get(com.qualcomm.robotcore.hardware.Servo.class,"depollinator").getPosition(),1e-9);
    }
    @Test public void aFinishedRoutineHomesTheTurretAndDepollinatorBeforeStopping() {
        Harness op=startedAwayFromHome();
        autoLoop(robot,op); // Nothing is scheduled: the routine is over.
        assertEndsHome(op);
    }
    @Test public void theGlobalDeadlineStillHomesTheTurretAndDepollinatorInsideThirtySeconds() {
        Harness op=startedAwayFromHome();
        aheadOfTheRealClock(); robot.started=now-(long)(PedroConfiguration.MAX_AUTONOMOUS_SECONDS*1e9);
        autoLoop(robot,op);
        assertEquals("TIMEOUT",robot.lastOutcome());
        assertEndsHome(op);
        assertTrue(robot.elapsedSeconds()<30);
    }
    private double chassisXMeters;
    /** A started full robot with both servos already home, on a Pinpoint that follows a simulated chassis. */
    private Harness startedAtHome() {
        Harness op=new Harness(); op.watchStopRequests();
        now=System.nanoTime()-5_000_000_000L;
        FakeGoBildaPinpoint pinpoint=map.get(FakeGoBildaPinpoint.class,"pinpoint");
        pinpoint.setPhysicalPodMount(32,-74,PinpointOdometry.X_POD_DIRECTION,PinpointOdometry.Y_POD_DIRECTION,2000/(32*Math.PI));
        pinpoint.attachChassisAt(0,0,0);
        seedFieldPose(op); home(); coastLoop(op,0,false); robot.onStart(op);
        return op;
    }
    /** One 20 ms loop with the chassis moving at this speed; the injected clock stays on the Pinpoint's real one. */
    private void coastLoop(Harness op,double metersPerSecond,boolean run) {
        chassisXMeters+=metersPerSecond*.02;
        map.get(FakeGoBildaPinpoint.class,"pinpoint").moveChassisTo(chassisXMeters*1000,0,0);
        aheadOfTheRealClock(); map.updateAll(.02);
        if (!run) { robot.drive.readSensors(); return; }
        robot.periodic(op); Scheduler.execute(); robot.afterLoop(op);
    }
    @Test public void theAutoWaitsForTheCoastSoTeleOpStartsFromTheRestingPose() {
        Harness op=startedAtHome();
        coastLoop(op,1,true); // Nothing is scheduled: the routine ends while the robot is still moving.
        double whenItEnded=chassisXMeters;
        assertFalse(robot.running);
        for (double speed=.9;speed>.05;speed-=.1) {
            assertFalse("still coasting",op.stopRequested);
            coastLoop(op,speed,true);
            for (String name:WHEELS) assertEquals(name,0,power(name),0);
        }
        for (int i=0;i<10 && !op.stopRequested;i++) coastLoop(op,0,true);
        assertTrue("stops once at rest",op.stopRequested);
        assertTrue("the coast is worth recording",chassisXMeters-whenItEnded>.05);
        double time=System.nanoTime()*1e-9;
        AutoPoseHandoff.Pending pending=AutoPoseHandoff.take(TurretSubsystem.Alliance.RED,time);
        pending.poll(time,true);
        org.firstinspires.ftc.robotcore.external.navigation.Pose2D applied=
                pending.poll(time+AutoPoseHandoff.PINPOINT_SETTLE_SECONDS+.01,true);
        assertNotNull(pending.status(),applied);
        assertEquals(chassisXMeters,applied.getX(org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit.METER),.005);
    }
    @Test public void aPinpointDropoutWhileCoastingHandsNoPoseToTeleOp() {
        Harness op=startedAtHome();
        coastLoop(op,1,true);
        FakeGoBildaPinpoint pinpoint=map.get(FakeGoBildaPinpoint.class,"pinpoint");
        pinpoint.forceFault(com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.DeviceStatus.NOT_READY);
        for (int i=0;i<3;i++) { now+=200_000_000; coastLoop(op,.5,true); }
        assertFalse(AutoPoseHandoff.take(TurretSubsystem.Alliance.RED,System.nanoTime()*1e-9).pending());
        now+=1_000_000_000; coastLoop(op,0,true);
        assertTrue("the time limit still ends the OpMode",op.stopRequested);
    }
    private static final class Harness extends BioBuzzAutoFromFile {
        boolean stopRequested;
        /** requestOpModeStop() is final and goes to the SDK's package-private services; record it here. */
        void watchStopRequests() {
            try {
                java.lang.reflect.Field services=null;
                for (Class<?> type=getClass();services==null;type=type.getSuperclass())
                    for (java.lang.reflect.Field field:type.getDeclaredFields())
                        if (field.getName().equals("internalOpModeServices")) services=field;
                services.setAccessible(true);
                services.set(this,Proxy.newProxyInstance(getClass().getClassLoader(),new Class<?>[]{services.getType()},(p,m,a)->{
                    if (m.getName().equals("requestOpModeStop")) stopRequested=true;
                    return null;
                }));
            } catch (IllegalAccessException e) { throw new AssertionError(e); }
        }
        Harness() {
            spec=AutoFile.parse(Json.parse("{\"formatVersion\":4,\"alliance\":\"RED\",\"start\":{\"pose\":{\"xIn\":0,\"yIn\":0}},\"steps\":[{\"kind\":\"wait\",\"seconds\":0.1}]}","fixture"),"fixture",Collections.emptyMap());
            telemetry=(Telemetry)Proxy.newProxyInstance(getClass().getClassLoader(),new Class<?>[]{Telemetry.class},
                    (p,m,a)->m.getReturnType()==boolean.class ? (Object)false : null);
        }
        @Override protected String autoName() { return "fixture"; }
        @Override protected ZenithRobot createRobot() { return BioBuzzRobot.pollenTest(); }
    }
}
