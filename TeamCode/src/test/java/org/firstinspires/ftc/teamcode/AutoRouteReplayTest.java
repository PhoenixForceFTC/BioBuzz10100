package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import org.horizon36596.simloop.fakehardware.*;
import org.horizon36596.zenith.AutoFile;
import org.horizon36596.zenith.AutoSource;
import org.horizon36596.zenith.ivy.AutoBuilder;
import org.horizon36596.zenith.ivy.AutoContext;
import org.horizon36596.zenith.ivy.NamedCommands;
import org.junit.*;
import java.io.File;
import java.util.*;
import static org.junit.Assert.*;

/**
 * Replays a routine from {@code autos/} through the production commands, aiming and firing code. The chassis follows
 * each path perfectly at an assumed speed and the turret slews at an assumed rate, so this checks sequencing, aim
 * targets and readiness order. It says nothing about real path error, balls or whether a shot goes in.
 */
public class AutoRouteReplayTest {
    private static final double DT = .02;
    /** Assumed chassis motion (in/s, in/s^2), below the tuned maximum. */
    private static final double SPEED = 50, ACCELERATION = 60;
    /** Assumed loaded turret rate (deg/s), well below the rated servo speed. */
    private double turretRate = 300;
    /** Assumed seconds of intake + loading until the queue reads full. */
    private double fillSeconds = 1;

    private static final class Shot {
        double at, waited, range, error, rpmError, speed; boolean ready; String side;
        @Override public String toString() {
            return String.format(Locale.US, "t=%.1f %s range=%.1f in wait=%.2f s aimError=%.1f deg rpmError=%.0f ready=%b",
                    at, side, range, waited, error, rpmError, ready);
        }
    }
    private static final class Replay {
        final List<Shot> shots = new ArrayList<>();
        /** {time, x, y, headingRad, depollinator deployed (0/1)} every loop. */
        final List<double[]> track = new ArrayList<>();
        double seconds, worstTracking;
        boolean finished;
    }

    private long now = 1_000_000_000_000L;
    @After public void reset() { Scheduler.reset(); NamedCommands.reset(); }

    private Replay replay(String name) throws Exception {
        Scheduler.reset(); NamedCommands.reset();
        FakeHardwareMap map = new FakeHardwareMap();
        FakeDigitalChannel full = new FakeDigitalChannel();
        for (String motor : new String[]{"intake_motor","transfer_motor_1","transfer_motor_2","leftfront","rightfront","leftback","rightback","turret_motor"})
            map.register(motor, new FakeMotor(2800, 8, 28));
        map.register("distance_sensor", full);
        map.register("pinpoint", new FakeGoBildaPinpoint());
        for (String servo : new String[]{"gate_servo","turret_servo_1","turret_servo_2","turret_pitch","depollinator"})
            map.register(servo, new FakeServo());
        BioBuzzRobot robot = new BioBuzzRobot(TurretSubsystem.Alliance.RED, AutonomousProfile.FULL_ROBOT, () -> now);
        robot.alliance = TurretSubsystem.Alliance.RED;
        robot.drive = new PedroDrive(map);
        robot.intake = new IntakeSubsystem(map); robot.transfer = new TransferSubsystem(map);
        robot.gate = new GateSubsystem(map, () -> now * 1e-9);
        robot.depollinator = new DepollinatorSubsystem(map, () -> now * 1e-9);
        robot.turret = new TurretSubsystem(map, false, () -> now * 1e-9);
        CompetitionShotPipeline.configureTurret(robot.turret);
        robot.shots = BioBuzzRobot.createShotCoordinator(robot.turret, robot.alliance);
        robot.firing = robot.shots.firing();
        new AutonomousCommands(robot).register();

        AutoFile file = AutoFile.load(AutoSource.directory(new File("../autos")), name);
        Pose[] pose = {file.startPose};
        Path[] path = {null};
        double[] travelled = {0}, length = {0}, speed = {0};
        boolean[] following = {false};
        Map<Path, Double> fractions = new IdentityHashMap<>();
        Follower follower = new Follower(null, null, null) {
            @Override public void follow(Path p) {
                path[0] = p; travelled[0] = 0; speed[0] = 0; length[0] = 0; following[0] = true;
                Pose last = p.getSegments().get(0).get(0);
                for (int i = 1; i <= 100; i++) {
                    Pose next = p.getSegments().get(0).get(i / 100.0);
                    length[0] += Math.hypot(next.x() - last.x(), next.y() - last.y()); last = next;
                }
            }
            @Override public boolean following() { return following[0]; }
            @Override public Pose pose() { return pose[0]; }
            @Override public void hold(Pose p) { following[0] = false; }
            @Override public void stop() { following[0] = false; }
            @Override public int pathIndex() { return 0; }
            @Override public double curveCompletion() { return length[0] == 0 ? 1 : travelled[0] / length[0]; }
        };
        AutoContext context = new AutoContext() {
            @Override public Follower follower() { return follower; }
            @Override public Object drive() { return robot.drive; }
            @Override public Pose alliance(Pose p) { return p; }
            @Override public long nanoTime() { return now; }
            @Override public Path atSpeed(Path p, double fraction) { fractions.put(p, fraction); return p; }
            @Override public Command step(String id, Command body) { return robot.step(id, body); }
        };

        // INIT: home at yaw zero.
        robot.turret.homeTurretAndZeroEncoder(now * 1e-9);
        for (int i = 0; i < 110; i++) { now += (long) (DT * 1e9); map.updateAll(DT); robot.turret.update(now * 1e-9); robot.turret.applyYawCommand(now * 1e-9); }
        assertTrue(robot.turret.getHomingStatus(), robot.turret.isHomed());

        Command routine = AutoBuilder.build(file, context);
        long started = now; robot.started = now; robot.hasStarted = robot.running = true;
        Scheduler.schedule(routine);
        Replay result = new Replay();
        double yaw = 0, loadingFor = 0, requestedAt = Double.NaN;
        boolean wasFeeding = false;
        MotionSample previous = null;
        while (Scheduler.isScheduled(routine) && (now - started) * 1e-9 < 45) {
            now += (long) (DT * 1e9); double t = now * 1e-9;
            if (following[0]) {
                double limit = SPEED * fractions.getOrDefault(path[0], 1.0);
                speed[0] = Math.min(Math.min(limit, speed[0] + ACCELERATION * DT),
                        Math.max(2, Math.sqrt(2 * ACCELERATION * Math.max(0, length[0] - travelled[0]))));
                travelled[0] += speed[0] * DT;
                if (travelled[0] >= length[0]) { pose[0] = path[0].endPose(); following[0] = false; }
                else pose[0] = path[0].getSegments().get(0).get(travelled[0] / length[0]);
            } else speed[0] = 0;
            double x = pose[0].x() * .0254, y = pose[0].y() * .0254, h = pose[0].heading();
            MotionSample sample = ControllerFixtures.pose(t, x, y, h,
                    previous == null ? 0 : (x - previous.x) / DT, previous == null ? 0 : (y - previous.y) / DT,
                    previous == null ? 0 : RobotMath.wrap(h - previous.heading) / DT).withReference(1);
            previous = sample;
            double step = turretRate * DT;
            yaw += Math.max(-step, Math.min(step, robot.turret.getTargetYawDegrees() - yaw));
            map.get(FakeMotor.class, "intake_motor").setEncoderMeasuringAnotherMechanism(
                    yaw * TurretSubsystem.TURRET_TICKS_PER_DEGREE * TurretSubsystem.ENCODER_DIRECTION_SIGN, 0);
            loadingFor = robot.transfer.isFeeding() ? 0 : robot.transfer.isLoading() ? loadingFor + DT : loadingFor;
            full.setSimulatedInputState(loadingFor >= fillSeconds);
            map.updateAll(DT); robot.turret.update(t); robot.transfer.readSensors(t);
            Scheduler.execute();
            robot.outputs.apply(t, sample, robot.turret, robot.shots, robot.firing, robot.gate, robot.transfer, robot.intake);

            TurretSubsystem.HiveSide side = robot.turret.getActiveHiveSide();
            GoalTarget target = TeleOpFieldReference.target(robot.alliance, side);
            double error = Math.abs(ShotReadiness.pointingErrorDegrees(
                    Math.toDegrees(TeleOpFieldReference.yawRadians(sample, target, ShootingConfiguration.MOUNT)), yaw));
            if (robot.outputs.feedRequested() && Double.isNaN(requestedAt)) requestedAt = t;
            boolean feeding = robot.transfer.isFeeding();
            if (feeding && !wasFeeding) {
                Shot shot = new Shot();
                shot.at = t - started * 1e-9; shot.waited = t - requestedAt; shot.side = side.name(); shot.error = error;
                shot.range = TeleOpFieldReference.pivotRangeMeters(sample, target.x, target.y, ShootingConfiguration.MOUNT) / .0254;
                shot.rpmError = robot.turret.getShooterCurrentRpm() - robot.turret.getTargetShooterRpm();
                shot.ready = !robot.outputs.manualFeed();
                result.shots.add(shot);
            }
            if (feeding) result.worstTracking = Math.max(result.worstTracking, error);
            if (!robot.outputs.feedRequested()) requestedAt = Double.NaN;
            wasFeeding = feeding;
            result.track.add(new double[]{t - started * 1e-9, pose[0].x(), pose[0].y(), h, robot.depollinator.isDeployedCommanded() ? 1 : 0});
        }
        result.finished = !Scheduler.isScheduled(routine);
        result.seconds = (now - started) * 1e-9;
        return result;
    }

    private Replay spill() throws Exception { return run("red-3-tip-spill"); }
    private Replay run(String name) throws Exception {
        Replay run = replay(name);
        System.out.printf(Locale.US, "REPLAY " + name + " turret %.0f deg/s, fill %.1f s: %.1f s, worst aim error while feeding %.1f deg%n",
                turretRate, fillSeconds, run.seconds, run.worstTracking);
        for (Shot shot : run.shots) System.out.println("REPLAY   " + shot);
        assertTrue("finished", run.finished);
        return run;
    }
    private static void assertAimed(Replay run) {
        assertEquals("volleys fed", 5, run.shots.size());
        for (Shot shot : run.shots) {
            assertTrue("fed READY, not on timeout: " + shot, shot.ready);
            assertTrue("aimed: " + shot, shot.error <= ShotReadiness.YAW_TOLERANCE_DEG);
            assertTrue("inside the team-measured 24-60 in rows: " + shot, shot.range >= 24 && shot.range <= 60);
        }
    }
    @Test public void spillRoutineAimsEveryVolleyInsideTheMeasuredTable() throws Exception {
        Replay run = spill();
        assertAimed(run);
        assertTrue(run.seconds < PedroConfiguration.MAX_AUTONOMOUS_SECONDS);
    }
    @Test public void spillRoutineStillAimsWithASlowTurret() throws Exception {
        turretRate = 120;
        assertAimed(spill());
    }
    @Test public void spillRoutineFinishesWhenTheQueueNeverReadsFull() throws Exception {
        fillSeconds = 1e9;
        Replay run = spill();
        assertAimed(run);
        assertTrue(run.seconds < PedroConfiguration.MAX_AUTONOMOUS_SECONDS);
    }
    /** The depollinator only works going in straight, and catches if it is raised before the robot has backed out. */
    @Test public void spillRoutineEntersAndLeavesBothFlowersStraightWithTheDepollinatorDown() throws Exception {
        List<double[]> track = spill().track;
        assertStraight(track, 1, -24, Math.PI / 2, 67.1);  // flower 1: back wall, foot face y = 67.1
        assertStraight(track, 0, -24, Math.PI, 67.1);      // flower 0: left wall, foot face x = -67.1
    }
    @Test public void partnerRoutineAimsEveryVolleyInsideTheMeasuredTable() throws Exception {
        Replay normal = run("red-3-tip-partner");
        assertAimed(normal);
        turretRate = 120;
        assertAimed(run("red-3-tip-partner"));
        turretRate = 300; fillSeconds = 1e9;
        Replay neverFull = run("red-3-tip-partner");
        assertTrue("faster than the spill routine when the queue is not confirmed full", neverFull.seconds < spill().seconds - 1);
        assertAimed(neverFull);
        assertTrue(neverFull.seconds < PedroConfiguration.MAX_AUTONOMOUS_SECONDS);
    }
    @Test public void partnerRoutineEntersAndLeavesBothFlowersStraightWithTheDepollinatorDown() throws Exception {
        List<double[]> track = run("red-3-tip-partner").track;
        assertStraight(track, 1, -24, Math.PI / 2, 67.1);
        assertStraight(track, 0, -24, Math.PI, 67.1);
    }
    /** flower 1: along = y, across = x. flower 0: along = -x, across = y. */
    private static void assertStraight(List<double[]> track, int flower, double centre, double heading, double footIn) {
        double deployedReachIn = 357.283 / 25.4, enteredAt = Double.NaN, downSince = Double.NaN;
        int loops = 0;
        for (double[] p : track) {
            double across = flower == 1 ? p[1] : p[2];
            double tipX = p[1] + deployedReachIn * Math.cos(p[3]), tipY = p[2] + deployedReachIn * Math.sin(p[3]);
            double tipAlong = flower == 1 ? tipY : -tipX, tipAcross = flower == 1 ? tipX : tipY;
            if (p[4] == 0) downSince = Double.NaN; else if (Double.isNaN(downSince)) downSince = p[0];
            // Tip within 4 in of the flower's foot, or inside it.
            if (tipAlong < footIn - 4 || Math.abs(tipAcross - centre) > 10) continue;
            loops++;
            String at = String.format(Locale.US, "flower%d t=%.2f x=%.2f y=%.2f heading=%.1f", flower, p[0], p[1], p[2], Math.toDegrees(p[3]));
            assertEquals("centred " + at, centre, across, .1);
            assertEquals("straight " + at, 0, Math.toDegrees(RobotMath.wrap(p[3] - heading)), .5);
            assertEquals("depollinator down " + at, 1, p[4], 0);
            if (Double.isNaN(enteredAt)) {
                enteredAt = p[0];
                assertTrue("depollinator settled before entry " + at, p[0] - downSince >= DepollinatorSubsystem.SETTLE_ESTIMATE_SECONDS);
            }
        }
        assertTrue("reached flower " + flower, loops > 10);
    }
}