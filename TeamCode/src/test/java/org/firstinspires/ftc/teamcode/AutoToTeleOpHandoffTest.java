package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.teamcode.opmodes.teleop.MecanumTeleOp;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.horizon36596.simloop.fakehardware.*;
import org.horizon36596.zenith.AutoFile;
import org.horizon36596.zenith.AutoSource;
import org.horizon36596.zenith.ivy.NamedCommands;
import org.junit.*;
import java.io.File;
import java.lang.reflect.Proxy;
import java.nio.file.*;
import java.util.*;
import java.util.stream.Collectors;
import java.util.stream.Stream;
import static org.junit.Assert.*;

/**
 * Every match autonomous on the Driver Station hands its pose to the competition TeleOp of its alliance. The OpModes
 * are discovered from the sources, so a new auto or competition TeleOp is covered without editing this test.
 */
public class AutoToTeleOpHandoffTest {
    private static final Path SOURCES = new File("src/main/java").toPath();

    @Before public void clean() { AutoPoseHandoff.clear(); Scheduler.reset(); NamedCommands.reset(); }
    @After public void reset() { clean(); }

    private static List<Class<?>> teamClasses() throws Exception {
        List<String> names;
        try (Stream<Path> files = Files.walk(SOURCES)) {
            names = files.map(SOURCES::relativize).map(Path::toString).filter(n -> n.endsWith(".java"))
                    .map(n -> n.substring(0, n.length() - 5).replace(File.separatorChar, '.')).sorted()
                    .collect(Collectors.toList());
        }
        List<Class<?>> classes = new ArrayList<>();
        for (String name : names) classes.add(Class.forName(name, false, AutoToTeleOpHandoffTest.class.getClassLoader()));
        return classes;
    }
    /** Everything selectable for a match: enabled and not in the Test group. */
    private static List<Class<?>> matchAutos() throws Exception {
        List<Class<?>> autos = new ArrayList<>();
        for (Class<?> c : teamClasses()) {
            Autonomous entry = c.getAnnotation(Autonomous.class);
            if (entry != null && !c.isAnnotationPresent(Disabled.class) && !entry.group().equals("Test")) autos.add(c);
        }
        return autos;
    }
    private static Map<TurretSubsystem.Alliance, MecanumTeleOp> competitionTeleOps() throws Exception {
        Map<TurretSubsystem.Alliance, MecanumTeleOp> teleOps = new EnumMap<>(TurretSubsystem.Alliance.class);
        for (Class<?> c : teamClasses()) {
            TeleOp entry = c.getAnnotation(TeleOp.class);
            if (entry == null || !entry.group().equals("Competition")) continue;
            assertTrue(c + " must use MecanumTeleOp, which applies the handoff", MecanumTeleOp.class.isAssignableFrom(c));
            MecanumTeleOp teleOp = (MecanumTeleOp) c.getDeclaredConstructor().newInstance();
            assertNull("one competition TeleOp per alliance", teleOps.put(teleOp.getAlliance(), teleOp));
        }
        return teleOps;
    }
    private static FakeHardwareMap fullRobot() {
        FakeHardwareMap map = new FakeHardwareMap();
        for (String name : new String[]{"leftfront", "rightfront", "leftback", "rightback", "intake_motor",
                "transfer_motor_1", "transfer_motor_2", "turret_motor"}) map.register(name, new FakeMotor(2800, 8, 28));
        for (String name : new String[]{"turret_servo_1", "turret_servo_2", "turret_pitch", "depollinator", "gate_servo",
                RobotStatusLights.HW_INTAKE, RobotStatusLights.HW_SHOOTER, RobotStatusLights.HW_STATUS})
            map.register(name, new FakeServo());
        map.register("distance_sensor", new FakeDigitalChannel());
        map.register("turret_encoder", new FakeExternalEncoder(6000, TurretSubsystem.TURRET_TICKS_PER_REV));
        map.register(LinearSlideSubsystem.HW_SLIDE_SERVO, new FakeCRServo());
        map.register(LinearSlideSubsystem.HW_SLIDE_ENCODER, new FakeAnalogInput());
        map.register("pinpoint", new FakeGoBildaPinpoint());
        return map;
    }

    @Test public void everyMatchAutoHandsItsPoseToItsAlliancesTeleOp() throws Exception {
        Map<TurretSubsystem.Alliance, MecanumTeleOp> teleOps = competitionTeleOps();
        assertEquals(EnumSet.allOf(TurretSubsystem.Alliance.class), teleOps.keySet());
        List<Class<?>> autos = matchAutos();
        assertFalse("no match autos found", autos.isEmpty());
        for (Class<?> type : autos) {
            clean();
            String name = type.getAnnotation(Autonomous.class).name();
            assertTrue(name + " must run through BioBuzzAutoFromFile", BioBuzzAutoFromFile.class.isAssignableFrom(type));
            BioBuzzAutoFromFile auto = (BioBuzzAutoFromFile) type.getDeclaredConstructor().newInstance();
            FakeHardwareMap map = fullRobot();
            auto.hardwareMap = map;
            auto.telemetry = (Telemetry) Proxy.newProxyInstance(getClass().getClassLoader(),
                    new Class<?>[]{Telemetry.class}, (p, m, a) -> m.getReturnType() == boolean.class ? false : null);
            auto.setAutoSource(AutoSource.directory(new File("../autos")));
            auto.initialize();
            assertTrue(name, auto.robot() instanceof BioBuzzRobot);
            BioBuzzRobot robot = (BioBuzzRobot) auto.robot();
            TurretSubsystem.Alliance alliance = name.startsWith("Blue")
                    ? TurretSubsystem.Alliance.BLUE : TurretSubsystem.Alliance.RED;
            assertEquals(name, alliance.name(), robot.runningAlliance());

            // INIT until the authored start pose is written and confirmed, then START and one loop.
            map.get(FakeGoBildaPinpoint.class, "pinpoint").update(1);
            long limit = System.nanoTime() + 5_000_000_000L;
            while (!robot.drive.ready(robot.now()) && System.nanoTime() < limit) auto.initialize_loop();
            auto.startRoutine();
            auto.run();

            AutoFile file = auto.spec();
            double mirror = file.alliance.equals(alliance.name()) ? 1 : -1;
            TurretSubsystem.Alliance teleOpAlliance = teleOps.get(alliance).getAlliance();
            double now = System.nanoTime() * 1e-9;
            AutoPoseHandoff.Pending pending = AutoPoseHandoff.take(teleOpAlliance, now);
            assertTrue(name + ": " + pending.status(), pending.pending());
            pending.poll(now, true);
            Pose2D applied = pending.poll(now + AutoPoseHandoff.PINPOINT_SETTLE_SECONDS + .01, true);
            assertNotNull(name, applied);
            assertEquals(name, mirror * file.startPose.x(), applied.getX(DistanceUnit.INCH), .1);
            assertEquals(name, mirror * file.startPose.y(), applied.getY(DistanceUnit.INCH), .1);
            double heading = file.startPose.heading() + (mirror < 0 ? Math.PI : 0);
            assertEquals(name, 0, RobotMath.wrap(applied.getHeading(AngleUnit.RADIANS) - heading), .01);
            auto.reset();
        }
    }
}
