package org.firstinspires.ftc.teamcode;

import org.json.JSONArray;
import org.json.JSONObject;
import org.junit.BeforeClass;
import org.junit.Test;
import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.Arrays;
import java.util.HashSet;
import java.util.Set;
import static org.junit.Assert.*;

/**
 * The planner-only model in autos/robot.json (what the Zenith editor's ledger and checks assume) against the Java
 * constants it is taken from, so the preview cannot silently drift from the robot (doc/ZenithParityAudit.md).
 * scripts/validate-autos.cjs separately fails a command that feeds the shooter with no launch model.
 */
public class ZenithPlannerModelTest {
    private static JSONObject robot;

    @BeforeClass public static void load() throws Exception {
        robot = new JSONObject(new String(Files.readAllBytes(new File("../autos/robot.json").toPath()), StandardCharsets.UTF_8));
    }

    private static JSONObject command(String name) throws Exception {
        JSONArray commands = robot.getJSONArray("commands");
        for (int i = 0; i < commands.length(); i++)
            if (commands.getJSONObject(i).getString("name").equals(name)) return commands.getJSONObject(i);
        throw new AssertionError("robot.json has no command " + name);
    }

    @Test public void capacityIsTheQueueTheFullSensorConfirms() throws Exception {
        JSONObject capacity = robot.getJSONObject("capacity");
        assertEquals(TransferSubsystem.QUEUE_CAPACITY_BALLS, capacity.getInt("max"));
        assertEquals("pollen", capacity.getString("elementKind"));
        assertTrue(capacity.getString("provenance").startsWith("FROM JAVA (TransferSubsystem.QUEUE_CAPACITY_BALLS"));
    }

    @Test public void everyTimedFeedLaunchesWhatTheQueueCanHold() throws Exception {
        // A feed runs for time and cannot count balls; the ledger launches up to capacity and the season plugin takes
        // at most what the robot holds (zenith-season-biobuzz onLaunch). A per-step expect.count overrides it.
        for (String name : new String[]{"volley", "shoot", "feedManual"})
            assertEquals(name, TransferSubsystem.QUEUE_CAPACITY_BALLS, command(name).getJSONObject("ledger").getInt("launches"));
    }

    @Test public void commandsThatCannotLaunchAreModelledAsLaunchingNothing() throws Exception {
        // shootPreset: the only preset is UNMEASURED, so ShotCoordinator.updatePreset never authorizes a feed.
        assertFalse(AutonomousShotPresets.DIAGNOSTIC.measured);
        assertEquals(0, command("shootPreset").getJSONObject("ledger").getInt("launches"));
        // gateOpen: gate only, the transfer stays stopped.
        assertEquals(0, command("gateOpen").getJSONObject("ledger").getInt("launches"));
    }

    @Test public void intakeCommandsCarryNoLaunchHint() throws Exception {
        // zenith-core ledger.js launchCount: with a launches hint, a step's expect.count becomes a LAUNCH count, so an
        // `expect: { collectFrom, count }` on an intake step would launch what it collects. Collection is per step.
        for (String name : new String[]{"intakeOn", "intakeReverse", "intakeSet", "intakeRun", "intakeForce",
                "loadOn", "loadUntilFull", "collectPollen"})
            assertFalse(name, command(name).has("ledger"));
    }

    @Test public void noCommandTipsAHive() throws Exception {
        // No BioBuzz mechanism tips a hive; tips come only from launched pollen through the season's tip table.
        JSONArray commands = robot.getJSONArray("commands");
        for (int i = 0; i < commands.length(); i++) {
            JSONObject ledger = commands.getJSONObject(i).optJSONObject("ledger");
            assertTrue(commands.getJSONObject(i).getString("name"), ledger == null || !ledger.has("tip"));
        }
    }

    @Test public void onlyQueueSensorConditionsHaveALedgerReading() throws Exception {
        Set<String> full = new HashSet<>(Arrays.asList("queueFull", "queueSensorHigh"));
        JSONArray conditions = robot.getJSONArray("conditions");
        for (int i = 0; i < conditions.length(); i++) {
            JSONObject condition = conditions.getJSONObject(i);
            String name = condition.getString("name");
            if (full.contains(name)) assertEquals(name, "full", condition.getString("ledger"));
            else assertFalse(name + " reads robot state the ledger does not keep", condition.has("ledger"));
        }
    }

    @Test public void shooterSettleIsTheAutomaticShotStableInterval() throws Exception {
        assertEquals(ShootingConfiguration.READY_STABLE_SECONDS,
                robot.getJSONObject("shooter").getJSONObject("settleS").getDouble("value"), 0);
    }

    @Test public void turretDeadZoneMatchesTheTurretLimits() throws Exception {
        JSONObject shooter = robot.getJSONObject("shooter");
        assertFalse("Zenith's one-interval turretRangeRad cannot hold the gap at the robot's left", shooter.has("turretRangeRad"));
        JSONObject deadZone = shooter.getJSONObject("turretDeadZone");
        // Internal yaw is CCW from the right-facing home; robot bearing = internal + zero offset (TeleOpFieldReference
        // .yawRadians). The excluded band is internal +-180 deg +- ROTATION_DEADZONE_HALF_DEG.
        double centerDeg = 180 + TurretSubsystem.TURRET_ZERO_ROBOT_HEADING_OFFSET_DEG;
        assertEquals(Math.toRadians(centerDeg), deadZone.getDouble("centerRad"), 1e-12);
        assertEquals(Math.toRadians(TurretSubsystem.ROTATION_DEADZONE_HALF_DEG), deadZone.getDouble("halfWidthRad"), 1e-12);
        assertEquals(180 - TurretSubsystem.ROTATION_DEADZONE_HALF_DEG, TurretSubsystem.ROTATION_MAX_ANGLE_DEG, 0);
        assertEquals(-180 + TurretSubsystem.ROTATION_DEADZONE_HALF_DEG, TurretSubsystem.ROTATION_MIN_ANGLE_DEG, 0);
        // Bearings are measured from the turret pivot, as the robot aims (ShootingConfiguration.MOUNT).
        assertEquals(ShootingConfiguration.TURRET_PIVOT_FORWARD_MM / 25.4, deadZone.getDouble("pivotForwardIn"), 1e-9);
        assertEquals(ShootingConfiguration.TURRET_PIVOT_LEFT_MM / 25.4, deadZone.getDouble("pivotLeftIn"), 1e-9);
    }
}
