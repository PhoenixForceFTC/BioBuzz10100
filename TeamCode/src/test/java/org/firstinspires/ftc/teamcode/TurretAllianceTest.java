package org.firstinspires.ftc.teamcode;

import org.junit.Test;

import java.util.Collections;

import static org.junit.Assert.*;

public class TurretAllianceTest {
    @Test public void everyGoalTagMapsOnlyToItsOwnAllianceAndSide() {
        for (int id = 30; id <= 45; id++) {
            boolean red = id <= 37;
            TurretSubsystem.Alliance alliance = red
                    ? TurretSubsystem.Alliance.RED : TurretSubsystem.Alliance.BLUE;
            TurretSubsystem.Alliance opponent = red
                    ? TurretSubsystem.Alliance.BLUE : TurretSubsystem.Alliance.RED;
            TurretSubsystem.HiveSide side = id <= 33 || id >= 42
                    ? TurretSubsystem.HiveSide.FAR : TurretSubsystem.HiveSide.AUDIENCE;
            assertEquals("Tag " + id, side, TurretSubsystem.getHiveSideForTag(alliance, id));
            assertNull("Opponent tag " + id, TurretSubsystem.getHiveSideForTag(opponent, id));
        }
    }

    @Test public void unrelatedTagsAndMissingAllianceAreRejected() {
        for (TurretSubsystem.Alliance alliance : TurretSubsystem.Alliance.values()) {
            for (int id : new int[] {-1, 0, 20, 29, 46, 100}) {
                assertNull(TurretSubsystem.getHiveSideForTag(alliance, id));
            }
        }
        assertNull(TurretSubsystem.getHiveSideForTag(null, 30));
        assertNull(TurretSubsystem.selectAllianceFiducial(TurretSubsystem.Alliance.RED, null));
        assertNull(TurretSubsystem.selectAllianceFiducial(
                TurretSubsystem.Alliance.BLUE, Collections.emptyList()));
    }

    @Test public void gateHomeIsCenteredAndOpenTravelIsOneHundredDegrees() {
        // Axon MINI+ (2026-12-13): 355 degrees over 500-2500 us, replacing the goBILDA's 300-degree span.
        assertEquals(355.0, GateSubsystem.SERVO_TRAVEL_DEG, 0);
        assertEquals(500, GateSubsystem.MIN_PULSE_US);
        assertEquals(2500, GateSubsystem.MAX_PULSE_US);
        // Closed stays at the servo's electrical center; the gate swings 100 degrees.
        assertEquals(0.5, GateSubsystem.CLOSED_POSITION, 1e-12);
        assertEquals(-100.0, GateSubsystem.OPEN_ANGLE_DEG - GateSubsystem.CLOSED_ANGLE_DEG, 1e-9);
        assertEquals(0.5 - 100.0 / 355.0, GateSubsystem.OPEN_POSITION, 1e-12);
        // 100 degrees is 0.2817 of the Axon span, not the goBILDA's 0.3000.
        assertEquals(100.0 / 355.0, GateSubsystem.CLOSED_POSITION - GateSubsystem.OPEN_POSITION, 1e-12);
        // Opening still increases PWM (clockwise with REVERSE); the travel change must not flip direction.
        assertTrue(GateSubsystem.OPEN_POSITION < GateSubsystem.CLOSED_POSITION);
        // 6 V injector rating: 0.090 s/60 degrees at 6.0 V, so 100 degrees takes 0.15 s.
        assertEquals(0.15, GateSubsystem.RATED_OPEN_TRAVEL_SECONDS, 1e-9);
        // The command-to-feed delay uses that rated 6 V 100-degree travel plus a 0.10 s pause
        // after the gate is open before the transfer runs.
        assertEquals(0.10, GateSubsystem.EXTRA_FEED_PAUSE_AFTER_OPEN_SECONDS, 1e-9);
        assertEquals(GateSubsystem.RATED_OPEN_TRAVEL_SECONDS
                        + GateSubsystem.EXTRA_FEED_PAUSE_AFTER_OPEN_SECONDS,
                GateSubsystem.FEED_DELAY_AFTER_OPEN_COMMAND_SECONDS, 1e-9);
        assertEquals(0.25, GateSubsystem.FEED_DELAY_AFTER_OPEN_COMMAND_SECONDS, 1e-9);
        assertEquals(GateSubsystem.FEED_DELAY_AFTER_OPEN_COMMAND_SECONDS,
                ShootingConfiguration.GATE_TO_FEED_DELAY_SECONDS, 1e-9);
        assertEquals(com.qualcomm.robotcore.hardware.Servo.Direction.REVERSE, GateSubsystem.SERVO_DIRECTION);
        // Logical angles are pre-REVERSE (177.5 -> 77.5); the physical shaft swings 177.5 -> 277.5 deg CW.
        assertEquals(177.5, GateSubsystem.CLOSED_ANGLE_DEG, 1e-9);
        assertEquals(77.5, GateSubsystem.OPEN_ANGLE_DEG, 1e-9);
        assertEquals(177.5, GateSubsystem.CLOSED_PHYSICAL_ANGLE_DEG, 1e-9);
        assertEquals(277.5, GateSubsystem.OPEN_PHYSICAL_ANGLE_DEG, 1e-9);
        assertEquals(1.0 - GateSubsystem.OPEN_POSITION, GateSubsystem.OPEN_PHYSICAL_POSITION, 1e-12);
        assertEquals(0.7816901408, GateSubsystem.OPEN_PHYSICAL_POSITION, 1e-9);
        assertEquals(100.0, GateSubsystem.OPEN_PHYSICAL_ANGLE_DEG - GateSubsystem.CLOSED_PHYSICAL_ANGLE_DEG, 1e-9);
    }

    @Test public void depollinatorDeploysClockwiseFromThirtyDegreeUpPosition() {
        assertEquals(30.0 / 355.0, DepollinatorSubsystem.HOME_ANGLE_DEG / DepollinatorSubsystem.SERVO_TRAVEL_DEG, 1e-9);
        assertEquals(120.0, DepollinatorSubsystem.DEPLOYED_ANGLE_DEG - DepollinatorSubsystem.HOME_ANGLE_DEG, 1e-9);
        assertEquals(150.0 / 355.0, DepollinatorSubsystem.DEPLOYED_ANGLE_DEG / DepollinatorSubsystem.SERVO_TRAVEL_DEG, 1e-9);
        assertEquals(com.qualcomm.robotcore.hardware.Servo.Direction.FORWARD, DepollinatorSubsystem.SERVO_DIRECTION);
    }
}
