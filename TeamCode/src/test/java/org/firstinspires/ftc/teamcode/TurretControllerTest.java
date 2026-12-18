package org.firstinspires.ftc.teamcode;

import org.junit.Test;
import static org.junit.Assert.*;

public class TurretControllerTest {
    @Test public void competitionReleaseDiscardsQueuedTravelAndDoesNotChaseEncoderNoise() {
        TurretControl c = new TurretControl();
        c.setEncoderCorrectionEnabled(true);
        double target = c.competitionManualYawTarget(0, 0, 1, .1, false);
        assertTrue(target < -30);
        assertEquals(-12, c.competitionManualYawTarget(target, -12, 0, .02, false), 0);
        for (int i = 0; i < 100; i++)
            assertEquals(-12, c.competitionManualYawTarget(-12, -12 + i % 3, 0, .02, false), 0);
        c.competitionManualYawTarget(80, -12, 0, .02, true);
        assertEquals(45, c.competitionManualYawTarget(80, 45, 0, .02, false), 0);
        c.competitionManualYawTarget(80, 45, 0, .02, true);
        double resumed = c.competitionManualYawTarget(80, 45, 1, .02, false);
        assertTrue(resumed < 45 && resumed > 45 - TurretControl.MAX_YAW_DEG_PER_SECOND * .02);
    }
    @Test public void competitionSteadySpeedIsLinearRatedAndSmoothedAcrossLoopRates() {
        for (double stick : new double[] { -.5, .5, 1 }) {
            TurretControl a = new TurretControl(), b = new TurretControl();
            double x = 0, y = 0, previous = 0;
            for (int i = 0; i < 10; i++) {
                previous = x;
                x = a.competitionManualYawTarget(x, 0, stick, .02, false);
                y = b.competitionManualYawTarget(y, 0, stick, .01, false);
                y = b.competitionManualYawTarget(y, 0, stick, .01, false);
                assertEquals(x, y, 1e-9);
                assertTrue(Math.abs(x - previous) <= TurretControl.MAX_YAW_DEG_PER_SECOND * .02);
                if (i == 0) assertTrue(Math.abs(x) < Math.abs(stick) * TurretControl.MAX_YAW_DEG_PER_SECOND * .02);
            }
            assertEquals(-stick * TurretControl.MAX_YAW_DEG_PER_SECOND, (x - previous) / .02, .001);
        }
    }
    @Test public void defaultServoHoldNeverBacktracksForEncoderErrorAfterRelease() {
        TurretControl c = new TurretControl();
        assertFalse(c.isEncoderCorrectionEnabled());
        c.updateYawCommand(0, 0, 0, 0, true, 0);
        double target = c.manualYawTarget(0, 1, .02, false);
        for (int i = 1; i <= 1000; i++) {
            double measured = target + (i % 2 == 0 ? 20 : -20);
            double command = c.updateYawCommand(i * .02, target, measured, 0, true, 0);
            if (i > 5) assertEquals(target, command, 0);
            assertEquals(target, c.manualYawTarget(target, 0, .02, false), 0);
            assertFalse(c.hasAppliedEncoderCorrection());
        }
    }
    @Test public void reportedMountingReversesServoMappingAndKeepsBoundsOrdered() {
        TurretControl c = new TurretControl();
        double rightYaw = c.manualYawTarget(0, 1, .02, false);
        double leftYaw = c.manualYawTarget(0, -1, .02, false);
        assertTrue(rightYaw < 0);
        assertTrue(leftYaw > 0);
        assertTrue(TurretSubsystem.angleDegreesToRotationServoPos(rightYaw) > .5);
        assertTrue(TurretSubsystem.angleDegreesToRotationServoPos(leftYaw) < .5);
        assertEquals(.5, TurretSubsystem.clampRotationServoPosition(.5), 0);
        assertTrue(TurretSubsystem.clampRotationServoPosition(0) > 0);
        assertTrue(TurretSubsystem.clampRotationServoPosition(1) < 1);
    }

    @Test public void encoderNoiseAndErrorsInsideMarginNeverChangeTheCommand() {
        TurretControl c = new TurretControl();
        c.setEncoderCorrectionEnabled(true);
        for (int i = 0; i < 1000; i++) {
            double measured = 90 + (i % 2 == 0 ? 3 : -3);
            double command = c.updateYawCommand(i * .02, 90, measured, 0, true, 0);
            if (i > 5) assertEquals(90, command, 0);
            assertFalse(c.hasAppliedEncoderCorrection());
        }
    }
    @Test public void smallOdometryTargetNoiseDoesNotPreventQualifiedCorrection() {
        TurretControl c = new TurretControl(); c.setEncoderCorrectionEnabled(true);
        for (int i = 0; i <= 15; i++) c.updateYawCommand(i * .02, 90 + i * .01, 84, 0, true, 0);
        assertTrue(c.isEncoderCorrectionActive());
        assertTrue(c.getEncoderCorrectionDegrees() >= 6);
    }
    @Test public void correctionHasThreeDegreeEntryAndOnePointFiveDegreeExitHysteresis() {
        TurretControl c = new TurretControl(); c.setEncoderCorrectionEnabled(true);
        c.updateYawCommand(0, 90, 87, 0, true, 0);
        c.updateYawCommand(.3, 90, 87, 0, true, 0);
        assertFalse(c.isEncoderCorrectionActive()); // Exactly 3 deg does not start correction.
        c.updateYawCommand(.4, 90, 86, 0, true, 0);
        c.updateYawCommand(.66, 90, 86, 0, true, 0);
        assertTrue(c.isEncoderCorrectionActive()); assertEquals(4, c.getEncoderCorrectionDegrees(), 0);
        c.updateYawCommand(.7, 90, 88, 0, true, 0);
        c.updateYawCommand(.96, 90, 88, 0, true, 0);
        assertTrue(c.isEncoderCorrectionActive()); assertEquals(6, c.getEncoderCorrectionDegrees(), 0);
        c.updateYawCommand(.97, 90, 88.5, 0, true, 0);
        assertTrue(c.isEncoderCorrectionActive()); // Exactly 1.5 deg retains correction.
        c.updateYawCommand(.98, 90, 88.6, 0, true, 0);
        assertFalse(c.isEncoderCorrectionActive());
        for (int i = 0; i < 100; i++) {
            c.updateYawCommand(1 + i * .02, 90, 88 + (i % 2) * .5, 0, true, 0);
            assertEquals(6, c.getEncoderCorrectionDegrees(), 0);
            assertFalse(c.isEncoderCorrectionActive());
        }
        c.updateYawCommand(4, 90, 86, 0, true, 0);
        c.updateYawCommand(4.26, 90, 86, 0, true, 0);
        assertTrue(c.isEncoderCorrectionActive());
        c.updateYawCommand(5, 40, 40, 0, true, 0);
        assertFalse(c.isEncoderCorrectionActive()); assertEquals(0, c.getEncoderCorrectionDegrees(), 0);
    }
    @Test public void motionErrorReversalAndUnhomedStatePreventCorrection() {
        TurretControl c = new TurretControl();
        c.setEncoderCorrectionEnabled(true);
        c.updateYawCommand(0, 90, 84, 0, true, 0);
        c.updateYawCommand(.3, 90, 84, 10, true, 0);
        c.updateYawCommand(.6, 90, 84, 0, true, 0);
        c.updateYawCommand(.8, 90, 96, 0, true, 0);
        c.updateYawCommand(1, 90, 96, 0, true, 0);
        assertFalse(c.hasAppliedEncoderCorrection());
        c.updateYawCommand(1.1, 90, 96, 0, true, 0);
        assertEquals(-6, c.getEncoderCorrectionDegrees(), 0);
        c.reset();
        for (int i = 0; i < 100; i++) c.updateYawCommand(i * .02, 90, 0, 0, false, 0);
        assertFalse(c.hasAppliedEncoderCorrection());
    }
    @Test public void encoderAdjustmentIsBoundedByCorrectionAndMechanicalLimits() {
        for (double target : new double[] { TurretSubsystem.ROTATION_MIN_ANGLE_DEG, -90, 90,
                TurretSubsystem.ROTATION_MAX_ANGLE_DEG }) {
            TurretControl c = new TurretControl();
            c.setEncoderCorrectionEnabled(true);
            double measured = target - Math.copySign(100, target);
            c.updateYawCommand(0, target, measured, 0, true, 0);
            c.updateYawCommand(.3, target, measured, 0, true, 0);
            assertTrue(c.hasAppliedEncoderCorrection());
            assertTrue(Math.abs(c.getEncoderCorrectionDegrees()) <= 25);
            // Persistent stall/error must never accumulate beyond either bound.
            for (int i = 1; i <= 100; i++) {
                double command = c.updateYawCommand(.3 + i * .3, target, measured, 0, true, 0);
                assertTrue(Math.abs(c.getEncoderCorrectionDegrees()) <= 25);
                assertTrue(command >= TurretSubsystem.ROTATION_MIN_ANGLE_DEG
                        && command <= TurretSubsystem.ROTATION_MAX_ANGLE_DEG);
            }
        }
    }
    @Test public void commandEdgesAreOnlyLightlySmoothedThenHoldExactly() {
        for (int hz : new int[] { 50, 100 }) {
            TurretControl c = new TurretControl();
            c.updateYawCommand(0, 0, 0);
            double first = c.updateYawCommand(1.0 / hz, 90, 0);
            assertTrue(first > 90 * .85);
            assertTrue(first < 90);
            for (int i = 2; i <= hz; i++) c.updateYawCommand(i / (double) hz, 90, 0);
            // No feedback correction or continuing command changes during a prolonged hold.
            for (int i = hz + 1; i <= hz * 20; i++) {
                assertEquals(90, c.updateYawCommand(i / (double) hz, 90, 0), 0);
            }
            assertTrue(c.updateYawCommand(20 + 1.0 / hz, -90, 0) < -65);
        }
    }
    @Test public void smoothingIsIndependentOfLoopFrequencyAndStaysInsideTravelLimits() {
        TurretControl a = new TurretControl(), b = new TurretControl();
        a.updateYawCommand(0, 0, 0); b.updateYawCommand(0, 0, 0);
        b.updateYawCommand(.01, 90, 0);
        assertEquals(a.updateYawCommand(.02, 90, 0), b.updateYawCommand(.02, 90, 0), 1e-8);
        for (int i = 2; i <= 100; i++) {
            double command = a.updateYawCommand(i * .02, 1000, 0);
            assertTrue(command >= TurretSubsystem.ROTATION_MIN_ANGLE_DEG
                    && command <= TurretSubsystem.ROTATION_MAX_ANGLE_DEG);
        }
        assertEquals(TurretSubsystem.ROTATION_MAX_ANGLE_DEG, a.updateYawCommand(3, 1000, 0), 0);
        for (int i = 1; i <= 100; i++) a.updateYawCommand(3 + i * .02, -1000, 0);
        assertEquals(TurretSubsystem.ROTATION_MIN_ANGLE_DEG, a.updateYawCommand(6, -1000, 0), 0);
        a.reset();
        assertEquals(0, a.updateYawCommand(7, 0, 0), 0);
    }
    @Test public void manualAndAutomaticReleaseHoldTheServoTarget() {
        TurretControl c = new TurretControl();
        double target = c.manualYawTarget(0, 1, .1, false);
        assertEquals(-TurretControl.MAX_YAW_DEG_PER_SECOND * .1, target, 1e-8);
        assertEquals(target, c.manualYawTarget(target, 0, .02, false), 0);
        assertEquals(target, c.manualYawTarget(target, .04, .02, false), 0);
        assertEquals(80, c.manualYawTarget(80, 1, .02, true), 0);
        assertEquals(80, c.manualYawTarget(80, 0, .02, false), 0);
        assertEquals(80 - TurretControl.manualDelta(.5, .02),
                c.manualYawTarget(80, .5, .02, false), 1e-8);
    }
    @Test public void manualSpeedAndHoodEstimateKeepTheRatedServoSpeed() {
        for (int hz : new int[] { 50, 100 }) {
            TurretControl c = new TurretControl();
            c.updateYawCommand(0, 0, 15);
            double yaw = 0;
            for (int i = 1; i <= hz; i++) {
                yaw += TurretControl.manualDelta(.5, 1.0 / hz);
                c.updateYawCommand(i / (double) hz, 0, 15);
            }
            assertEquals(30 / .115 / TurretSubsystem.ROTATION_GEAR_RATIO, yaw, 1e-8);
            assertEquals(0, c.hoodError(15), 0);
        }
        TurretControl c = new TurretControl();
        c.updateYawCommand(0, 0, 15);
        c.updateYawCommand(.03, 0, 15);
        assertEquals(15 - (60 / .115 / 2) * .03, c.hoodError(15), 1e-8);
    }
    @Test public void zeroIsCapturedOnlyAfterTravelAndStableWindowEvenIfStartIsEarly() {
        TurretHomingController h = new TurretHomingController(1, .3, 4, .2);
        h.start(0); h.update(.1, 5000, 80); assertFalse(h.ready());
        h.update(.8, 3000, 48); assertFalse(h.ready());
        h.update(1.01, 100, 1); h.update(1.2, 50, .5); assertFalse(h.ready());
        h.update(1.4, 10, .1); h.update(1.71, 11, .11);
        assertTrue(h.ready()); assertEquals(11, h.zeroTicks());
        h.update(2, 1000, 10); assertEquals(11, h.zeroTicks());
    }
    @Test public void delayedMovementResetsStableWindowAndRehomeInvalidates() {
        TurretHomingController h = new TurretHomingController(1, .3, 4, .2);
        h.start(0); h.update(1, 500, 8); h.update(1.25, 300, 5); h.update(1.5, 20, .2);
        assertFalse(h.ready()); h.update(1.81, 20, .2); assertTrue(h.ready());
        h.start(2); assertFalse(h.ready()); h.update(3, 40, .4); h.update(3.31, 40, .4);
        assertTrue(h.ready()); assertEquals(40, h.zeroTicks()); h.invalidate(); assertFalse(h.ready());
    }
    @Test public void unstableEncoderTimesOutAndStationaryStallIsOnlyAnEstimate() {
        TurretHomingController h = new TurretHomingController(1, .3, 2, .2); h.start(0);
        for (double t = 0; t < 2.2; t += .1) h.update(t, (int)(t * 1000), t * 20);
        assertEquals(TurretHomingController.State.FAULT, h.state()); assertTrue(h.reason().contains("timeout"));
        h.start(3); h.update(4, 8000, 130); h.update(4.31, 8000, 130);
        assertTrue(h.ready()); assertTrue(h.reason().contains("no absolute"));
    }
    @Test public void robotHeadingConventionCoversTheFullCircleWithNoExcludedBand() {
        assertEquals(90, TurretControl.yawToRobotHeadingDegrees(0), 1e-8);
        assertEquals(0, TurretControl.yawToRobotHeadingDegrees(90), 1e-8);
        assertEquals(180, TurretControl.yawToRobotHeadingDegrees(-90), 1e-8);
        assertEquals(270, TurretControl.yawToRobotHeadingDegrees(180), 1e-8);
        assertEquals(275, TurretControl.yawToRobotHeadingDegrees(175), 1e-8);
        assertEquals(265, TurretControl.yawToRobotHeadingDegrees(-175), 1e-8);
        // The 388.8-degree travel makes every heading reachable; 270 deg uses the -180 branch.
        assertEquals(-180, TurretControl.robotHeadingToYawDegrees(270), 1e-8);
        for (int heading = 0; heading < 360; heading++) {
            double yaw = TurretControl.robotHeadingToYawDegrees(heading);
            assertEquals(heading, TurretControl.yawToRobotHeadingDegrees(yaw), 1e-8);
            assertTrue(Math.abs(yaw) <= TurretSubsystem.ROTATION_MAX_ANGLE_DEG);
        }
        assertEquals(2, TurretControl.robotHeadingToYawDegrees(359)
                - TurretControl.robotHeadingToYawDegrees(1), 1e-8);
    }
    /** Home direction is set once in TurretSubsystem; heading telemetry and the shooter mount both read it. */
    @Test public void rightFacingHomeIsOneOffsetSharedByHeadingsAndShooterMount() {
        assertEquals(90, TurretSubsystem.ROTATION_HOME_ROBOT_HEADING_DEG, 0);
        assertEquals(TurretSubsystem.ROTATION_HOME_ROBOT_HEADING_DEG,
                TurretControl.yawToRobotHeadingDegrees(TurretSubsystem.ROTATION_HOME_ANGLE_DEG), 1e-8);
        // CCW mount offset and CW robot heading describe the same direction.
        assertEquals(0, TurretSubsystem.normalizeAngleDegrees(TurretSubsystem.TURRET_ZERO_ROBOT_HEADING_OFFSET_DEG
                + TurretSubsystem.ROTATION_HOME_ROBOT_HEADING_DEG), 1e-8);
        assertEquals(-Math.PI / 2, ShootingConfiguration.MOUNT.zeroYaw, 1e-12);
    }
    @Test public void hoodDownIncreasesPwmAwayFromUpperStopAndUpReturnsHome() {
        assertEquals(15, TurretSubsystem.hoodTravelToLaunchAngleDegrees(0), 0);
        assertEquals(0, TurretSubsystem.hoodTravelToLaunchAngleDegrees(15), 0);
        assertEquals(-15, TurretSubsystem.hoodTravelToLaunchAngleDegrees(30), 0);
        assertEquals(.5 + 42.0 / 355, TurretSubsystem.pitchDegreesToServoPos(0), 1e-9);
        assertEquals(.5 + 72.0 / 355, TurretSubsystem.pitchDegreesToServoPos(15), 1e-9);
        assertEquals(.5 + 102.0 / 355, TurretSubsystem.pitchDegreesToServoPos(30), 1e-9);
        assertEquals(TurretSubsystem.pitchDegreesToServoPos(30), TurretSubsystem.pitchDegreesToServoPos(50), 0);
        assertEquals(TurretSubsystem.PITCH_HOME_SERVO_POS, TurretSubsystem.pitchDegreesToServoPos(-10), 1e-9);
        double home = TurretSubsystem.pitchDegreesToServoPos(0);
        double firstDown = TurretSubsystem.pitchDegreesToServoPos(.5);
        assertTrue(firstDown > home);
        assertTrue(TurretSubsystem.pitchDegreesToServoPos(1) > firstDown);
        assertEquals(home, TurretSubsystem.clampPitchServoPosition(0), 0);
        assertEquals(home, TurretSubsystem.clampPitchServoPosition(.49), 0);
        assertEquals(firstDown, TurretSubsystem.clampPitchServoPosition(firstDown), 0);
        assertEquals(TurretSubsystem.pitchDegreesToServoPos(30), TurretSubsystem.clampPitchServoPosition(1), 0);
    }
    @Test public void cameraBearingWrapsIntoShooterYawFrame() {
        assertEquals(0, ShootingConfiguration.MOUNT.cameraYaw, 0);
        assertTrue(ShootingConfiguration.MOUNT.measured);
        assertEquals(-90, ShotCoordinator.visualTrackingYawDegrees(90, 0, 180), 1e-8);
        assertEquals(90, ShotCoordinator.visualTrackingYawDegrees(-90, 0, 180), 1e-8);
        assertEquals(-100, ShotCoordinator.visualTrackingYawDegrees(90, 10, 180), 1e-8);
        assertEquals(-182, ShotCoordinator.visualTrackingYawDegrees(-170, 12, 0), 1e-8);
    }
    @Test public void visualHiveTrackingUsesClockwiseCameraErrorOnTheNearestBranch() {
        assertEquals(-10, ShotCoordinator.visualTrackingYawDegrees(0, 10, 0), 1e-8);
        assertEquals(15, ShotCoordinator.visualTrackingYawDegrees(10, 0, 5), 1e-8);
        double desired = ShotCoordinator.visualTrackingYawDegrees(170, -12, 0);
        assertEquals(182, desired, 1e-8);
        assertEquals(182, TurretSubsystem.clampYawAngle(desired), 1e-8);
    }

    @Test public void gearTrainAndEncoderRatiosMatchTheNewTeeth() {
        double turretPerServo = (108.0 / 20.0) * (25.0 / 122.0);
        assertEquals(turretPerServo, TurretSubsystem.ROTATION_SERVO_TO_TURRET_RATIO, 1e-12);
        assertEquals(1.0 / turretPerServo, TurretSubsystem.ROTATION_GEAR_RATIO, 1e-12);
        assertEquals(355 * turretPerServo, TurretSubsystem.ROTATION_TRAVEL_DEG, 1e-12);
        assertTrue("total travel must exceed one turn", TurretSubsystem.ROTATION_TRAVEL_DEG > 360);
        assertEquals(TurretSubsystem.ROTATION_TRAVEL_DEG / 2 - 2, TurretSubsystem.ROTATION_MAX_ANGLE_DEG, 1e-12);
        assertEquals(-TurretSubsystem.ROTATION_MAX_ANGLE_DEG, TurretSubsystem.ROTATION_MIN_ANGLE_DEG, 0);
        // The software limits keep two turret degrees of margin inside each servo endpoint.
        assertEquals(2, TurretSubsystem.ROTATION_TRAVEL_DEG / 2 - TurretSubsystem.ROTATION_MAX_ANGLE_DEG, 1e-12);
        assertEquals(.5 - TurretSubsystem.ROTATION_MAX_ANGLE_DEG * TurretSubsystem.ROTATION_GEAR_RATIO / 355,
                TurretSubsystem.angleDegreesToRotationServoPos(TurretSubsystem.ROTATION_MAX_ANGLE_DEG), 1e-12);
        assertEquals(122.0 / 40.0, TurretSubsystem.TURRET_TO_ENCODER_GEAR_RATIO, 1e-12);
        assertEquals(8192 * 3.05, TurretSubsystem.TURRET_TICKS_PER_REV, 1e-9);
        assertEquals(24985.6 / 360, TurretSubsystem.TURRET_TICKS_PER_DEGREE, 1e-9);
        assertEquals(60 / .115 / TurretSubsystem.ROTATION_GEAR_RATIO, TurretControl.MAX_YAW_DEG_PER_SECOND, 1e-12);
    }

    @Test public void reachableYawUsesTheNearestEquivalentBranch() {
        double max = TurretSubsystem.ROTATION_MAX_ANGLE_DEG;
        assertEquals(120, TurretSubsystem.reachableYawDegrees(120, 100), 1e-9);
        assertEquals(170, TurretSubsystem.reachableYawDegrees(530, 100), 1e-9); // Any wrap normalizes.
        assertEquals(190, TurretSubsystem.reachableYawDegrees(-170, 190), 1e-9); // Same pointing as -170.
        assertEquals(-170, TurretSubsystem.reachableYawDegrees(-170, -160), 1e-9);
        assertEquals(180, TurretSubsystem.reachableYawDegrees(180, 0), 1e-9);
        assertEquals(-180, TurretSubsystem.reachableYawDegrees(-180, 0), 1e-9);
        assertEquals(Double.NaN, TurretSubsystem.reachableYawDegrees(Double.NaN, 0), 0);
        // Every pointing is reachable from every current target, and the choice stays inside the hard endpoints.
        for (double current : new double[] {Double.NaN, -max, -90, 0, 90, max})
            for (double desired = -720; desired <= 720; desired += 7.3) {
                double target = TurretSubsystem.reachableYawDegrees(desired, current);
                assertTrue(target >= TurretSubsystem.ROTATION_MIN_ANGLE_DEG
                        && target <= TurretSubsystem.ROTATION_MAX_ANGLE_DEG);
                assertEquals(0, TurretSubsystem.normalizeAngleDegrees(target - desired), 1e-9);
            }
    }

    @Test public void endpointBranchSwitchesOnlyWhenTheNearestEquivalentLeavesTheArc() {
        double max = TurretSubsystem.ROTATION_MAX_ANGLE_DEG;
        // Just inside the +endpoint: the same-pointing +branch is still the nearest.
        assertEquals(max - .1, TurretSubsystem.reachableYawDegrees(-(360 - (max - .1)), max - 1), 1e-9);
        // A tenth past the +endpoint: that branch is out, so the -branch is the only target.
        double crossed = TurretSubsystem.reachableYawDegrees(-(360 - (max + .1)), max - .1);
        assertEquals(max + .1 - 360, crossed, 1e-9);
        // The target memory holds the new branch; endpoint noise cannot flip it back through 360 degrees.
        assertEquals(crossed - .2, TurretSubsystem.reachableYawDegrees(crossed - .2, crossed), 1e-9);
        // A long arc is traversed directly rather than crossing the endpoint discontinuity.
        assertEquals(-100, TurretSubsystem.reachableYawDegrees(-100, max), 1e-9);
    }

    @Test public void readinessComparesWrappedPointingNotRawContinuousYaw() {
        assertEquals(0, ShotReadiness.pointingErrorDegrees(190, -170), 1e-9);
        assertTrue(ShotReadiness.pointingReady(190, -170));
        assertTrue(ShotReadiness.pointingReady(-194, 166));
        assertEquals(-4, ShotReadiness.pointingErrorDegrees(190, 194), 1e-9);
        assertFalse(ShotReadiness.pointingReady(190, 194.1));
        assertFalse(ShotReadiness.pointingReady(Double.NaN, 0));
    }

    /** Servo settles {@code shortDeg} short of its command; first-order 30 ms response. Returns {not-ready ticks, final correction}. */
    private static double[] trackDrift(TurretControl c, double driftDegPerSecond, double shortDeg) {
        double t = 0, dt = .02, measured = 0, velocity = 0, target = 10;
        int notReady = 0;
        for (int i = 0; i < 400; i++) { // 2 s stationary learning, then 6 s of steady drift
            t += dt;
            if (i >= 100) target += driftDegPerSecond * dt;
            double command = c.updateYawCommand(t, target, measured, velocity, true);
            double next = measured + ((command - shortDeg) - measured) * -Math.expm1(-dt / .03);
            velocity = (next - measured) / dt; measured = next;
            if (i >= 100 && !ShotReadiness.pointingReady(target, measured)) notReady++;
        }
        return new double[] { notReady, c.getEncoderCorrectionDegrees(), target };
    }

    @Test public void learnedCorrectionIsKeptWhileTrackingAndResetOnlyByATargetJump() {
        for (double drift : new double[] { 0, 2, 5, -5, 20 }) { // 20 deg/s ends at 130 deg, inside the travel limits
            TurretControl c = new TurretControl(); c.setEncoderCorrectionEnabled(true);
            double[] result = trackDrift(c, drift, 4);
            // Previously the offset was dropped every 3 deg of target motion: 17% (2 deg/s) to 90% (5 deg/s) not ready.
            assertEquals("drift " + drift, 0, result[0], 0);
            assertEquals("drift " + drift, 4, result[1], .2);
            // A jump larger than one loop of rated travel is a new episode: start again from the servo position.
            c.updateYawCommand(8.02, result[2] + TurretControl.ENCODER_CORRECTION_RESET_STEP_DEG + 1, result[2], 0, true);
            assertEquals(0, c.getEncoderCorrectionDegrees(), 0);
            assertFalse(c.hasAppliedEncoderCorrection());
        }
        // Losing home also discards it.
        TurretControl c = new TurretControl(); c.setEncoderCorrectionEnabled(true);
        double[] result = trackDrift(c, 2, 4);
        c.updateYawCommand(8.02, result[2], result[2], 0, false);
        assertEquals(0, c.getEncoderCorrectionDegrees(), 0);
    }

    @Test public void targetMemoryStopsEndpointFlappingAndKeepsTheNewBranch() {
        // Bearing straight behind, jittering across +/-180, with the turret starting at home. The target
        // follows the same pointing on one branch; it must not jump 360 degrees every loop.
        double target = 0, first = Double.NaN;
        for (int i = 0; i < 200; i++) {
            target = TurretSubsystem.reachableYawDegrees(i % 2 == 0 ? 179.6 : -179.6, target);
            if (Double.isNaN(first)) first = target;
            assertTrue("target moved across the full turn: " + target, Math.abs(target - first) < 2);
        }
        // Once the bearing passes the +endpoint the target moves to the -branch; the next loop's noise
        // must keep it there rather than flipping back through the endpoint.
        double crossed = TurretSubsystem.reachableYawDegrees(
                TurretSubsystem.ROTATION_MAX_ANGLE_DEG + .2, TurretSubsystem.ROTATION_MAX_ANGLE_DEG);
        assertTrue(crossed < 0);
        assertEquals(crossed + .1, TurretSubsystem.reachableYawDegrees(crossed + .1, crossed), 1e-9);
        assertEquals(crossed - .1, TurretSubsystem.reachableYawDegrees(crossed - .1, crossed), 1e-9);
    }
    @Test public void releaseKeepsTheLearnedEncoderOffsetSoTheTurretDoesNotTwitch() {
        TurretControl c = new TurretControl(); c.setEncoderCorrectionEnabled(true);
        // The servo lands 5 deg short of what the encoder reads as the target (gear lash / home estimate).
        double target = 40, command = 0, t = 0;
        for (int i = 0; i < 100; i++, t += .02) {
            command = c.updateYawCommand(t, target, command - 5, 0, true);
        }
        assertEquals(5, c.getEncoderCorrectionDegrees(), 1e-6);
        double measured = command - 5;
        c.competitionManualYawTarget(target, measured, 0, .02, true);   // auto-aim held
        double hold = c.competitionManualYawTarget(target, measured, 0, .02, false); // released
        assertEquals(measured, hold, 0);
        double after = c.updateYawCommand(t, hold, measured, 0, true);
        assertEquals(command, after, 1e-6); // Same servo position: no release twitch.
        for (int i = 0; i < 100; i++, t += .02) assertEquals(command, c.updateYawCommand(t, hold, measured, 0, true), 1e-6);
    }
}
