package org.firstinspires.ftc.teamcode;

import org.junit.Test;
import static org.junit.Assert.*;

/**
 * Bench hive localization: Pinpoint between frames, camera acquisition from any visible hive, and the
 * reported range measured to the selected hive's opening.
 */
public class HiveLocalizerTest {
    private static final ShooterMount MOUNT = ShootingConfiguration.MOUNT;
    /** Robot in front of the blue audience hive, facing +Y (straight at it). */
    private static final MotionSample ACTUAL = field(1, .32385, -1.6, Math.PI/2);

    private static MotionSample local(double time) {
        return new MotionSample(time,0,0,0,0,0,.2,.3,.4,1,true,false,"Local Pinpoint").withReference(7);
    }
    private static MotionSample field(double time, double x, double y, double heading) {
        return new MotionSample(time,x,y,heading,0,0,0,0,.02,true,true,"Synthetic field ground truth");
    }
    private static GoalTarget hive(TurretSubsystem.Alliance alliance, TurretSubsystem.HiveSide side) {
        return TeleOpFieldReference.target(alliance,side);
    }
    private static double turretFacing(GoalTarget target, MotionSample actual) {
        return RobotMath.wrap(Math.atan2(target.y-actual.y,target.x-actual.x)-actual.heading-MOUNT.zeroYaw);
    }
    private static java.util.List<TagObservation> tags(GoalTarget seen, MotionSample actual, double turretYaw, int count) {
        java.util.List<TagObservation> tags = new java.util.ArrayList<>();
        for (int id : seen.tags.keySet()) if (tags.size() < count) tags.add(TagFixtures.seen(seen,id,actual,turretYaw,MOUNT));
        return tags;
    }
    /**
     * Feeds settled 20 ms odometry samples. {@code seen} is the hive the camera is pointed at, or null for a
     * camera that returns nothing. Returns the last loop time.
     */
    private static double feed(HiveLocalizer localizer, double start, int loops, GoalTarget seen,
                               MotionSample actual, double turretYaw, int tagCount) {
        double now = start;
        for (int i = 0; i < loops; i++) {
            now = start + i*.02;
            localizer.update(now, local(now), Math.toDegrees(turretYaw), start*1000+i, now,
                    seen == null ? null : tags(seen,actual,turretYaw,tagCount),
                    seen == null ? "No Limelight result" : null, true, "READY");
        }
        return now;
    }

    @Test public void localizesFromTheVisibleHiveAndReportsTheShotTableRangeToIt() {
        GoalTarget selected = hive(TurretSubsystem.Alliance.BLUE, TurretSubsystem.HiveSide.AUDIENCE);
        double yaw = turretFacing(selected, ACTUAL);
        HiveLocalizer localizer = new HiveLocalizer(selected, MOUNT);
        double now = feed(localizer, 1, 60, selected, ACTUAL, yaw, 2);
        assertTrue(localizer.status(), localizer.localized(now));
        assertTrue(localizer.cameraConfirmed(now));
        assertTrue(localizer.lastCorrectionTime() > 1.0 && localizer.lastCorrectionTime() <= now);
        // The mount's muzzle sits at the pivot, so the shot-table range equals the pivot range exactly.
        assertEquals(TeleOpFieldReference.pivotRangeMeters(ACTUAL, selected.x, selected.y, MOUNT),
                localizer.hiveRangeMeters(now), 1e-6);
        MotionSample pose = localizer.pose();
        assertEquals(ACTUAL.x, pose.x, 1e-6);
        assertEquals(ACTUAL.y, pose.y, 1e-6);
        assertEquals(ACTUAL.heading, RobotMath.wrap(pose.heading), 1e-6);
    }

    @Test public void localizesFromAnyVisibleHiveButReportsTheSelectedOne() {
        GoalTarget seen = hive(TurretSubsystem.Alliance.BLUE, TurretSubsystem.HiveSide.AUDIENCE);
        GoalTarget selected = hive(TurretSubsystem.Alliance.RED, TurretSubsystem.HiveSide.FAR);
        HiveLocalizer localizer = new HiveLocalizer(selected, MOUNT);
        double now = feed(localizer, 1, 60, seen, ACTUAL, turretFacing(seen, ACTUAL), 2);
        assertTrue(localizer.status(), localizer.localized(now));
        // Localized by the blue hive, but the headline range is to the red far opening the operator picked.
        assertEquals(TeleOpFieldReference.pivotRangeMeters(ACTUAL, selected.x, selected.y, MOUNT),
                localizer.hiveRangeMeters(now), 1e-6);
        assertTrue(localizer.hiveRangeMeters(now) > TeleOpFieldReference.pivotRangeMeters(ACTUAL, seen.x, seen.y, MOUNT));
    }

    @Test public void changingTheHiveKeepsTheFieldPoseAndReconfirmsTheCamera() {
        GoalTarget seen = hive(TurretSubsystem.Alliance.BLUE, TurretSubsystem.HiveSide.AUDIENCE);
        GoalTarget next = hive(TurretSubsystem.Alliance.BLUE, TurretSubsystem.HiveSide.FAR);
        HiveLocalizer localizer = new HiveLocalizer(seen, MOUNT);
        double now = feed(localizer, 1, 60, seen, ACTUAL, turretFacing(seen, ACTUAL), 2);
        assertTrue(localizer.cameraConfirmed(now));
        localizer.select(next);
        // No re-acquisition: the established local-to-field transform still describes the robot.
        assertTrue(localizer.localized(now));
        assertFalse(localizer.cameraConfirmed(now));
        assertEquals(TeleOpFieldReference.pivotRangeMeters(ACTUAL, next.x, next.y, MOUNT),
                localizer.hiveRangeMeters(now), 1e-6);
        // The same frame id is not reused, so the next settled camera frame confirms the new selection.
        double later = feed(localizer, now + .02, 10, seen, ACTUAL, turretFacing(seen, ACTUAL), 2);
        assertTrue(localizer.status(), localizer.cameraConfirmed(later));
    }

    @Test public void losingTheCameraKeepsOdometryButDropsTheLocalizedLight() {
        GoalTarget selected = hive(TurretSubsystem.Alliance.BLUE, TurretSubsystem.HiveSide.AUDIENCE);
        HiveLocalizer localizer = new HiveLocalizer(selected, MOUNT);
        double now = feed(localizer, 1, 60, selected, ACTUAL, turretFacing(selected, ACTUAL), 2);
        assertTrue(localizer.cameraConfirmed(now));
        double blind = feed(localizer, now + .02, 150, null, ACTUAL, 0, 0);
        // Odometry keeps the field pose alive...
        assertTrue(localizer.localized(blind));
        assertTrue(Double.isFinite(localizer.hiveRangeMeters(blind)));
        // ...but the reference light must stop claiming camera confirmation.
        assertFalse(localizer.cameraConfirmed(blind));
        assertTrue(localizer.status(), localizer.status().contains("No Limelight result"));
    }

    @Test public void cameraAgreementRefreshesConfirmationWithoutCountingAsACorrection() {
        GoalTarget selected = hive(TurretSubsystem.Alliance.BLUE, TurretSubsystem.HiveSide.AUDIENCE);
        double yaw = turretFacing(selected, ACTUAL);
        HiveLocalizer localizer = new HiveLocalizer(selected, MOUNT);
        double now = feed(localizer, 1, 60, selected, ACTUAL, yaw, 2);
        assertTrue(localizer.localized(now));
        double acceptedAt = localizer.lastCorrectionTime();
        // Agreeing frames keep the camera-confirmed light alive but do not move the pose or the correction time.
        double later = now + .2;
        for (double t = now + .02; t <= later; t += .02) {
            localizer.update(t, local(t), Math.toDegrees(yaw), 5000 + Math.round(t * 100), t,
                    tags(selected, ACTUAL, yaw, 2), null, true, "READY");
        }
        assertTrue(localizer.cameraConfirmed(later));
        assertEquals(acceptedAt, localizer.lastCorrectionTime(), 1e-9);
    }

    @Test public void waitsForAHomeBeforeTrustingCaptureTimeYaw() {
        GoalTarget selected = hive(TurretSubsystem.Alliance.BLUE, TurretSubsystem.HiveSide.AUDIENCE);
        double yaw = turretFacing(selected, ACTUAL);
        HiveLocalizer localizer = new HiveLocalizer(selected, MOUNT);
        double now = 1;
        for (int i = 0; i < 60; i++) {
            now = 1 + i*.02;
            localizer.update(now, local(now), Math.toDegrees(yaw), 1000+i, now,
                    tags(selected,ACTUAL,yaw,2), null, false, "HOMING: travel");
        }
        assertFalse(localizer.localized(now));
        assertTrue(localizer.status(), localizer.status().contains("turret not homed"));
        assertTrue(Double.isNaN(localizer.hiveRangeMeters(now)));
    }
}
