package org.firstinspires.ftc.teamcode;

import java.lang.reflect.Field;
import java.util.ArrayList;
import java.util.List;
import org.horizon36596.simloop.fakehardware.FakeHardwareMap;
import org.horizon36596.simloop.fakehardware.FakeMotor;
import org.horizon36596.simloop.fakehardware.FakeServo;
import org.horizon36596.simloop.fakehardware.FakeVoltageSensor;
import org.junit.Test;
import static org.junit.Assert.*;

/**
 * Camera drift correction through the competition ShotCoordinator, not PoseHistory alone: from 2026-12-17 to 12-18 the
 * coordinator passed on one frame per 0.5 s, so the 5 frames a correction needs never arrived and auto aim kept a
 * wrong pose while the tags were in plain view.
 */
public class CompetitionDriftCorrectionTest {
    private static final ShooterMount MOUNT = ShootingConfiguration.MOUNT;
    private static final double ROBOT_X_METERS = .75, ROBOT_Y_METERS = -1.45, ROBOT_HEADING_RAD = Math.PI / 2;

    /** Ideal rotation servo plus injected camera frames. */
    private static final class CameraTurret extends TurretSubsystem {
        private LimelightObservation seen;
        CameraTurret(FakeHardwareMap map, double[] clock) { super(map, false, () -> clock[0]); }
        @Override public LimelightObservation getVisionObservation() { return seen; }
        @Override public double getEncoderAngleDegrees() { return isHomed() ? getTargetYawDegrees() : 0; }
    }

    private static CameraTurret homedTurret(double[] clock) {
        FakeHardwareMap map = new FakeHardwareMap();
        map.register("turret_motor", new FakeMotor(2800, 8, 28));
        map.register("turret_encoder", new FakeMotor(2800, 8, 28));
        map.register("turret_servo_1", new FakeServo());
        map.register("turret_servo_2", new FakeServo());
        map.register("turret_pitch", new FakeServo());
        map.register("Control Hub", new FakeVoltageSensor(12));
        CameraTurret turret = new CameraTurret(map, clock);
        for (int i = 0; i < 150 && !turret.isHomed(); i++) {
            clock[0] += .02; turret.update(clock[0]); turret.applyYawCommand(clock[0]);
        }
        assertTrue(turret.getHomingStatus(), turret.isHomed());
        return turret;
    }

    private static MotionSample sample(double time, double x, double y, double heading, boolean fieldReferenced) {
        return new MotionSample(time, x, y, heading, 0, 0, 0, 0, .02, true, fieldReferenced, "Synthetic").withReference(7);
    }

    /** The SDK result has no public constructor, so fill the adapter's fields directly. */
    private static LimelightObservation frame(double time, double id, List<TagObservation> tags) throws Exception {
        LimelightObservation observation = new LimelightObservation(time, 0, null);
        set(observation, "frame", id); set(observation, "captureTime", time); set(observation, "rejectionReason", null);
        observation.tags.addAll(tags);
        return observation;
    }
    private static void set(LimelightObservation observation, String name, Object value) throws Exception {
        Field field = LimelightObservation.class.getDeclaredField(name);
        field.setAccessible(true); field.set(observation, value);
    }

    /**
     * Two seconds parked with RT held and all four tags in view; the turret must end up on the true bearing.
     * The odometry error is mirrored for red. {@code cameraAcquires}: no placed pose, and the first (acquiring)
     * frames carry the heading error instead.
     */
    private static void assertCorrected(TurretSubsystem.Alliance alliance, double errorX, double errorHeadingDeg,
                                        boolean cameraAcquires, double framesPerSecond) throws Exception {
        String name = alliance + " " + errorX + " m / " + errorHeadingDeg + " deg at " + framesPerSecond + " fps: ";
        double sign = alliance == TurretSubsystem.Alliance.BLUE ? 1 : -1;
        double x = sign * ROBOT_X_METERS, dx = sign * errorX, turn = sign * Math.toRadians(errorHeadingDeg);
        double[] clock = {0};
        CameraTurret turret = homedTurret(clock);
        GoalTarget target = TeleOpFieldReference.target(alliance, TurretSubsystem.HiveSide.AUDIENCE);
        ShotCoordinator shots = new ShotCoordinator(turret, target, ShotCoordinator.AimMode.TELEOP_ODOMETRY);
        double nextFrame = clock[0] + .3;
        int frames = 0;
        for (int loop = 0; loop < 100; loop++) {
            clock[0] += .02;
            double now = clock[0], turretYaw = Math.toRadians(turret.getEncoderAngleDegrees());
            turret.update(now);
            if (now >= nextFrame) {
                nextFrame += 1 / framesPerSecond;
                boolean skewed = cameraAcquires && ++frames <= PoseHistory.ACQUISITION_FRAMES;
                List<TagObservation> tags = new ArrayList<>();
                for (int id : target.tags.keySet()) {
                    TagObservation tag = TagFixtures.seen(target, id,
                            sample(now, x, ROBOT_Y_METERS, ROBOT_HEADING_RAD, true), turretYaw, MOUNT);
                    if (skewed) {
                        TagObservation turned = TagFixtures.seen(target, id,
                                sample(now, x, ROBOT_Y_METERS, ROBOT_HEADING_RAD + turn, true), turretYaw, MOUNT);
                        tag = new TagObservation(id, tag.x, tag.y, tag.z, turned.roll, turned.pitch, turned.yaw, tag.area);
                    }
                    tags.add(tag);
                }
                turret.seen = frame(now, nextFrame, tags);
            }
            shots.update(now, cameraAcquires ? sample(now, 0, 0, 0, false)
                    : sample(now, x + dx, ROBOT_Y_METERS, ROBOT_HEADING_RAD + turn, true), true, false, false, false, false);
            turret.applyYawCommand(now);
        }
        MotionSample pose = shots.pose();
        assertTrue(name + shots.visionDecision(), pose.fieldReferenced);
        assertEquals(name + "x, " + shots.visionDecision(), x, pose.x, 1e-3);
        assertEquals(name + "y, " + shots.visionDecision(), ROBOT_Y_METERS, pose.y, 1e-3);
        assertEquals(name + "heading, " + shots.visionDecision(), 0,
                Math.toDegrees(RobotMath.wrap(pose.heading - ROBOT_HEADING_RAD)), .05);
        double bearing = Math.toDegrees(TeleOpFieldReference.yawRadians(
                sample(clock[0], x, ROBOT_Y_METERS, ROBOT_HEADING_RAD, true), target, MOUNT));
        assertEquals(name + "turret aim", 0, ShotReadiness.pointingErrorDegrees(turret.getTargetYawDegrees(), bearing), .1);
    }

    @Test public void bothAlliancesCorrectAWrongPlacedPoseWhileTheTagsAreVisible() throws Exception {
        for (TurretSubsystem.Alliance alliance : TurretSubsystem.Alliance.values()) {
            for (double fps : new double[]{10, 30}) assertCorrected(alliance, 0, 6, false, fps);
            assertCorrected(alliance, .15, 3, false, 30);
            assertCorrected(alliance, .30, 7, false, 30);
        }
    }

    @Test public void bothAlliancesCorrectANoisyFirstCameraFix() throws Exception {
        for (TurretSubsystem.Alliance alliance : TurretSubsystem.Alliance.values()) assertCorrected(alliance, 0, 5, true, 30);
    }
}
