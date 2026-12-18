package org.firstinspires.ftc.teamcode;

import java.util.Collections;
import org.junit.Test;
import static org.junit.Assert.*;

/** Rejection diagnostics must keep the observed values and the specific cause. */
public class VisionRejectionDetailTest {
    private static final ShooterMount MOUNT = ShootingConfiguration.MOUNT;

    @Test public void rangeRejectionReportsObservedDistanceAndLimits() {
        TagObservation tag = new TagObservation(30,0,0,7,0,0,0,.01);
        String reason = tag.rejectionReason();
        assertNotNull(reason);
        assertTrue(reason, reason.contains("Range"));
        assertTrue(reason, reason.contains("7.000"));
        assertTrue(reason, reason.contains("6.00"));
    }

    @Test public void forwardPoseRejectionReportsObservedZ() {
        TagObservation tag = new TagObservation(30,0,0,.05,0,0,0,.01);
        String reason = tag.rejectionReason();
        assertNotNull(reason);
        assertTrue(reason, reason.contains("z=0.050"));
        assertTrue(reason, reason.contains("0.10"));
    }

    @Test public void facingRejectionReportsObservedCosineAndMinimum() {
        TagObservation tag = new TagObservation(38,.186,-.015,1.113,0,0,0,.007);
        String reason = tag.rejectionReason();
        assertNotNull(reason);
        assertTrue(reason, reason.contains("Facing check failed"));
        assertTrue(reason, reason.contains("cosine"));
        assertTrue(reason, reason.contains("0.12"));
    }

    private static MotionSample field(double time, double x, double y, double heading) {
        return new MotionSample(time,x,y,heading,0,0,0,0,.02,true,true,"Synthetic field").withReference(7);
    }

    private static TagObservation validAudienceTag() {
        GoalTarget target = TeleOpFieldReference.targetForTag(38);
        MotionSample robot = new MotionSample(1,.8,-1.3,2.8,0,0,0,0,.02,true,true,"Synthetic field");
        double yaw = TeleOpFieldReference.yawRadians(robot, target, MOUNT);
        return TagFixtures.seen(target, 38, robot, yaw, MOUNT);
    }

    @Test public void geometryRejectionReportsObservedHeightAndExpectedBand() {
        PoseHistory history = new PoseHistory();
        for (double t = 1.0; t < 1.21; t += .02) history.add(field(t,0,0,0),0);
        GoalTarget target = TeleOpFieldReference.targetForTag(38);
        TagObservation tag = validAudienceTag();
        ShooterMount wrongHeight = new ShooterMount(MOUNT.pivot, MOUNT.camera, MOUNT.muzzle,
                MOUNT.zeroYaw, MOUNT.cameraYaw, MOUNT.cameraPitch, MOUNT.cameraHeight + .3, true);
        assertFalse(history.observe3d(1.38, 2, 1.2, Collections.singletonList(tag),
                Collections.singletonList(target), wrongHeight));
        String reason = history.reason();
        assertTrue(reason, reason.contains("Tag 38"));
        assertTrue(reason, reason.contains("not in nominal raised geometry"));
        assertTrue(reason, reason.contains("height"));
        assertTrue(reason, reason.contains("0.100"));
    }

    @Test public void mapRejectionReportsTheSpecificMissingTag() {
        PoseHistory history = new PoseHistory();
        for (double t = 1.0; t < 1.21; t += .02) history.add(field(t,0,0,0),0);
        GoalTarget wrongTarget = TeleOpFieldReference.targetForTag(30);
        TagObservation audienceTag = validAudienceTag();
        assertFalse(history.observe3d(1.38, 2, 1.2, Collections.singletonList(audienceTag),
                Collections.singletonList(wrongTarget), MOUNT));
        assertTrue(history.reason(), history.reason().contains("Missing field map for tag 38"));
    }
}
