package org.firstinspires.ftc.teamcode;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.api.Paths;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import org.junit.Test;
import static org.junit.Assert.*;

public class PedroAdapterTest {
    @Test public void plannerDriveNumbersAgreeWithTheInstalledRobotConfiguration() throws Exception {
        org.json.JSONObject robot = new org.json.JSONObject(new String(java.nio.file.Files.readAllBytes(
                new java.io.File("../autos/robot.json").toPath()), java.nio.charset.StandardCharsets.UTF_8));
        org.json.JSONObject k = robot.getJSONObject("kinematics"), f = k.getJSONObject("follower");
        String[] motionKeys = {"maxForwardVelInPerS","maxStrafeVelInPerS","forwardDecelInPerS2",
                "strafeDecelInPerS2","defaultPathSpeedFraction"};
        double[] motionValues = {PedroConfiguration.MAX_FORWARD_VELOCITY_IN_PER_SEC,
                PedroConfiguration.MAX_STRAFE_VELOCITY_IN_PER_SEC,PedroConfiguration.FORWARD_DECELERATION_IN_PER_SEC_SQUARED,
                PedroConfiguration.STRAFE_DECELERATION_IN_PER_SEC_SQUARED,PedroConfiguration.DEFAULT_PATH_SPEED_FRACTION};
        // Every Foresight value Zenith's follower model stores. Zenith models one translational gain per axis: the
        // near-path (secondary) gain, which is what the robot uses inside TRANSLATIONAL_GAIN_SWITCH_IN.
        String[] followerKeys = {"brakeLinearForwardS","brakeLinearStrafeS","brakeQuadraticForwardS2PerIn",
                "brakeQuadraticStrafeS2PerIn","endHeadingToleranceRad","endTranslationalToleranceIn","endVelocityToleranceInPerS",
                "forwardTranslationalPowerPerIn","strafeTranslationalPowerPerIn","headingPowerPerRad",
                "coastFeedforwardPowerPerInPerS","brakeFeedforwardPowerPerInPerS","headingBrakeLinearS","headingBrakeQuadraticS2PerRad"};
        double[] followerValues = {PedroConfiguration.FORWARD_LINEAR_BRAKE_SECONDS,PedroConfiguration.STRAFE_LINEAR_BRAKE_SECONDS,
                PedroConfiguration.FORWARD_QUADRATIC_BRAKE_SEC_SQUARED_PER_IN,PedroConfiguration.STRAFE_QUADRATIC_BRAKE_SEC_SQUARED_PER_IN,
                PedroConfiguration.END_HEADING_TOLERANCE_RAD,PedroConfiguration.END_TRANSLATIONAL_TOLERANCE_IN,
                PedroConfiguration.END_VELOCITY_TOLERANCE_IN_PER_SEC,
                PedroConfiguration.FORWARD_TRANSLATIONAL_SECONDARY_POWER_PER_IN,PedroConfiguration.STRAFE_TRANSLATIONAL_SECONDARY_POWER_PER_IN,
                PedroConfiguration.HEADING_POWER_PER_RAD,PedroConfiguration.COAST_FEEDFORWARD_POWER_PER_IN_PER_SEC,
                PedroConfiguration.BRAKE_FEEDFORWARD_POWER_PER_IN_PER_SEC,PedroConfiguration.HEADING_LINEAR_BRAKE_SECONDS,
                PedroConfiguration.HEADING_QUADRATIC_BRAKE_SEC_SQUARED_PER_RAD};
        for (int i=0;i<motionKeys.length;i++) assertEquals(motionKeys[i],motionValues[i],k.getJSONObject(motionKeys[i]).getDouble("value"),1e-12);
        for (int i=0;i<followerKeys.length;i++) assertEquals(followerKeys[i],followerValues[i],f.getJSONObject(followerKeys[i]).getDouble("value"),1e-12);
        assertEquals("coast is feedforward-only on this robot",0,f.getJSONObject("coastPowerPerInPerS").getDouble("value"),0);
        // The APK's copy (a byte-for-byte deployment output) must carry the same tuning and catalog as the source.
        assertArrayEquals("autos/robot.json and its deployed asset differ: run npm run zenith:deploy",
                java.nio.file.Files.readAllBytes(new java.io.File("../autos/robot.json").toPath()),
                java.nio.file.Files.readAllBytes(new java.io.File("src/main/assets/autos/robot.json").toPath()));
    }
    @Test public void pinpointConversionPreservesFieldAxesAndConvertsOnlyLinearUnits() {
        MotionSample sample=ControllerFixtures.pose(1,.0254,-.0508,Math.PI/2,.254,-.508,.3);
        Pose[] seeded={null};
        PedroPinpointAdapter localizer=new PedroPinpointAdapter(() -> sample,p -> seeded[0]=p);
        localizer.update();
        assertEquals(1,localizer.pose().x(),1e-9); assertEquals(-2,localizer.pose().y(),1e-9);
        assertEquals(Math.PI/2,localizer.pose().heading(),1e-9);
        assertEquals(10,localizer.velocity().vx,1e-9); assertEquals(-20,localizer.velocity().vy,1e-9);
        assertEquals(.3,localizer.velocity().omega,1e-9);
        localizer.setPose(new Pose(12,-24,Math.PI));
        assertEquals(12,seeded[0].x(),0); assertEquals(-24,seeded[0].y(),0);
        assertEquals(0,localizer.velocity().vx,0);
    }
    @Test public void mecanumMixUsesPedroLeftAndCcwAndBoundsWheelPower() {
        double[][] output={null};
        PedroMecanumAdapter drive=new PedroMecanumAdapter(p -> output[0]=p,.35);
        drive.drive(new DrivePowers(.2,0,0),false); assertArrayEquals(new double[]{.2,.2,.2,.2},output[0],1e-9);
        drive.drive(new DrivePowers(0,.2,0),false); assertArrayEquals(new double[]{-.2,.2,.2,-.2},output[0],1e-9);
        drive.drive(new DrivePowers(0,0,.2),false); assertArrayEquals(new double[]{-.2,.2,-.2,.2},output[0],1e-9);
        assertEquals(.625,drive.maxScaling(new DrivePowers(.1,0,0),new DrivePowers(.4,0,0)),1e-9);
        drive.drive(new DrivePowers(1,1,1),false);
        for(double p:output[0]) assertTrue(Math.abs(p)<=.35+1e-9);
        drive.drive(new DrivePowers(Double.NaN,0,0),false); assertArrayEquals(new double[4],output[0],0);
    }
    /** Wheel powers for one follower update at (forward, left) of a path along +x, facing {@code heading}. */
    private static double[] correction(boolean hold, double x, double y, double heading) {
        double m = 1 / PedroConfiguration.INCHES_PER_METER;
        MotionSample sample = ControllerFixtures.pose(1,x*m,y*m,heading,0,0,0);
        double[][] output={new double[4]};
        Follower follower=new Follower(new PedroPinpointAdapter(() -> sample,p -> {}),
                new PedroMecanumAdapter(p -> output[0]=p.clone(),1),new PedroForesight(PedroConfiguration.create()));
        if (hold) follower.hold(new Pose(20,0,heading));
        else follower.follow(Paths.line(Pose.zero(),new Pose(60,0,0)).constant(heading));
        follower.update(.02);
        return output[0];
    }
    /** Field-frame y power commanded at a lateral offset; must always point back to y = 0. */
    private static double lateralPower(boolean hold, double y, double heading) {
        double[] w=correction(hold,20,y,heading);
        double forward=(w[0]+w[1]+w[2]+w[3])/4, left=(-w[0]+w[1]+w[2]-w[3])/4;
        return forward*Math.sin(heading)+left*Math.cos(heading);
    }
    @Test public void pathAndHoldCorrectionsPushBackFromBothSides() {
        // 1 in uses the secondary gain, 4 in the primary one; the headings exercise both robot axes.
        for (boolean hold : new boolean[]{false,true}) for (double heading : new double[]{0,Math.PI/2,Math.PI,-Math.PI/2})
            for (double offset : new double[]{1,4}) {
                String at=(hold ? "hold" : "path")+" heading "+heading+" offset "+offset;
                assertTrue(at+" left",lateralPower(hold,offset,heading)<-.05);
                assertTrue(at+" right",lateralPower(hold,-offset,heading)>.05);
            }
    }
    @Test public void translationalGainsKeepTheErrorSignAndSwitchAtTheTunedDistance() {
        ForesightConfig c=PedroConfiguration.create();
        for (double sign : new double[]{1,-1}) {
            assertEquals(sign*PedroConfiguration.FORWARD_TRANSLATIONAL_SECONDARY_POWER_PER_IN,
                    c.forwardTranslational.get().calculate(0,sign),1e-12);
            assertEquals(sign*4*PedroConfiguration.FORWARD_TRANSLATIONAL_PRIMARY_POWER_PER_IN,
                    c.forwardTranslational.get().calculate(0,sign*4),1e-12);
            assertEquals(sign*PedroConfiguration.STRAFE_TRANSLATIONAL_SECONDARY_POWER_PER_IN,
                    c.strafeTranslational.get().calculate(0,sign),1e-12);
            assertEquals(sign*4*PedroConfiguration.STRAFE_TRANSLATIONAL_PRIMARY_POWER_PER_IN,
                    c.strafeTranslational.get().calculate(0,sign*4),1e-12);
        }
    }
    @Test public void installedForesightDrivesHoldsAndAppliesPathSpeedModifiers() {
        MotionSample sample=ControllerFixtures.pose(1,0,0,0,0,0,0);
        PedroPinpointAdapter localizer=new PedroPinpointAdapter(() -> sample,p -> {});
        double[][] output={null};
        PedroMecanumAdapter drive=new PedroMecanumAdapter(p -> output[0]=p,.35);
        ForesightConfig config=PedroConfiguration.create();
        Follower follower=new Follower(localizer,drive,new PedroForesight(config));
        follower.hold(Pose.zero()); follower.update(.02);
        assertArrayEquals(new double[4],output[0],0);
        follower.hold(new Pose(0,0,.1)); follower.update(.02);
        assertTrue(output[0][0]<0); assertTrue(output[0][1]>0);
        follower.follow(Paths.line(Pose.zero(),new Pose(12,0,0)).constant(0).with(config.setPathSpeed(.2)));
        assertEquals(PedroConfiguration.MAX_FORWARD_VELOCITY_IN_PER_SEC*.2,config.maxVelocityConstraint.get(),1e-9);
        follower.update(.02);
        for(double p:output[0]) assertTrue(Double.isFinite(p));
        follower.stop(); drive.stop();
        assertEquals(Double.POSITIVE_INFINITY,config.maxVelocityConstraint.get(),0);
        assertArrayEquals(new double[4],output[0],0);
    }
}
