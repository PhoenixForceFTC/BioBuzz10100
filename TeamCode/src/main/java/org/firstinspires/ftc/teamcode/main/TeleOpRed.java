package org.firstinspires.ftc.teamcode.main;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.mechanisms.CombinedShooter;
import org.firstinspires.ftc.teamcode.mechanisms.Descorer;
import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.LimelightRelocalizer;
import org.firstinspires.ftc.teamcode.mechanisms.MecanumPedro;
import org.firstinspires.ftc.teamcode.mechanisms.shotBlocker;

import java.util.Arrays;
import java.util.HashSet;

@TeleOp(name="Red TeleOp")
public class TeleOpRed extends LinearOpMode {

    double currentDist = 0;
    double prevDist = 0;
    boolean autoAiming = false;
    CombinedShooter shooter;
    Intake intake;
    MecanumPedro drivetrain;
    shotBlocker blocker;
    Descorer descorer;
    LimelightRelocalizer relocalization;
    final PoseFactory p = PoseFactory.degrees();
    Pose initialPose = p.of(72,72,0);
    Limelight3A ll;


    @Override
    public void runOpMode(){
        shooter = new CombinedShooter("turret_servo_1", "turret_servo_2",
                "intake","shooter", "gate",
                "transfer", telemetry, hardwareMap, gamepad1, gamepad2);
        intake = new Intake("intake", telemetry, hardwareMap, gamepad1);
        drivetrain = new MecanumPedro(telemetry, hardwareMap, gamepad1, initialPose);
        blocker = new shotBlocker("block_servo", "block_detector", telemetry,
                hardwareMap, gamepad2);
        descorer = new Descorer("descorer", telemetry, hardwareMap, gamepad1);
        ll = hardwareMap.get(Limelight3A.class, "We are the champagnes");
        ll.setPollRateHz(100);
        ll.pipelineSwitch(0);
        ll.start();
        relocalization = new LimelightRelocalizer(ll, new HashSet<>(Arrays.asList(30,31, 32, 33, 34, 35, 36, 37, 38, 39, 40, 41, 42, 43, 44, 45)));
        shooter.rotation.moveToPosition(0.5);
        shooter.rotation.turretServo1.setPosition(0.5);shooter.rotation.turretServo2.setPosition(0.5);

        sleep(500); // for turret mvmt

        while(opModeInInit()){
            relocalization.update(drivetrain.follower, (-0.25) * 2 * Math.PI);
            telemetry.addData("Reloc", relocalization.status());
            telemetry.addData("Vision heading", relocalization.lastVisionHeadingDeg());
            telemetry.addData("Odometry heading", Math.toDegrees(drivetrain.getPose().heading()));
            telemetry.update();
        }

        waitForStart();

        while(opModeIsActive()){
            blocker.run();
            descorer.run();
            LLResult r = ll.getLatestResult();
            if (r != null && r.isValid()) {
                for (LLResultTypes.FiducialResult t : r.getFiducialResults()) {
                    Pose3D cs = t.getTargetPoseCameraSpace();
                    if (cs != null) telemetry.addData("tag " + t.getFiducialId(), "R %.2f  D %.2f  F %.2f",
                            cs.getPosition().x, cs.getPosition().y, cs.getPosition().z);
                    else telemetry.addData("tag " + t.getFiducialId(), "no camera-space pose");
                }
            } else {
                telemetry.addData("LL", "no valid result");
            }
            telemetry.addData("Reloc", relocalization.status());
            telemetry.addData("Tag height (in)", relocalization.lastTagHeightIn());

            intake.run();

            drivetrain.run();

            prevDist = currentDist;

            if(gamepad1.dpadRightWasPressed()){
                autoAiming = !autoAiming;
            }

            if(autoAiming){ // red goal autoaim logic
                //get poses
                Pose closeGoal = p.of(60, 52, 0);
                Pose farGoal = p.of(60, 92, 0);
                Pose robot = drivetrain.getPose();

                //find differece from current pos
                double close_dx = closeGoal.x() - robot.x();
                double close_dy = closeGoal.y() - robot.y();

                double far_dx  = farGoal.x() - robot.x();
                double far_dy = farGoal.y() - robot.y();

                // eval distances
                double closeDist = Math.hypot(close_dy, close_dx);
                double farDist = Math.hypot(far_dy, far_dx);

                if(closeDist < farDist){
                    double turretAngle = Math.atan2(close_dy, close_dx) - robot.heading();   // radians
                    turretAngle = Math.atan2(Math.sin(turretAngle), Math.cos(turretAngle)); // wrap to -π..π
                    double servoPos = 0.25 - turretAngle / (2*Math.PI); // servos move clockwise as position increases
                    while (servoPos < 0)  servoPos += 1;
                    while (servoPos >= 1) servoPos -= 1;
                    shooter.rotation.moveToPosition(servoPos);
                    currentDist = closeDist;
                }else if(farDist <= closeDist){
                    double turretAngle = Math.atan2(far_dy, far_dx) - robot.heading();   // radians
                    turretAngle = Math.atan2(Math.sin(turretAngle), Math.cos(turretAngle)); // wrap to -π..π
                    double servoPos = 0.25 - turretAngle / (2*Math.PI); // servos move clockwise as position increases
                    while (servoPos < 0)  servoPos += 1;
                    while (servoPos >= 1) servoPos -= 1;
                    shooter.rotation.moveToPosition(servoPos);
                    currentDist = farDist;
                }
            }

            shooter.run();

            double turretoffset = (0.25 - shooter.rotation.position) * 2 * Math.PI;
            relocalization.update(drivetrain.follower, turretoffset);

            if(gamepad2.dpad_right || prevDist!=currentDist){
                shooter.hood.moveToPosition(Math.max(-0.00309*currentDist + 0.652, 0.55));
                shooter.shooter.speedRPM = (int) (6.22*currentDist + 2516);
            }
            telemetry.addData("Vision heading", relocalization.lastVisionHeadingDeg());
            telemetry.addData("Odometry heading", Math.toDegrees(drivetrain.getPose().heading()));


            telemetry.addData("Reloc", relocalization.status());

            telemetry.addData("currentDist", currentDist);

            telemetry.update();
        }
    }
}
