package org.firstinspires.ftc.teamcode.tests;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.mechanisms.MecanumPedro;

@TeleOp(name="Mecanum (pedro)")
public class MecanumPedroTest extends LinearOpMode {

//    CombinedShooter shooter;
//    Intake intake;
//    Transfer transfer;
    MecanumPedro drivetrain;

    private final PoseFactory p = PoseFactory.degrees();
    private Pose initPose = p.of(0, 0, 0);

    @Override
    public void runOpMode(){

        drivetrain = new MecanumPedro(telemetry, hardwareMap, gamepad1, initPose);

        waitForStart();

        while(opModeIsActive()){
//            intake.run();
//            shooter.run();
//            transfer.run();
            drivetrain.run();
            telemetry.update();
        }
    }
}
