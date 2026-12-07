package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.mechanisms.Descorer;

@TeleOp(name="Descorer Test")
public class DescorerTest extends LinearOpMode{
    Descorer descorer;

    @Override
    public void runOpMode() {
        descorer = new Descorer("descorer", telemetry, hardwareMap, gamepad1);

        waitForStart();

        while(opModeIsActive()){
            descorer.run();
            telemetry.update();
        }
    }
}
