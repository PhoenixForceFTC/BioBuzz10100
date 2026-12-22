package org.firstinspires.ftc.teamcode.opmodes.test;

import org.firstinspires.ftc.teamcode.DepollinatorSubsystem;
import org.firstinspires.ftc.teamcode.RobotLoop;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** Tests only the depollinator servo, with the same left-stick-click home / right-stick-click deploy controls as competition TeleOp. */
@TeleOp(name = "Test: Depollinator Only", group = "Test")
public class DepollinatorTestOpMode extends LinearOpMode {

    @Override
    public void runOpMode() {
        RobotLoop loop = new RobotLoop(hardwareMap);
        DepollinatorSubsystem depollinator = new DepollinatorSubsystem(hardwareMap);
        telemetry.addLine("Expansion Hub servo 4: depollinator | LS Click = Home (up) | RS Click = Deploy (down)");
        depollinator.addTelemetry(telemetry);
        loop.addTelemetry(telemetry); telemetry.update();

        waitForStart();

        boolean previousHome = false;
        boolean previousDeploy = false;
        while (opModeIsActive()) {
            loop.begin();
            boolean homePressed = gamepad1.left_stick_button;
            boolean deployPressed = gamepad1.right_stick_button;
            if (homePressed && !previousHome) {
                depollinator.home();
            } else if (deployPressed && !previousDeploy && !homePressed) {
                depollinator.deploy();
            }
            previousHome = homePressed;
            previousDeploy = deployPressed;
            depollinator.addTelemetry(telemetry);
            loop.addTelemetry(telemetry); telemetry.update();
        }
    }
}
