package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** Tests only the depollinator servo, with the same B home / X deploy controls as competition TeleOp. */
@TeleOp(name = "Test: Depollinator Only", group = "Test")
public class DepollinatorTestOpMode extends LinearOpMode {

    @Override
    public void runOpMode() {
        RobotLoop loop = new RobotLoop(hardwareMap);
        DepollinatorSubsystem depollinator = new DepollinatorSubsystem(hardwareMap);
        telemetry.addLine("Expansion Hub servo 4: depollinator | B = Home (up) | X = Deploy (down)");
        depollinator.addTelemetry(telemetry);
        loop.addTelemetry(telemetry); telemetry.update();

        waitForStart();

        boolean previousHome = false;
        boolean previousDeploy = false;
        while (opModeIsActive()) {
            loop.begin();
            boolean homePressed = gamepad1.b;
            boolean deployPressed = gamepad1.x;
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
