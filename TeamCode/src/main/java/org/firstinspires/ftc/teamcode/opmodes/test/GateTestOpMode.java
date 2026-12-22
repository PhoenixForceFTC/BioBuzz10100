package org.firstinspires.ftc.teamcode.opmodes.test;

import org.firstinspires.ftc.teamcode.GateSubsystem;
import org.firstinspires.ftc.teamcode.RobotLoop;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** Tests only the gate servo, without running the flywheel or other mechanisms. */
@TeleOp(name = "Test: Gate Only", group = "Test")
public class GateTestOpMode extends LinearOpMode {

    @Override
    public void runOpMode() {
        RobotLoop loop = new RobotLoop(hardwareMap);
        GateSubsystem gate = new GateSubsystem(hardwareMap);
        telemetry.addData("GP1 LT = Open | Release = Closed (logical deg, pre-REVERSE)", "%.1f / %.1f",
                GateSubsystem.OPEN_ANGLE_DEG, GateSubsystem.CLOSED_ANGLE_DEG);
        telemetry.addData("Physical shaft angle open / closed (deg)", "%.1f / %.1f",
                GateSubsystem.OPEN_PHYSICAL_ANGLE_DEG, GateSubsystem.CLOSED_PHYSICAL_ANGLE_DEG);
        gate.addTelemetry(telemetry);
        loop.addTelemetry(telemetry); telemetry.update();

        waitForStart();

        try {
            while (opModeIsActive()) {
                loop.begin();
                gate.setOpen(gamepad1.left_trigger > GateSubsystem.TRIGGER_DEADBAND);
                gate.addTelemetry(telemetry);
                loop.addTelemetry(telemetry); telemetry.update();
            }
        } finally {
            gate.close();
        }
    }
}
