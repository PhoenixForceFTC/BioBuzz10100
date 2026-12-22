package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.opmodes.teleop.BlueMecanumTeleOp;
import org.firstinspires.ftc.teamcode.*;

/** TEST ONLY, never annotated or packaged: the real Blue TeleOp with the per-scenario planted handoff pose. */
public class PlantedHandoffBlueTeleOp extends BlueMecanumTeleOp {
    @Override public void runOpMode() {
        PlantedHandoffRedTeleOp.savePlanted(getAlliance());
        super.runOpMode();
    }
}
