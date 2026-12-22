package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.opmodes.teleop.RedMecanumTeleOp;
import org.firstinspires.ftc.teamcode.*;

/**
 * TEST ONLY, never annotated or packaged: the real Red TeleOp after an autonomous run whose end pose is
 * supplied per scenario through JVM system properties. The save runs inside the simulated class loader so
 * TeleOp INIT consumes the pose through the same {@link AutoPoseHandoff} path as a match handoff.
 */
public class PlantedHandoffRedTeleOp extends RedMecanumTeleOp {
    static final String X_PROPERTY = "biobuzz.sim.planted.x";
    static final String Y_PROPERTY = "biobuzz.sim.planted.y";
    static final String HEADING_PROPERTY = "biobuzz.sim.planted.heading";

    static void savePlanted(TurretSubsystem.Alliance alliance) {
        AutoPoseHandoff.save(alliance, new MotionSample(System.nanoTime() * 1e-9,
                Double.parseDouble(System.getProperty(X_PROPERTY)), Double.parseDouble(System.getProperty(Y_PROPERTY)),
                Double.parseDouble(System.getProperty(HEADING_PROPERTY)), 0, 0, 0, 0, .02, true, true,
                "planted handoff"));
    }

    @Override public void runOpMode() {
        savePlanted(getAlliance());
        super.runOpMode();
    }
}
