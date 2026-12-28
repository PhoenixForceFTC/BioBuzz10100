package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import org.firstinspires.ftc.teamcode.BioBuzzAutoFromFile;
import org.firstinspires.ftc.teamcode.BioBuzzRobot;
import org.firstinspires.ftc.teamcode.TurretSubsystem;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.horizon36596.zenith.ivy.ZenithRobot;

/**
 * Runs the red-authored red-3-tip-partner route point-mirrored for blue: the file's alliance is RED and this robot runs
 * BLUE, so Ivy applies (x, y, h) to (-x, -y, h + pi) once and volley(frame=AUTHORED) swaps AUDIENCE/FAR. Edit the red
 * file to change both. Uses the Generated group so all match autos are listed together on the Driver Station.
 */
@Autonomous(name = "Blue 3 Tip Partner", group = "Generated")
public final class Blue3TipPartnerAutonomous extends BioBuzzAutoFromFile {
    @Override protected String autoName() { return "red-3-tip-partner"; }
    @Override protected ZenithRobot createRobot() { return new BioBuzzRobot(TurretSubsystem.Alliance.BLUE); }
}
