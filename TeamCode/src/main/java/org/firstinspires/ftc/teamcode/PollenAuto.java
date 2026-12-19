package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import org.horizon36596.zenith.ivy.ZenithRobot;

/** Diagnostic collection experiment, deliberately separate from the match routines. Archived: to restore it, move its JSON from autos/old to autos/, remove @Disabled and deploy. */
@Disabled
@Autonomous(name = "Test: Pollen Navigation (Pedro + Ivy)", group = "Test")
public final class PollenAuto extends BioBuzzAutoFromFile {
    @Override protected String autoName() { return "pollen-navigation-test"; }
    @Override protected ZenithRobot createRobot() { return BioBuzzRobot.pollenTest(); }
}
