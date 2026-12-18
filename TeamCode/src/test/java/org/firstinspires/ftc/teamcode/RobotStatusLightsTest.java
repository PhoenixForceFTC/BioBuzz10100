package org.firstinspires.ftc.teamcode;

import org.horizon36596.simloop.fakehardware.FakeHardwareMap;
import org.horizon36596.simloop.fakehardware.FakeServo;
import org.junit.Test;
import static org.junit.Assert.*;

/** led_status has two documented meanings: competition GREEN = fresh field pose; bench BLUE = camera confirmed. */
public class RobotStatusLightsTest {
    private static FakeServo statusLight(RobotStatusLights lights, FakeHardwareMap map) {
        return map.get(FakeServo.class, RobotStatusLights.HW_STATUS);
    }
    private static RobotStatusLights lights(FakeHardwareMap map) {
        FakeServo intake = new FakeServo(), shooter = new FakeServo(), status = new FakeServo();
        map.register(RobotStatusLights.HW_INTAKE, intake);
        map.register(RobotStatusLights.HW_SHOOTER, shooter);
        map.register(RobotStatusLights.HW_STATUS, status);
        return new RobotStatusLights(map);
    }
    @Test public void competitionGreenMeansFreshFieldPoseEvenWithoutCamera() {
        FakeHardwareMap map = new FakeHardwareMap();
        RobotStatusLights lights = lights(map);
        FakeServo status = statusLight(lights, map);
        // Corner rehome or handoff supplies a fresh field pose without any camera confirmation.
        lights.showReference(true, true, true);
        assertEquals(1500, status.getPulseWidth(), 1); // GREEN
        // No field pose yet: ORANGE, not green.
        lights.showReference(true, true, false);
        assertEquals(1200, status.getPulseWidth(), 1);
        lights.showReference(true, false, true);
        assertEquals(1300, status.getPulseWidth(), 1); // YELLOW homing
        lights.showReference(false, false, true);
        assertEquals(1100, status.getPulseWidth(), 1); // RED fault
    }
    @Test public void benchBlueMeansCameraConfirmedAndOrangeIsOdometryOnly() {
        FakeHardwareMap map = new FakeHardwareMap();
        RobotStatusLights lights = lights(map);
        FakeServo status = statusLight(lights, map);
        lights.showCameraReference(true, true, true);
        assertEquals(1700, status.getPulseWidth(), 1); // BLUE, distinct from competition GREEN
        lights.showCameraReference(true, true, false);
        assertEquals(1200, status.getPulseWidth(), 1); // ORANGE only
        lights.showCameraReference(true, false, true);
        assertEquals(1300, status.getPulseWidth(), 1);
        lights.showCameraReference(false, false, false);
        assertEquals(1100, status.getPulseWidth(), 1);
    }
}
