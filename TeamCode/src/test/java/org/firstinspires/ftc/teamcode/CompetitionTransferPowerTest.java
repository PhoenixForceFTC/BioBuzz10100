package org.firstinspires.ftc.teamcode;

import org.horizon36596.simloop.fakehardware.FakeDigitalChannel;
import org.horizon36596.simloop.fakehardware.FakeHardwareMap;
import org.horizon36596.simloop.fakehardware.FakeMotor;
import org.horizon36596.simloop.fakehardware.FakeServo;
import org.junit.Test;

import static org.junit.Assert.*;

/** Transfer power through the arbitration shared by both competition TeleOps, planner autos and Zenith autos. */
public class CompetitionTransferPowerTest {
    private static final double SHOT_POWER = .5; // Operator-adjusted, so it differs from both defaults.

    private final FakeMotor motor1 = new FakeMotor(2800, 10, 28), motor2 = new FakeMotor(2800, 10, 28);
    private final CompetitionShotPipeline pipeline = new CompetitionShotPipeline();
    private final CompetitionShotPipeline.Request request = new CompetitionShotPipeline.Request();
    private final FiringCoordinator firing = CompetitionFeedController.firing();
    private final GateSubsystem gate;
    private final TransferSubsystem transfer;
    private final IntakeSubsystem intake;
    private double now;

    public CompetitionTransferPowerTest() {
        FakeHardwareMap map = new FakeHardwareMap();
        FakeDigitalChannel full = new FakeDigitalChannel();
        full.setSimulatedInputState(false);
        map.register("transfer_motor_1", motor1);
        map.register("transfer_motor_2", motor2);
        map.register("distance_sensor", full);
        map.register("intake_motor", new FakeMotor(2590, 10, 28));
        map.register("gate_servo", new FakeServo());
        gate = new GateSubsystem(map, () -> now);
        transfer = new TransferSubsystem(map);
        intake = new IntakeSubsystem(map);
        transfer.setTransferPower(SHOT_POWER);
    }

    @Test public void loadingIsFullPowerAutomaticShotsUseTheShotPowerAndForcedShotsAreFullPower() {
        for (boolean readSensors : new boolean[]{true, false}) { // TeleOp and autonomous entry points.
            run(.1, readSensors);
            assertPower(TransferSubsystem.FULL_POWER);

            request.automaticFeed = true;
            run(1, readSensors);
            assertTrue(firing.feeding());
            assertPower(SHOT_POWER);

            request.manualFeed = true; // Forcing a shot while RT + LT are still held.
            run(1, readSensors);
            assertTrue(firing.feeding());
            assertPower(TransferSubsystem.FULL_POWER);

            request.automaticFeed = false;
            run(1, readSensors);
            assertPower(TransferSubsystem.FULL_POWER);

            request.inhibit = true; // GP2 LT still wins over a forced shot.
            run(.1, readSensors);
            assertPower(0);

            request.inhibit = request.manualFeed = false;
            run(.1, readSensors);
            assertPower(TransferSubsystem.FULL_POWER);
        }
    }

    private void run(double seconds, boolean readSensors) {
        for (double end = now + seconds; now < end; now += .02) {
            pipeline.beginLoop(now, firing);
            firing.update(now, request.automaticFeed, request.manualFeed, request.inhibit, false, true, true, true, "");
            pipeline.feed(now, firing, gate, transfer, intake, request, readSensors);
        }
    }

    private void assertPower(double expected) {
        assertEquals(expected, motor1.getPower(), 0);
        assertEquals(expected, motor2.getPower(), 0);
    }
}
