package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import org.horizon36596.simloop.fakehardware.FakeDigitalChannel;
import org.horizon36596.simloop.fakehardware.FakeHardwareMap;
import org.horizon36596.simloop.fakehardware.FakeMotor;
import org.junit.Test;

import static org.junit.Assert.*;

/**
 * Stage 1 (both linked motors) runs open loop at the default power for loading, run-on, override and shots; motor 1's
 * encoder is telemetry only.
 */
public class TransferStage1SpeedTest {
    private final FakeHardwareMap map = new FakeHardwareMap();
    // Fake top speed 2800 ticks/s = 6000 RPM at 28 ticks/rev (goBILDA 5203 Yellow Jacket, 1:1).
    private final FakeMotor stage1 = new FakeMotor(2800, 10, 28);
    private final FakeMotor motor2 = new FakeMotor(2800, 10, 28); // Linked to stage 1 (2026-11-18).
    private final FakeDigitalChannel full = new FakeDigitalChannel();
    private final TransferSubsystem transfer;

    public TransferStage1SpeedTest() {
        map.register("transfer_motor_1", stage1);
        map.register("transfer_motor_2", motor2);
        map.register("distance_sensor", full);
        full.setSimulatedInputState(false);
        transfer = new TransferSubsystem(map);
    }

    @Test public void stage1LoadsAtFullPowerAndFeedsShotsAtTheDefaultOpenLoop() {
        transfer.update(0, false, false);
        assertOpenLoopPower(TransferSubsystem.FULL_POWER); // Automatic loading uses both linked motors.

        transfer.update(.02, true, false); // Shot feed.
        assertOpenLoopPower(TransferSubsystem.TRANSFER_POWER);

        transfer.update(.03, true, false, true, false, false, true); // Forced shot feed.
        assertOpenLoopPower(TransferSubsystem.FULL_POWER);

        full.setSimulatedInputState(true);
        transfer.update(.04, false, false);
        transfer.update(.04 + TransferSubsystem.FULL_CONFIRM_TIME_SECONDS, false, false);
        assertTrue(transfer.isFull());
        assertOpenLoopPower(TransferSubsystem.FULL_POWER); // Fourth-ball run-on.
        double afterRunOn = .05 + TransferSubsystem.FULL_CONFIRM_TIME_SECONDS + TransferSubsystem.STAGE_1_FULL_RUN_ON_SECONDS;
        transfer.update(afterRunOn, false, false);
        assertEquals(0, stage1.getPower(), 0); // Full: stopped until LOW or a shot.
        assertEquals(0, motor2.getPower(), 0);
        transfer.update(afterRunOn + .02, false, false, true, true);
        assertOpenLoopPower(TransferSubsystem.FULL_POWER); // Intake-forward override past full.
    }

    @Test public void measuredStage1SpeedComesFromItsOwnEncoder() {
        transfer.update(0, false, false);
        for (int i = 1; i <= 100; i++) { stage1.update(.01); transfer.update(i * .01, false, false); }
        assertEquals(6000 * TransferSubsystem.FULL_POWER, transfer.getStage1MeasuredRpm(), 300);
    }

    private void assertOpenLoopPower(double power) {
        assertEquals(DcMotor.RunMode.RUN_WITHOUT_ENCODER, stage1.getMode());
        assertEquals(power, stage1.getPower(), 0);
        assertEquals(DcMotor.RunMode.RUN_WITHOUT_ENCODER, motor2.getMode());
        assertEquals(power, motor2.getPower(), 0);
    }

    @Test public void defaultPowerIsTheTunedValueAndPurgeStaysAtFullReverse() {
        assertEquals(.7, TransferSubsystem.TRANSFER_POWER, 0); // Loaded 4-ball bench tune, December 17, 2026.
        assertEquals(1, TransferSubsystem.FULL_POWER, 0);
        assertEquals(-1, TransferSubsystem.REVERSE_POWER, 0);
        transfer.setTransferPower(.4); // An operator change never weakens the purge.
        transfer.update(0, false, false, true, false, true);
        assertEquals(-1, stage1.getPower(), 0);
        assertEquals(-1, motor2.getPower(), 0);
        transfer.update(.02, true, false);
        assertEquals(.4, stage1.getPower(), 0);
        assertEquals(.4, motor2.getPower(), 0);
    }

    @Test public void competitionPowerStepsStayBetweenTheMinimumAndFullPower() {
        double minimum = TransferSubsystem.MIN_COMPETITION_TRANSFER_POWER, power = TransferSubsystem.TRANSFER_POWER;
        assertEquals(.8, TransferSubsystem.stepTransferPower(power, true, false, minimum), 0);
        assertEquals(.6, TransferSubsystem.stepTransferPower(power, false, true, minimum), 0);
        assertEquals(power, TransferSubsystem.stepTransferPower(power, true, true, minimum), 0);
        for (int i = 0; i < 20; i++) power = TransferSubsystem.stepTransferPower(power, false, true, minimum);
        assertEquals(.3, power, 0);
        for (int i = 0; i < 20; i++) power = TransferSubsystem.stepTransferPower(power, true, false, minimum);
        assertEquals(1, power, 0);
    }
}
