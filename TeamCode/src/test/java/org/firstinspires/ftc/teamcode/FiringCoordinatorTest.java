package org.firstinspires.ftc.teamcode;

import org.junit.Test;
import static org.junit.Assert.*;
import static org.firstinspires.ftc.teamcode.ControllerFixtures.*;

public class FiringCoordinatorTest {
    @Test public void configuredCycleWaitsRatedGateTravelAfterGateCommandAndFeedsTwoTenths() {
        FiringCoordinator f = ShootingConfiguration.firing();
        TransferController transfer = new TransferController();
        transfer.update(0, false, false, false);
        assertEquals(TransferSubsystem.TRANSFER_POWER, transfer.stage1(), 0);

        update(f, 1, true, true, true);
        double opened = 1 + f.stableSeconds + .01;
        update(f, opened, true, true, true);
        assertTrue(f.gateOpen());
        // The transfer waits the Axon MINI+ 6 V rated 100-degree travel (0.15 s) plus the 0.10 s pause after open.
        assertEquals(GateSubsystem.FEED_DELAY_AFTER_OPEN_COMMAND_SECONDS, f.gateTravelSeconds, 0);
        double delay = f.gateTravelSeconds;
        update(f, opened + delay - .001, true, true, true);
        transfer.update(opened + delay - .001, false, f.feeding(), true);
        assertTrue(f.gateOpen());
        assertFalse(f.feeding());
        assertEquals(0, transfer.stage1(), 0);

        double feeding = opened + delay + .001;
        update(f, feeding, true, true, true);
        transfer.update(feeding, true, f.feeding(), true);
        assertTrue(f.feeding());
        assertEquals(TransferSubsystem.TRANSFER_POWER, transfer.stage1(), 0);
        // The gate and the transfer stay active through the 0.20-second feed window.
        update(f, feeding + .15, true, true, true);
        transfer.update(feeding + .15, true, f.feeding(), true);
        assertTrue(f.gateOpen());
        assertTrue(f.feeding());
        assertEquals(TransferSubsystem.TRANSFER_POWER, transfer.stage1(), 0);
        update(f, feeding + f.feedWindowSeconds - .01, true, true, true);
        assertTrue(f.feeding());

        double recovery = feeding + f.feedWindowSeconds + .01;
        update(f, recovery, true, true, true);
        transfer.update(recovery, false, f.feeding(), true);
        assertEquals(FiringCoordinator.State.RECOVERY, f.state());
        assertFalse(f.gateOpen());
        assertTrue(f.closedGateStage1());
        assertEquals(0, transfer.stage1(), 0);
        // No recovery pause: the next update goes straight to the readiness wait, gate still closed.
        update(f, recovery + .001, true, true, true);
        assertEquals(FiringCoordinator.State.PREPARING, f.state());
        assertTrue(f.closedGateStage1());

        // Releasing the shot request restores stage 1 loading.
        f.update(recovery + .002, false, false, false, false, true, true, true, "");
        assertFalse(f.closedGateStage1());
        transfer.update(recovery + .002, false, f.feeding(), false);
        assertEquals(TransferSubsystem.TRANSFER_POWER, transfer.stage1(), 0);
    }

    private FiringCoordinator f() { return new FiringCoordinator(.2,.1,.15,.3,.1); }
    private void update(FiringCoordinator f,double now,boolean valid,boolean tight,boolean loose) {
        f.update(now,true,false,false,false,valid,tight,loose,"Invalid synthetic solution");
    }
    @Test public void stableReadinessGateTravelFeedingAndRpmRecovery() {
        FiringCoordinator f=f(); update(f,0,true,true,true); assertFalse(f.gateOpen());
        update(f,.11,true,true,true); assertTrue(f.gateOpen()); assertFalse(f.feeding());
        update(f,.32,true,true,true); assertTrue(f.feeding()); assertEquals(1,f.feedAttempts());
        update(f,.36,true,false,false); assertFalse(f.feeding()); assertFalse(f.gateOpen());
        assertEquals(FiringCoordinator.State.RECOVERY,f.state()); assertTrue(f.ballMayBeCommitted());
        update(f,.7,true,true,true); update(f,.71,true,true,true); update(f,.82,true,true,true);
        assertEquals(FiringCoordinator.State.GATE_OPENING,f.state());
    }
    @Test public void staleOrInvalidImmediatelyStopsFurtherFeedingAndInhibitWins() {
        FiringCoordinator f=f(); update(f,0,true,true,true); update(f,.11,true,true,true); update(f,.32,true,true,true);
        update(f,.33,false,true,true); assertFalse(f.feeding()); assertEquals(FiringCoordinator.State.INHIBITED,f.state());
        f.update(.4,true,true,true,false,true,true,true,""); assertFalse(f.gateOpen());
        assertEquals("Operator feed inhibit",f.reason());
    }
    @Test public void overridePriorityAndHysteresisAreDeterministic() {
        FiringCoordinator f=f();
        f.update(0,true,false,false,true,true,true,true,""); assertFalse(f.gateOpen());
        f.update(.1,true,true,false,true,false,false,false,"invalid"); assertTrue(f.gateOpen());
        f.update(.31,true,true,false,true,false,false,false,"invalid"); assertTrue(f.feeding());
        f.stop(.32); assertFalse(f.feeding()); assertFalse(f.gateOpen());
        f=f(); update(f,0,true,true,true); update(f,.11,true,true,true); update(f,.15,true,false,true);
        assertTrue(f.gateOpen()); // Entry tolerance differs from retention tolerance.
    }
    @Test public void currentPoseSolutionMayFeedDuringMotionAndStopsOnInvalidTarget() {
        FiringCoordinator f=f(); boolean sawFeed=false;
        for(int i=0;i<100;i++) {
            double now=1+i*.01;
            ShotPlanner.Solution s=planner(mount()).solve(now,pose(now,0,0,0,0,.4,0),goal(2,0),profile());
            assertTrue(s.reason,s.valid); assertEquals(0,s.yaw,0);
            boolean angleReady = ShotReadiness.angleReady(2.9);
            update(f,now,i<60 && s.valid,angleReady,angleReady); sawFeed|=f.feeding();
            if(i>=60) assertFalse(f.feeding());
        }
        assertTrue(sawFeed); assertTrue(f.feedAttempts()>0);
    }
    /** READY already covered 0.15 s of continuous tight checks, so pressing LT opens the gate in that loop. */
    @Test public void continuousTightHistoryLetsTheShotStartWithoutASecondStableWait() {
        CompetitionFeedController controller = new CompetitionFeedController();
        FiringCoordinator ready = controller.firing();
        controller.updateSelection(0.0, ready);
        ready.setContinuousTightSince(0.0);
        ready.update(0.20, true, false, false, false, true, true, true, "");
        assertTrue(ready.gateOpen());
        assertFalse(ready.feeding());
        ready.update(0.20 + ready.gateTravelSeconds, true, false, false, false, true, true, true, "");
        assertTrue(ready.feeding());
        // Without that prior interval (for example after a tracking loss) the 0.15 s wait still applies.
        FiringCoordinator fresh = controller.firing();
        controller.updateSelection(0.20, fresh);
        fresh.update(0.20, true, false, false, false, true, true, true, "");
        assertFalse(fresh.gateOpen());
        fresh.update(0.34, true, false, false, false, true, true, true, "");
        assertFalse(fresh.feeding());
        fresh.update(0.36, true, false, false, false, true, true, true, "");
        assertTrue(fresh.gateOpen());
        assertFalse(fresh.feeding());
        fresh.update(0.36 + fresh.gateTravelSeconds, true, false, false, false, true, true, true, "");
        assertTrue(fresh.feeding());
    }
    @Test public void manualFeedStaysContinuousAndAutoMustRequalifyAfterOverride() {
        FiringCoordinator f=ShootingConfiguration.firing(); f.update(0,true,true,false,false,true,true,true,"");
        assertTrue(f.gateOpen());
        double delay = f.gateTravelSeconds;
        f.update(delay-.001,true,true,false,false,true,true,true,""); assertFalse(f.feeding());
        f.update(delay+.001,true,true,false,false,true,true,true,""); assertTrue(f.feeding());
        f.update(1,true,true,false,false,true,true,true,""); assertTrue(f.feeding());
        f.update(1.01,true,false,false,false,true,true,true,""); assertFalse(f.feeding()); assertFalse(f.gateOpen());
        f.update(1.01+f.stableSeconds+.01,true,false,false,false,true,true,true,""); assertTrue(f.gateOpen());
    }
}
