package org.firstinspires.ftc.teamcode;

import org.junit.Test;
import static org.junit.Assert.*;

public class CompetitionFeedControllerTest {
    @Test public void competitionFeedIsContinuousOnlyWithNoStaggeredTimingBlockers() {
        CompetitionFeedController c = new CompetitionFeedController();
        FiringCoordinator f = CompetitionFeedController.firing();
        assertTrue(c.continuous());
        // Gate delay is the Axon MINI+ 6 V rated 100-degree travel plus the 0.10 s pause after open;
        // feed and recovery stay as tuned.
        assertEquals(GateSubsystem.FEED_DELAY_AFTER_OPEN_COMMAND_SECONDS, f.gateTravelSeconds, 0);
        assertEquals(0.25, f.gateTravelSeconds, 0);
        assertEquals(0.20, f.feedWindowSeconds, 0);
        assertEquals(0.0, f.recoverySeconds, 0);
        assertEquals(f.gateTravelSeconds, ShootingConfiguration.firing().gateTravelSeconds, 0);
        assertEquals(f.feedWindowSeconds, ShootingConfiguration.firing().feedWindowSeconds, 0);
        assertEquals(f.recoverySeconds, ShootingConfiguration.firing().recoverySeconds, 0);
        // Manual feed: the gate opens first, the transfer starts after the gate delay, and no timed
        // window ever ends the feed.
        for (int i = 0; i <= 300; i++) {
            double now = i * .01;
            step(c, f, now, true, false);
            assertTrue(f.gateOpen() || f.feeding());
            assertTrue(f.continuous());
            boolean feeding = now >= f.gateTravelSeconds;
            assertEquals(feeding, f.feeding());
            assertEquals(feeding, c.feedStage1(now, f));
            assertEquals(feeding, c.feedTransfers(f, false));
            assertFalse(c.closedGateStage1(f));
        }
    }

    @Test public void continuousHonorsInhibitReleaseAndAutomaticReadiness() {
        CompetitionFeedController c = new CompetitionFeedController();
        FiringCoordinator f = CompetitionFeedController.firing();
        step(c, f, 0, true, false);
        assertTrue(f.gateOpen());
        assertFalse(f.feeding());
        step(c, f, .26, true, false);
        assertTrue(f.feeding());
        step(c, f, .27, true, true);
        assertFalse(f.gateOpen());
        assertFalse(c.feedStage1(.27, f));
        step(c, f, .28, false, false);
        assertEquals(FiringCoordinator.State.IDLE, f.state());
        step(c, f, .29, true, false);
        assertTrue(f.gateOpen());
        assertFalse(f.feeding());
        step(c, f, .29 + f.gateTravelSeconds, true, false);
        assertTrue(f.feeding());

        // Automatic shots still need valid tracking held READY_STABLE_SECONDS, then open the gate and
        // feed after the gate delay.
        double autoStart = 2.0;
        c.updateSelection(autoStart, f);
        f.update(autoStart, true, false, false, false, false, false, false, "Uncalibrated");
        assertFalse(f.gateOpen());
        assertFalse(c.feedStage1(autoStart, f));
        f.update(3, true, false, false, false, true, true, true, "");
        assertFalse(f.gateOpen());
        double gateAt = 3 + f.stableSeconds + .01;
        f.update(gateAt, true, false, false, false, true, true, true, "");
        assertTrue(f.gateOpen());
        assertFalse(f.feeding());
        f.update(gateAt + f.gateTravelSeconds, true, false, false, false, true, true, true, "");
        assertTrue(f.feeding());
        assertTrue(c.feedTransfers(f, false));
        f.update(5, true, false, false, false, true, true, true, "");
        assertTrue(f.feeding()); // No timed window ends a continuous automatic feed.
        f.update(5.01, true, false, false, false, true, false, false, "RPM dropped");
        assertFalse(f.feeding());
        assertFalse(c.feedStage1(5.01, f));
        assertFalse(c.feedTransfers(f, false));
        assertFalse(c.closedGateStage1(f)); // Tracking-loss recovery never runs closed-gate transfers.
    }

    private void step(CompetitionFeedController c, FiringCoordinator f, double now, boolean manual, boolean inhibit) {
        c.updateSelection(now, f);
        // Manual feeding bypasses shot readiness.
        f.update(now, false, manual, inhibit, false, false, false, false, "Not ready");
        c.feedStage1(now, f);
    }
}
