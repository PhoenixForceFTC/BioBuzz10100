package org.firstinspires.ftc.teamcode;

import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

/** Sensor blips, intake-current bumps, shot reset and the full-sensor authority of the intake light estimate. */
public class BallCounterTest {
    /** 20 Hz control loop with a free-run intake current of 0.5 A unless a test says otherwise. */
    private static final class Rig {
        final BallCounter counter = new BallCounter();
        double now;
        void step(boolean sensor, boolean full, boolean feeding, double power, double amps) {
            counter.update(now, sensor, full, feeding, power, amps);
            now += .02;
        }
        void steps(int n, boolean sensor, boolean full, boolean feeding, double power, double amps) {
            for (int i = 0; i < n; i++) step(sensor, full, feeding, power, amps);
        }
        void freeRun(int n) { steps(n, false, false, false, 1, .5); }
    }

    @Test public void eachSensorBlipCountsOneAndFullConfirmsFour() {
        Rig r = new Rig();
        r.freeRun(25); // arm current detection, learn 0.5 A free-run
        for (int ball = 1; ball <= 3; ball++) {
            r.steps(4, true, false, false, 1, .5);
            r.steps(10, false, false, false, 1, .5);
            assertEquals("ball " + ball, ball, r.counter.count());
        }
        r.steps(4, true, false, false, 1, .5); // the fourth ball stays under the sensor
        assertEquals(4, r.counter.count());
        r.steps(30, true, true, false, 1, .5);
        assertEquals(4, r.counter.count());
    }

    @Test public void sensorBlipWithinTheDebounceIsTheSameBall() {
        Rig r = new Rig();
        r.freeRun(25);
        r.steps(4, true, false, false, 1, .5);
        r.steps(3, false, false, false, 1, .5);
        r.steps(4, true, false, false, 1, .5); // rising edge only .06 s after the first
        assertEquals(1, r.counter.count());
        r.steps(12, false, false, false, 1, .5);
        r.steps(4, true, false, false, 1, .5); // a real second ball after the debounce
        assertEquals(2, r.counter.count());
    }

    @Test public void aCurrentBumpCountsWhenTheSensorMissesTheBall() {
        Rig r = new Rig();
        r.freeRun(25);
        assertEquals(0, r.counter.count());
        r.steps(10, false, false, false, 1, 3.0); // a ball squeezes the intake
        assertEquals(1, r.counter.count());
        assertEquals("current", r.counter.lastEvent());
        r.freeRun(15);
        r.steps(10, false, false, false, 1, 3.0);
        assertEquals(2, r.counter.count());
        r.freeRun(50); // free-run current must not keep counting
        assertEquals(2, r.counter.count());
    }

    @Test public void oneBallFromSensorAndCurrentCountsOnce() {
        Rig r = new Rig();
        r.freeRun(25);
        r.steps(6, false, false, false, 1, 3.0); // current sees the ball first
        r.steps(4, true, false, false, 1, 3.0);  // then the sensor blips for the same ball
        r.steps(10, false, false, false, 1, .5);
        assertEquals(1, r.counter.count());
        assertEquals(1, r.counter.sensorBalls());
        assertEquals(1, r.counter.currentBalls());
    }

    @Test public void feedResetsAndWaitsForTheSensorToGoLow() {
        Rig r = new Rig();
        r.freeRun(25);
        r.steps(4, true, false, false, 1, .5);
        r.steps(30, true, true, false, 1, .5);
        assertEquals(4, r.counter.count());

        r.step(true, true, true, .0, .5); // shot starts while the fourth ball holds the sensor HIGH
        assertEquals(0, r.counter.count());
        assertTrue(r.counter.masked());
        assertEquals("shot", r.counter.lastEvent());

        r.steps(5, true, true, true, .0, 3.0); // nothing counts while feeding
        assertEquals(0, r.counter.count());
        r.steps(5, false, true, true, .0, .5); // the outgoing ball clears the sensor
        assertFalse(r.counter.masked());
        r.steps(5, true, true, true, .0, .5); // still feeding: a blip is not a new ball
        assertEquals(0, r.counter.count());
        r.steps(5, false, false, false, 1, .5); // shot over, intake resumes
        assertEquals(0, r.counter.count());
        r.steps(5, true, false, false, 1, .5); // a new ball after the shot
        assertEquals(1, r.counter.count());
    }

    @Test public void aStuckHighAfterTheShotIsIgnoredUntilLow() {
        Rig r = new Rig();
        r.freeRun(25);
        r.steps(4, true, false, false, 1, .5);
        r.step(true, true, true, 0, .5);
        assertTrue(r.counter.masked());
        r.steps(40, true, true, false, 0, .5); // feed ends but the sensor stays HIGH
        assertEquals(0, r.counter.count());
        r.step(false, false, false, 1, .5); // real space appears
        assertFalse(r.counter.masked());
        r.steps(5, true, false, false, 1, .5);
        assertEquals(1, r.counter.count());
    }

    @Test public void reverseNeverCountsAndDropsACurrentOnlyBall() {
        Rig r = new Rig();
        r.freeRun(25);
        r.steps(10, false, false, false, 1, 3.0); // one ball gripped, sensor never saw it
        assertEquals(1, r.counter.count());
        r.steps(5, false, false, false, -1, 3.0); // pushed back out
        assertEquals(0, r.counter.count());
        r.steps(10, true, false, false, -1, .5); // a sensor blip while reversing is not a new ball
        assertEquals(0, r.counter.count());
        r.freeRun(25);
        r.steps(10, false, false, false, 1, 3.0);
        assertEquals(1, r.counter.count());
    }

    @Test public void baselineIgnoresStartupInrushAndFollowsFreeRun() {
        Rig r = new Rig();
        r.steps(10, false, false, false, 1, 4.0); // inrush during the arm window
        assertEquals(0, r.counter.count());
        assertTrue(Double.isNaN(r.counter.baselineAmps()));
        r.steps(10, false, false, false, 1, .6); // armed: first free-run sample becomes the baseline
        assertEquals(0, r.counter.count());
        assertEquals(.6, r.counter.baselineAmps(), 1e-9);
        r.steps(20, false, false, false, 1, .6);
        assertEquals(.6, r.counter.baselineAmps(), 1e-6);
        r.steps(5, false, false, false, 1, 2.0); // 1.4 A above free-run, above the 1.5 A floor
        assertEquals(1, r.counter.count());
    }

    @Test public void countNeverExceedsQueueCapacity() {
        Rig r = new Rig();
        r.freeRun(25);
        for (int i = 0; i < 8; i++) {
            r.steps(4, true, false, false, 1, .5);
            r.steps(12, false, false, false, 1, .5);
        }
        assertEquals(BallCounter.CAPACITY, r.counter.count());
    }
}
