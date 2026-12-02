package org.firstinspires.ftc.teamcode.core;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class SpeedSettleTest {
    private static final double DT = 0.02;
    private static final double TOLERANCE = 13;

    /** The shot camera's spin-up: through the target, up to +240, back down over about a second. */
    private static double overshootError(double t) {
        if (t < 0.3) return -1300 * (1 - t / 0.3);             // Spinning up from rest.
        if (t < 0.5) return 240 * (t - 0.3) / 0.2;             // Through the target and on up.
        if (t < 1.5) return 240 * (1.5 - t);                   // Back down.
        return 0;
    }

    @Test
    public void passingThroughOnTheWayUpIsNotSettled() {
        SpeedSettle settle = new SpeedSettle(0.25);
        double firstSettled = Double.NaN;
        for (double t = 0; t < 3; t += DT) {
            settle.add(t, overshootError(t));
            if (Double.isNaN(firstSettled) && settle.settled(t, TOLERANCE)) {
                firstSettled = t;
            }
        }
        assertTrue("fed during the overshoot at " + firstSettled, firstSettled > 1.5);
        assertTrue("waited far too long: " + firstSettled, firstSettled < 1.8);
    }

    @Test
    public void alreadySteadyMeansNoExtraWait() {
        SpeedSettle settle = new SpeedSettle(0.25);
        for (double t = 0; t < 2; t += DT) {
            settle.add(t, (t * 1000) % 20 - 10); // The hub reads in steps of 20: always within 10.
        }
        assertTrue(settle.settled(2, TOLERANCE));
    }

    @Test
    public void coarseReadingsAroundTheTargetSettle() {
        // Target 1274: the hub only reads 1260 or 1280 (14 and 6 off). Shooter allows half a step.
        SpeedSettle settle = new SpeedSettle(0.25);
        double t = 0;
        for (int i = 0; t < 1; t += DT, i++) {
            settle.add(t, (i % 3 == 0 ? 1260 : 1280) - 1274);
        }
        assertTrue(settle.settled(t, TOLERANCE + 20 / 2.0));
        assertFalse("the bug: never settles without the allowance", settle.settled(t, TOLERANCE));
    }

    @Test
    public void oneBadReadingRestartsTheWait() {
        SpeedSettle settle = new SpeedSettle(0.25);
        double t = 0;
        for (; t < 1; t += DT) {
            settle.add(t, 0);
        }
        settle.add(t, 40);
        assertFalse(settle.settled(t, TOLERANCE));
        for (t += DT; t < 1.2; t += DT) {
            settle.add(t, 0);
            assertFalse(settle.settled(t, TOLERANCE));
        }
        for (; t < 1.4; t += DT) {
            settle.add(t, 0);
        }
        assertTrue(settle.settled(t, TOLERANCE));
    }

    @Test
    public void clearingStartsOver() {
        SpeedSettle settle = new SpeedSettle(0.25);
        for (double t = 0; t < 1; t += DT) {
            settle.add(t, 0);
        }
        settle.clear();
        settle.add(1, 0);
        assertFalse(settle.settled(1, TOLERANCE));
    }
}
