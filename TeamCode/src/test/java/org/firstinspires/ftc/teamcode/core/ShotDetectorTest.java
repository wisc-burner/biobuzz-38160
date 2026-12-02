package org.firstinspires.ftc.teamcode.core;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class ShotDetectorTest {
    private static final double TARGET = 1200;
    private double now;

    private boolean update(ShotDetector detector, double target, double velocity, boolean feeding) {
        now += 0.02;
        return detector.update(now, target, velocity, feeding);
    }

    @Test
    public void spinningUpIsNotAShot() {
        ShotDetector detector = new ShotDetector();
        for (double v = 0; v < TARGET; v += 50) {
            assertFalse(update(detector, TARGET, v, true));
        }
    }

    @Test
    public void eachDipCountsOnce() {
        ShotDetector detector = new ShotDetector();
        int shots = 0;
        for (int pollen = 0; pollen < 3; pollen++) {
            double[] speeds = {1195, 1205, 1150, 1080, 1060, 1100, 1150, 1190, 1200};
            for (double v : speeds) {
                if (update(detector, TARGET, v, true)) {
                    shots++;
                    assertEquals(1205, detector.launchVelocity(), 1e-9);
                }
            }
        }
        assertEquals(3, shots);
    }

    @Test
    public void targetCreepingUpIsNotAShot() {
        ShotDetector detector = new ShotDetector();
        update(detector, TARGET, TARGET, true);
        // Backing away raises the target faster than the flywheel follows.
        for (double target = TARGET; target <= 1300; target += 10) {
            assertFalse(update(detector, target, TARGET + (target - TARGET) / 2, true));
        }
    }

    @Test
    public void aDipWithoutFeedingIsNotAShot() {
        ShotDetector detector = new ShotDetector();
        // Settling after an overshoot, nothing fed: through the target, then a dip below it.
        double[] speeds = {1500, 1400, 1300, 1200, 1100, 1060, 1120, 1200};
        for (double v : speeds) {
            assertFalse(update(detector, TARGET, v, false));
        }
    }

    @Test
    public void aDipJustAfterLettingGoStillCounts() {
        ShotDetector detector = new ShotDetector();
        update(detector, TARGET, TARGET, true);
        update(detector, TARGET, 1195, false); // Driver let go as the Pollen went in.
        assertTrue(update(detector, TARGET, 1150, false));
    }

    @Test
    public void aSmallRealDipCounts() {
        ShotDetector detector = new ShotDetector();
        update(detector, TARGET, 1200, true);
        assertTrue("a 50 dip reads as 40 in steps of 20", update(detector, TARGET, 1160, true));
    }

    @Test
    public void stoppingTheFlywheelIsNotAShot() {
        ShotDetector detector = new ShotDetector();
        update(detector, TARGET, TARGET, true);
        assertFalse(update(detector, 0, 900, true));
    }
}
