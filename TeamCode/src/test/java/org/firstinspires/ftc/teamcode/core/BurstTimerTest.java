package org.firstinspires.ftc.teamcode.core;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.util.ArrayList;
import java.util.List;

public class BurstTimerTest {
    private static final double DT = 0.02;

    /** Runs the timer from {@code from} to {@code to} and returns the times it took frames. */
    private static List<Double> run(BurstTimer timer, double from, double to, boolean feeding) {
        List<Double> frames = new ArrayList<>();
        for (double t = from; t < to; t += DT) {
            if (timer.update(t, feeding)) {
                frames.add(t);
            }
        }
        return frames;
    }

    @Test
    public void eightFramesStartingAfterTheDelay() {
        BurstTimer timer = new BurstTimer(0.7, 2, 4);
        List<Double> frames = run(timer, 0, 5, true);
        assertEquals(8, frames.size());
        assertTrue("waits for the Pollen to reach the wheel", frames.get(0) >= 0.7);
        assertTrue(frames.get(7) < 2.7);
        assertEquals(1, timer.burst());
        assertEquals(8, timer.frame());
    }

    @Test
    public void feedingThatStuttersStaysOneBurst() {
        BurstTimer timer = new BurstTimer(0.7, 2, 4);
        int frames = 0;
        for (double t = 0; t < 2.7; t += DT) { // Until this burst ends; later starts are new bursts.
            boolean feeding = ((int) (t / 0.3)) % 2 == 0; // On and off every 0.3 s, like waiting for speed.
            if (timer.update(t, feeding)) {
                frames++;
            }
        }
        assertEquals(8, frames);
        assertEquals(1, timer.burst());
    }

    @Test
    public void theNextFeedAfterABurstStartsAnother() {
        BurstTimer timer = new BurstTimer(0.7, 2, 4);
        run(timer, 0, 1, true);
        run(timer, 1, 3, false);
        List<Double> second = run(timer, 3, 6, true);
        assertEquals(8, second.size());
        assertEquals(2, timer.burst());
        assertTrue(second.get(0) >= 3.7);
    }

    @Test
    public void noFramesWithoutFeeding() {
        assertEquals(0, run(new BurstTimer(0.7, 2, 4), 0, 5, false).size());
    }
}
