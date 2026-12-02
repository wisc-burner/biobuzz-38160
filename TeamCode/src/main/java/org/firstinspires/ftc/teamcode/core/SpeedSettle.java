package org.firstinspires.ftc.teamcode.core;

import java.util.ArrayDeque;

/**
 * Whether the flywheel has held its speed for a while, not just passed through it.
 *
 * Spinning up, the flywheel overshoots by 200+ ticks/s and takes about a second to come back. The
 * shot camera caught Pollen being fed on the way up, launched far too fast, then later ones after
 * the drop. Waiting until it has stayed within tolerance for a short time skips the overshoot.
 */
public final class SpeedSettle {
    private final double seconds;
    /** {time, |speed error|}, oldest first. The oldest is at or before the start of the window. */
    private final ArrayDeque<double[]> samples = new ArrayDeque<>();

    public SpeedSettle(double seconds) {
        this.seconds = seconds;
    }

    /** Call every loop while the flywheel has a target. */
    public void add(double now, double speedError) {
        samples.addLast(new double[] {now, Math.abs(speedError)});
        while (samples.size() > 1) {
            double[] oldest = samples.pollFirst();
            if (samples.peekFirst()[0] > now - seconds) {
                samples.addFirst(oldest); // Still needed to show the window is covered.
                break;
            }
        }
    }

    /** Call when the flywheel stops, so a fresh spin-up has to settle again. */
    public void clear() {
        samples.clear();
    }

    /** True if every reading for the last {@code seconds} was within {@code tolerance}. */
    public boolean settled(double now, double tolerance) {
        if (samples.isEmpty() || now - samples.peekFirst()[0] < seconds) {
            return false;
        }
        for (double[] sample : samples) {
            if (sample[1] > tolerance) {
                return false;
            }
        }
        return true;
    }
}
