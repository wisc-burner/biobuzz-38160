package org.firstinspires.ftc.teamcode.core;

import org.firstinspires.ftc.teamcode.Constants;

/**
 * Spots each Pollen leaving by the dip it puts in the flywheel's speed.
 *
 * The dip is measured from the last steady speed rather than the target, so the target creeping up
 * as the robot drives back does not look like a shot. Only dips while the feeder runs count: the
 * flywheel settling after an overshoot dips too, and was logged as shots that never happened.
 */
public final class ShotDetector {
    /** A Pollen can reach the wheel just after the feeder stops. */
    private static final double FEED_GRACE_SECONDS = 0.5;

    private boolean armed;
    private double launchVelocity;
    private double lastFed = Double.NEGATIVE_INFINITY;

    /**
     * Call once per loop. True on the loop a shot is seen.
     *
     * @param feeding whether the feeder is pushing Pollen in right now
     */
    public boolean update(double now, double target, double velocity, boolean feeding) {
        if (feeding) {
            lastFed = now;
        }
        if (target <= 0) {
            armed = false;
            return false;
        }
        // Speed reads in coarse steps, so allow half a step on top of the tolerance.
        if (Math.abs(velocity - target) <= Constants.TELEOP_VELOCITY_TOLERANCE + Constants.FLYWHEEL_READING_STEP / 2) {
            armed = true;
            launchVelocity = velocity;
            return false;
        }
        boolean fedRecently = now - lastFed <= FEED_GRACE_SECONDS;
        if (armed && fedRecently && velocity <= launchVelocity - Constants.SHOT_DIP_TICKS_PER_SEC) {
            armed = false; // Wait for the flywheel to recover before counting another.
            return true;
        }
        return false;
    }

    /** Flywheel speed just before the last shot, in ticks/s. */
    public double launchVelocity() {
        return launchVelocity;
    }
}
