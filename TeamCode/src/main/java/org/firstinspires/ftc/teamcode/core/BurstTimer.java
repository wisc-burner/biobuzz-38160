package org.firstinspires.ftc.teamcode.core;

/**
 * Decides when to grab camera frames around a shot: when the feeder starts, wait a moment for the
 * Pollen to reach the flywheel, then take frames at a steady rate for a while. Feeding that starts
 * and stops again during a burst belongs to the same burst.
 */
public final class BurstTimer {
    private final double delay;
    private final double duration;
    private final double interval;

    private boolean wasFeeding;
    private double end = Double.NEGATIVE_INFINITY;
    private double nextFrame;
    private int burst;
    private int frame;

    public BurstTimer(double delaySeconds, double seconds, double framesPerSecond) {
        delay = delaySeconds;
        duration = seconds;
        interval = 1 / framesPerSecond;
    }

    /** @return true if a frame should be taken now */
    public boolean update(double now, boolean feeding) {
        boolean started = feeding && !wasFeeding;
        wasFeeding = feeding;
        if (started && now >= end) {
            burst++;
            frame = 0;
            nextFrame = now + delay;
            end = nextFrame + duration;
        }
        if (now < nextFrame || nextFrame >= end - 1e-9) {
            return false;
        }
        frame++;
        // A slow loop takes one frame late rather than several at once.
        nextFrame = Math.max(nextFrame + interval, now + interval / 2);
        return true;
    }

    /** Which burst the last frame belongs to, counting from 1. */
    public int burst() {
        return burst;
    }

    /** The last frame's number within its burst, counting from 1. */
    public int frame() {
        return frame;
    }
}
