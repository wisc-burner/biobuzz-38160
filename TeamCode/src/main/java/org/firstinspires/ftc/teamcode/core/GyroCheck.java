package org.firstinspires.ftc.teamcode.core;

/**
 * Notices when the IMU stops reporting turns, by comparing it with the drive wheels.
 *
 * At competition, self-driving spun in circles with its heading stuck: it kept turning toward a
 * heading it believed it never reached. A stuck heading also corrupts every camera fix, which is
 * worked out from the heading. Static from the field tiles is a known way to hang the hub's IMU.
 *
 * Each WINDOW_SECONDS it compares the net turn of the two. Wheels slip, so they only judge roughly:
 * if they say the robot turned at least MIN_WHEEL_TURN, the IMU must have seen MIN_SHARE of it.
 * Net turn, not total, so wheel jitter and wiggling cancel out instead of adding up.
 */
public final class GyroCheck {
    private static final double WINDOW_SECONDS = 1;
    private static final double MIN_WHEEL_TURN = Math.toRadians(90);
    private static final double MIN_SHARE = 0.25;

    private boolean hasReading;
    private double windowStart;
    private double wheelsAtStart;
    private double lastYaw;
    private double gyroTurn;
    private boolean stuck;

    /**
     * @param wheelRadians total turn according to the drive encoders, counter-clockwise positive
     * @param rawYaw       IMU yaw in radians, counter-clockwise positive
     */
    public void update(double now, double wheelRadians, double rawYaw) {
        if (!hasReading) {
            hasReading = true;
            startWindow(now, wheelRadians, rawYaw);
            return;
        }
        gyroTurn += Pose2d.wrap(rawYaw - lastYaw);
        lastYaw = rawYaw;
        if (now - windowStart < WINDOW_SECONDS) {
            return;
        }
        double wheelTurn = wheelRadians - wheelsAtStart;
        if (Math.abs(wheelTurn) >= MIN_WHEEL_TURN) {
            stuck = Math.abs(gyroTurn) < MIN_SHARE * Math.abs(wheelTurn);
        } else if (Math.abs(gyroTurn) >= MIN_SHARE * MIN_WHEEL_TURN) {
            stuck = false; // The IMU is clearly following turns again.
        }
        startWindow(now, wheelRadians, rawYaw);
    }

    /** After restarting the IMU: start watching afresh. */
    public void reset() {
        hasReading = false;
        stuck = false;
    }

    /** True if the wheels turned well past what the IMU reported. Clears once the IMU moves again. */
    public boolean stuck() {
        return stuck;
    }

    private void startWindow(double now, double wheelRadians, double rawYaw) {
        windowStart = now;
        wheelsAtStart = wheelRadians;
        lastYaw = rawYaw;
        gyroTurn = 0;
    }
}
