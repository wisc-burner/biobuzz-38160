package org.firstinspires.ftc.teamcode.core;

/**
 * Cleans up the Control Hub IMU's yaw.
 *
 * Why: the BHI260 IMU sometimes answers with all zeros. The SDK then logs "Failed to retrieve
 * valid quaternion" and quietly returns "no rotation" (with acquisition time 0) as if it were a
 * real reading. A single bad read happens now and then, even at home. But three times on the
 * competition field (Nov 21) every read failed from some moment until the OpMode ended: the chip
 * had evidently reset and lost the sensor setup that the SDK only does in initialize(), and the
 * SDK never redoes it. The heading froze and self-driving spun or drove blind.
 *
 * So: a failed read is ignored and the last good yaw held. If reads keep failing, the caller
 * re-initializes the IMU, and once its readings have settled they are lined up with the last good
 * one, so the heading carries on without a jump.
 *
 * Junk matters too. As the chip dies it can send a few readings that are not all zeros, so the SDK
 * passes them on. Taken as real, they left the heading 155-160 deg off after restarts (13:26, 13:46
 * runs), and once left a bad level reference that stopped every later restart from settling (14:26
 * match: 10 restarts, heading frozen 86 s). So outside a restart, a reading that tilts away from
 * the robot's usual pitch and roll, or turns faster than the robot can, is treated as failed.
 *
 * After a restart it waits for SETTLE_READS reads in a row that agree with each other and are as
 * level as usual, and lines up on the last of them. If the level reference itself is wrong, a run
 * of TRUST_AFTER_READS self-consistent reads is accepted anyway and becomes the new reference.
 */
public final class ImuGuard {
    /** About 0.1 s of failed reads: far more than the odd glitch, and a short blind spell. */
    static final int FAILED_READS_TO_RESTART = 10;
    /** If a restart does not help, do not hammer the IMU with more. */
    static final double SECONDS_BETWEEN_RESTARTS = 1.0;
    static final int SETTLE_READS = 5;
    /** This many self-consistent reads after a restart are real, level or not. */
    static final int TRUST_AFTER_READS = 20;
    /** Reads this far apart, or tilted this far from usual, are not settled (or are junk). */
    private static final double SETTLE_TOLERANCE = Math.toRadians(10);
    /** Faster than the robot can turn, with room for a slow loop. */
    private static final double MAX_YAW_RATE = Math.toRadians(900);
    private static final double YAW_SLACK = Math.toRadians(5);
    /** How quickly the usual pitch and roll follow accepted readings. */
    private static final double LEVEL_SMOOTHING = 0.05;

    private double offset;
    private double lastGood;
    private boolean settling;
    private int settledReads;
    private double previousRaw;
    private double levelPitch;
    private double levelRoll;
    private boolean haveLevel;
    private double lastTime = Double.NaN;
    private long rejectedReads;
    private int failedInARow;
    private double lastRestart = Double.NEGATIVE_INFINITY;
    private int restarts;
    private long failedReads;

    /** Same as {@link #update(double, boolean, double, double, double)} without pitch, roll or time. */
    public double update(boolean valid, double rawYaw) {
        return update(Double.NaN, valid, rawYaw, 0, 0);
    }

    /** Same as {@link #update(double, boolean, double, double, double)} without time. */
    public double update(boolean valid, double rawYaw, double pitch, double roll) {
        return update(Double.NaN, valid, rawYaw, pitch, roll);
    }

    /**
     * @param valid  false when the SDK reported a failed read (acquisition time 0)
     * @param rawYaw the SDK's yaw in radians, ignored when not valid
     * @param pitch  the SDK's pitch in radians, used to tell settled reads after a restart
     * @param roll   the SDK's roll in radians, likewise
     * @param now    seconds, for spotting impossible turns; NaN skips that check
     * @return the yaw to use, in radians
     */
    public double update(double now, boolean valid, double rawYaw, double pitch, double roll) {
        if (!valid) {
            failedInARow++;
            failedReads++;
            return lastGood;
        }
        boolean level = !haveLevel || (Math.abs(Pose2d.wrap(pitch - levelPitch)) < SETTLE_TOLERANCE
                && Math.abs(Pose2d.wrap(roll - levelRoll)) < SETTLE_TOLERANCE);
        if (settling) {
            failedInARow = 0; // It is answering again.
            boolean agrees = settledReads == 0
                    || Math.abs(Pose2d.wrap(rawYaw - previousRaw)) < SETTLE_TOLERANCE;
            settledReads = agrees ? settledReads + 1 : 1;
            previousRaw = rawYaw;
            boolean settled = settledReads >= SETTLE_READS && level;
            boolean trustAnyway = settledReads >= TRUST_AFTER_READS;
            if (!settled && !trustAnyway) {
                return lastGood;
            }
            if (!level) {
                haveLevel = false; // The old reference was junk; start a new one from here.
            }
            // A restarted IMU counts from a new zero; carry on from where the heading was.
            offset = lastGood - rawYaw;
            settling = false;
        } else {
            double turned = Math.abs(Pose2d.wrap(rawYaw + offset - lastGood));
            boolean possible = Double.isNaN(now) || Double.isNaN(lastTime)
                    || turned <= MAX_YAW_RATE * (now - lastTime) + YAW_SLACK;
            if (!level || !possible) {
                // Junk the SDK did not catch. Treat it like a failed read.
                rejectedReads++;
                failedInARow++;
                return lastGood;
            }
            failedInARow = 0;
        }
        if (haveLevel) {
            levelPitch += LEVEL_SMOOTHING * Pose2d.wrap(pitch - levelPitch);
            levelRoll += LEVEL_SMOOTHING * Pose2d.wrap(roll - levelRoll);
        } else {
            levelPitch = pitch;
            levelRoll = roll;
            haveLevel = true;
        }
        lastTime = now;
        lastGood = Pose2d.wrap(rawYaw + offset);
        return lastGood;
    }

    /** Readings that were not all zeros but could not be real. */
    public long rejectedReads() {
        return rejectedReads;
    }

    /** True from a restart until the IMU's readings have settled and been lined up. */
    public boolean settling() {
        return settling;
    }

    /** True if the IMU has stopped answering and it is time to re-initialize it. */
    public boolean shouldRestart(double now) {
        return failedInARow >= FAILED_READS_TO_RESTART && now - lastRestart >= SECONDS_BETWEEN_RESTARTS;
    }

    /** Call when starting a re-initialization. Until it is done, use {@link #held}. */
    public void restarting(double now) {
        lastRestart = now;
        restarts++;
        failedInARow = 0;
        settling = true;
        settledReads = 0;
    }

    /** The last good yaw, for while the IMU is being re-initialized. */
    public double held() {
        return lastGood;
    }

    public int restarts() {
        return restarts;
    }

    public long failedReads() {
        return failedReads;
    }
}
