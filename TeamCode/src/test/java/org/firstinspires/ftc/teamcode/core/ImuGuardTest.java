package org.firstinspires.ftc.teamcode.core;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class ImuGuardTest {
    private static final double DT = 0.011; // Qual 7's failed reads came every 11 ms.

    @Test
    public void aSingleFailedReadIsIgnored() {
        ImuGuard guard = new ImuGuard();
        assertEquals(1.0, guard.update(true, 1.0), 1e-9);
        // The SDK substitutes "no rotation" on a failed read; it must not reach the heading.
        assertEquals(1.0, guard.update(false, 0.3), 1e-9);
        assertEquals(1.05, guard.update(true, 1.05), 1e-9);
        assertFalse(guard.shouldRestart(1));
    }

    @Test
    public void aDeadImuIsRestartedAndTheHeadingCarriesOn() {
        ImuGuard guard = new ImuGuard();
        double t = 0;
        guard.update(true, 2.0);
        // Qual 7: from one moment on, every read failed.
        int reads = 0;
        while (!guard.shouldRestart(t)) {
            assertEquals("holds the last good heading", 2.0, guard.update(false, 0), 1e-9);
            t += DT;
            reads++;
        }
        assertEquals(ImuGuard.FAILED_READS_TO_RESTART, reads);
        guard.restarting(t);
        assertEquals(2.0, guard.held(), 1e-9);

        // The re-initialized IMU counts from a new zero. Once settled: no jump, turns followed.
        for (int i = 0; i < ImuGuard.SETTLE_READS; i++) {
            assertEquals(2.0, guard.update(true, -0.7), 1e-9);
        }
        assertEquals(2.1, guard.update(true, -0.6), 1e-9);
        assertEquals(1, guard.restarts());
    }

    @Test
    public void readsStillSettlingAfterARestartAreNotLinedUpOn() {
        // 13:26 and 13:46 runs: lining up on the first read after a restart left the heading
        // 155-160 deg off. Here the first answers are junk, then the real ones arrive.
        ImuGuard guard = new ImuGuard();
        guard.update(true, 1.0, 0, 0);
        for (int i = 0; i < ImuGuard.FAILED_READS_TO_RESTART; i++) {
            guard.update(false, 0, 0, 0);
        }
        guard.restarting(1);
        guard.update(true, 0.0, 0.9, 0.4); // Tilted: not a real reading for a robot on the floor.
        guard.update(true, 2.8, 0, 0);     // Level, but the next one disagrees by far.
        for (int i = 0; i < ImuGuard.SETTLE_READS; i++) {
            assertEquals("holds while settling", 1.0, guard.update(true, -0.5, 0, 0), 1e-9);
        }
        assertEquals("then turns are followed from the held heading", 1.2, guard.update(true, -0.3, 0, 0), 1e-9);
    }

    private static double deg(double d) {
        return Math.toRadians(d);
    }

    @Test
    public void junkBeforeTheIMUDiesDoesNotCorruptTheHeading() {
        // 14:26 match: the robot sits level (pitch 0.7, roll -2.0); as the chip dies it sends junk.
        ImuGuard guard = new ImuGuard();
        double t = 0;
        for (int i = 0; i < 50; i++) {
            guard.update(t += 0.011, true, deg(30), deg(0.7), deg(-2.0));
        }
        assertEquals("tilted junk is thrown out", deg(30), guard.update(t += 0.011, true, deg(-150), deg(41), deg(17)), 1e-9);
        assertEquals("an impossible jump is thrown out", deg(30), guard.update(t += 0.011, true, deg(-120), deg(0.7), deg(-2.0)), 1e-9);
        assertEquals(2, guard.rejectedReads());

        for (int i = 0; i < ImuGuard.FAILED_READS_TO_RESTART; i++) {
            guard.update(t += 0.011, false, 0, 0, 0);
        }
        guard.restarting(t);
        // Real readings after the restart (as logged at 14:28:09): yaw from a new zero, still level.
        double yaw = 1.9;
        double out = 0;
        for (int i = 0; i < ImuGuard.SETTLE_READS + 3; i++) {
            out = guard.update(t += 0.011, true, deg(yaw), deg(-0.9), deg(2.0));
            yaw -= 0.2;
        }
        assertFalse("settles on real readings", guard.settling());
        assertEquals("carries on from the last real heading, following the turn", 30 - 0.6, Math.toDegrees(out), 0.01);
    }

    @Test
    public void aBadLevelReferenceCannotStopItSettling() {
        ImuGuard guard = new ImuGuard();
        guard.update(0, true, 0, deg(45), deg(30)); // A junk first reading becomes the reference.
        for (int i = 0; i < ImuGuard.FAILED_READS_TO_RESTART; i++) {
            guard.update(false, 0);
        }
        guard.restarting(1);
        double t = 1;
        for (int i = 0; i < ImuGuard.TRUST_AFTER_READS; i++) {
            guard.update(t += 0.011, true, deg(10), deg(0.7), deg(-2.0));
        }
        assertFalse("consistent readings win in the end", guard.settling());
        // And the new reference is the real level, so normal readings are accepted.
        assertEquals(deg(2), guard.update(t += 0.011, true, deg(12), deg(0.7), deg(-2.0)), 1e-9);
    }

    @Test
    public void fastRealTurnsAreKept() {
        ImuGuard guard = new ImuGuard();
        double t = 0;
        double yaw = 0;
        for (int i = 0; i < 100; i++) {
            yaw += deg(400) * 0.011; // A fast spin.
            assertEquals(Pose2d.wrap(yaw), guard.update(t += 0.011, true, Pose2d.wrap(yaw), deg(0.7), deg(-2.0)), 1e-9);
        }
        assertEquals(0, guard.rejectedReads());
    }

    @Test
    public void restartsAreSpacedOut() {
        ImuGuard guard = new ImuGuard();
        guard.update(true, 0);
        double t = 0;
        for (int i = 0; i < ImuGuard.FAILED_READS_TO_RESTART; i++) {
            guard.update(false, 0);
        }
        guard.restarting(t);
        for (int i = 0; i < ImuGuard.FAILED_READS_TO_RESTART; i++) {
            guard.update(false, 0);
        }
        assertFalse("too soon after the last restart", guard.shouldRestart(t + 0.2));
        assertTrue(guard.shouldRestart(t + ImuGuard.SECONDS_BETWEEN_RESTARTS));
    }
}
