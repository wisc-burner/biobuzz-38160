package org.firstinspires.ftc.teamcode.core;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class GyroCheckTest {
    private static final double DT = 0.02;
    private static final double SPIN = Math.toRadians(200) * DT; // A fast spin, per loop.

    @Test
    public void frozenYawWhileTheWheelsSpinIsStuck() {
        GyroCheck check = new GyroCheck();
        double wheels = 0;
        for (double t = 0; t < 2.5; t += DT) {
            check.update(t, wheels += SPIN, Math.toRadians(10)); // The photo: yaw stuck at 10 degrees.
        }
        assertTrue(check.stuck());
    }

    @Test
    public void workingImuIsFineEvenWithWheelSlip() {
        GyroCheck check = new GyroCheck();
        double wheels = 0;
        double yaw = 0;
        for (double t = 0; t < 20; t += DT) {
            wheels += SPIN * 1.6; // Skid steering: the wheels overstate the turn.
            yaw = Pose2d.wrap(yaw + SPIN);
            check.update(t, wheels, yaw);
            assertFalse(check.stuck());
        }
    }

    @Test
    public void recoversOnceTheImuMovesAgain() {
        GyroCheck check = new GyroCheck();
        double wheels = 0;
        double t = 0;
        for (; t < 2.5; t += DT) {
            check.update(t, wheels += SPIN, 0);
        }
        assertTrue(check.stuck());
        double yaw = 0;
        for (; t < 5; t += DT) {
            check.update(t, wheels += SPIN, yaw = Pose2d.wrap(yaw + SPIN));
        }
        assertFalse(check.stuck());
    }

    @Test
    public void jitterAndWigglingNeverTrip() {
        GyroCheck check = new GyroCheck();
        for (double t = 0; t < 150; t += DT) {
            // Encoder jitter, plus a driver wiggling 20 degrees either way, with the IMU frozen.
            double wheels = Math.toRadians(0.5) * Math.sin(t * 50) + Math.toRadians(20) * Math.sin(t * 3);
            check.update(t, wheels, 0);
            assertFalse(check.stuck());
        }
    }
}
