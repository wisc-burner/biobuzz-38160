package org.firstinspires.ftc.teamcode.core;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.util.Collections;

/**
 * Auto, Nov 21: the drive to park ended where the wheels said the spot was, then the camera showed
 * the robot was really 15-18 in short. Parking keeps the controller running, so it must act on that.
 */
public class LateCorrectionTest {
    private static final Pose2d SPOT = new Pose2d(36, 55.5, Math.PI / 2);

    private static DriveController arrived() {
        DriveController controller = new DriveController();
        controller.follow(SPOT, Collections.singletonList(SPOT));
        for (int i = 0; i < 20; i++) {
            controller.update(SPOT, 0.02);
        }
        assertTrue(controller.atGoal());
        return controller;
    }

    @Test
    public void drivesOnWhenTheCameraSaysItIsWellShort() {
        DriveController controller = arrived();
        // 13:22 auto: odometry said (35.8, 52.5), the camera then said (34.7, 38.5).
        Pose2d corrected = new Pose2d(34.7, 38.5, Math.PI / 2);
        DriveController.Command command = null;
        for (int i = 0; i < 20; i++) {
            command = controller.update(corrected, 0.02);
        }
        assertFalse(controller.atGoal());
        assertTrue("must drive on toward the wall", command.forward > 0.05);
    }

    @Test
    public void drivesOnForASmallerCorrectionToo() {
        DriveController controller = arrived();
        // Gain-smoothed fixes arrive a few inches at a time: 7 in short along the robot.
        Pose2d corrected = new Pose2d(36, 48.5, Math.PI / 2);
        DriveController.Command command = null;
        for (int i = 0; i < 20; i++) {
            command = controller.update(corrected, 0.02);
        }
        assertFalse(controller.atGoal());
        assertTrue(command.forward > 0.05);
    }
}
