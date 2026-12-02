package org.firstinspires.ftc.teamcode.core;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.Constants;
import org.junit.Test;

import java.util.Collections;

/**
 * At competition SCORE driving sometimes spun in circles, for a reason the simulations could not
 * reproduce. Whatever the cause, the controller stops instead of spinning for the rest of the match.
 */
public class SpinGuardTest {
    @Test
    public void stopsAfterSpinningWithoutArriving() {
        DriveController controller = new DriveController();
        Pose2d goal = new Pose2d(30, 0, 0);
        controller.follow(new Pose2d(0, 0, 0), Collections.singletonList(goal));

        // Something is wrong, so the robot keeps rotating and never gets closer.
        double heading = 0;
        DriveController.Command command = null;
        for (int i = 0; i < 200; i++) {
            heading += 0.1;
            command = controller.update(new Pose2d(0, 0, heading), 0.02);
        }

        assertTrue(heading > Constants.MAX_SPIN_TURNS * 2 * Math.PI);
        assertTrue(controller.gaveUp());
        assertFalse(controller.atGoal());
        assertEquals(0, command.forward, 0);
        assertEquals(0, command.turn, 0);

        controller.follow(new Pose2d(0, 0, heading), Collections.singletonList(goal));
        assertFalse("a new drive starts fresh", controller.gaveUp());
    }
}
