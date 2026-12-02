package org.firstinspires.ftc.teamcode.core;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.Constants;
import org.junit.Test;

import java.util.Collections;

/** Qual 7: auto-aim settled at 40.7 in, within tolerance of 41.5 but too close to score. */
public class AimRangeTest {
    private static final Cell CELL = Cell.BLUE_SCORING;

    /** Aimed straight at the Cell from {@code range} inches away on the rear side. */
    private static Pose2d aimedAt(double range) {
        double x = CELL.x() - range;
        return new Pose2d(x, CELL.y(), Field.launcherAimedAlong(0));
    }

    private static DriveController.Command settleAt(DriveController controller, double range) {
        Pose2d robot = aimedAt(range);
        controller.followToShoot(robot, Collections.singletonList(robot), CELL.position(),
                Constants.SHOT_DISTANCE_IN, Constants.SHOT_MIN_DISTANCE_IN, Constants.SHOT_POSITION_TOLERANCE_IN);
        DriveController.Command command = null;
        for (int i = 0; i < 10; i++) {
            command = controller.update(robot, 0.02);
        }
        return command;
    }

    @Test
    public void inToleranceButTooCloseIsNotReady() {
        DriveController controller = new DriveController();
        DriveController.Command command = settleAt(controller, 40.8);
        assertFalse(controller.atGoal());
        // Launcher faces the Cell, so backing away is driving forward.
        assertTrue("must back away from the Cell", command.forward > 0);
    }

    @Test
    public void withinToleranceAndPastTheMinimumIsReady() {
        DriveController controller = new DriveController();
        double range = Math.max(Constants.SHOT_MIN_DISTANCE_IN + 0.1,
                Constants.SHOT_DISTANCE_IN - Constants.SHOT_POSITION_TOLERANCE_IN / 2);
        settleAt(controller, range);
        assertTrue(controller.atGoal());
    }
}
