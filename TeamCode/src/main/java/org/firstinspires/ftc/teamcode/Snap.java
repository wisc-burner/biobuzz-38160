package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.core.Cell;
import org.firstinspires.ftc.teamcode.core.DriveController;
import org.firstinspires.ftc.teamcode.core.Pose2d;
import org.firstinspires.ftc.teamcode.core.RoutePlanner;
import org.firstinspires.ftc.teamcode.core.SnapGoals;

/**
 * Self-driving to a useful spot. Teleop calls {@link #hold} every loop while a button is down and
 * {@link #release} when it is not, so letting go always hands control straight back to the driver.
 * Auto uses the same methods.
 */
public final class Snap {
    public enum Goal { NONE, SCORE, FLOWER, PARK }

    private final Robot robot;
    private final DriveController controller = new DriveController();
    private final ElapsedTime loopTimer = new ElapsedTime();

    private Goal goal = Goal.NONE;
    private Cell lockedCell;
    private boolean ownSideOnly;
    private String blocked;
    private Pose2d destination;

    Snap(Robot robot) {
        this.robot = robot;
    }

    /** Stay on our half of the field when picking a shot spot. Used in auto for G402. */
    public void setOwnSideOnly(boolean ownSideOnly) {
        this.ownSideOnly = ownSideOnly;
    }

    /**
     * Drives one loop toward {@code wanted}. The destination is chosen once when the hold begins,
     * so it cannot flicker between spots, and is re-chosen if the Hive tips.
     *
     * @return false if the pose cannot be trusted, or for SCORE if the camera has not yet seen which
     *         end of our Hive is raised. Then the driver keeps the wheels.
     */
    public boolean hold(Goal wanted) {
        blocked = null;
        if (!robot.estimator.isTrusted()) {
            blocked = "NO POSE: show the camera a Cell";
        } else if (robot.estimator.headingLost()) {
            blocked = "HEADING LOST: square to a wall, press the right stick";
        } else if (robot.gyro.stuck()) {
            blocked = "GYRO STUCK: square up to a wall and press the right stick";
        } else if (wanted == Goal.SCORE && !robot.hive.isConfirmed(robot.alliance)) {
            blocked = "WHICH END IS UP? Show the camera our Hive";
        }
        if (blocked != null) {
            goal = Goal.NONE;
            return false;
        }
        boolean targetMoved = wanted == Goal.SCORE && lockedCell != robot.targetCell();
        if (wanted != goal || targetMoved) {
            begin(wanted);
        }
        double dt = Math.min(loopTimer.seconds(), 0.1);
        loopTimer.reset();
        DriveController.Command command = controller.update(robot.pose(), dt);
        robot.drive.arcade(command.forward, command.turn);
        return true;
    }

    public void release() {
        goal = Goal.NONE;
        blocked = null;
    }

    public boolean isDriving() {
        return goal != Goal.NONE;
    }

    public boolean atGoal() {
        return goal != Goal.NONE && controller.atGoal();
    }

    public void driveTo(Pose2d destination) {
        driveTo(destination, Constants.AUTO_MAX_DRIVE_POWER);
    }

    /** Like {@link #driveTo(Pose2d)}, with forward power capped at {@code maxPower}. */
    public void driveTo(Pose2d destination, double maxPower) {
        goal = Goal.NONE;
        startRoute(destination, Constants.POSITION_TOLERANCE_IN);
        controller.setMaxDrivePower(maxPower);
    }

    /** One loop of a {@link #driveTo} route. */
    public boolean updateRoute() {
        double dt = Math.min(loopTimer.seconds(), 0.1);
        loopTimer.reset();
        DriveController.Command command = controller.update(robot.pose(), dt);
        robot.drive.arcade(command.forward, command.turn);
        return controller.atGoal();
    }

    public String status() {
        if (blocked != null) {
            return blocked;
        }
        if (goal == Goal.NONE) {
            return "off";
        }
        if (controller.atGoal()) {
            return goal + " ready";
        }
        // Enough to tell from a photo why it is not arriving: where it is headed and what it is doing.
        return goal + " driving to " + destination + ", " + controller.phase();
    }

    private void begin(Goal wanted) {
        goal = wanted;
        lockedCell = robot.targetCell();
        Pose2d destination = destinationFor(wanted);
        if (wanted == Goal.SCORE) {
            // Aim at the Cell and stop at the planned range: SHOT_DISTANCE_IN, or where it already is if in range.
            Pose2d cell = lockedCell.position();
            this.destination = destination;
            loopTimer.reset();
            controller.followToShoot(robot.pose(), RoutePlanner.route(robot.pose(), destination),
                    cell, destination.distanceTo(cell), Constants.SHOT_MIN_DISTANCE_IN,
                    Constants.SHOT_POSITION_TOLERANCE_IN);
        } else {
            startRoute(destination, Constants.POSITION_TOLERANCE_IN);
        }
    }

    private Pose2d destinationFor(Goal wanted) {
        Pose2d pose = robot.pose();
        switch (wanted) {
            case FLOWER: return SnapGoals.nearestFlower(pose);
            case PARK: return SnapGoals.park(pose, robot.alliance);
            default: return SnapGoals.bestShot(pose, lockedCell, ownSideOnly);
        }
    }

    private void startRoute(Pose2d destination, double tolerance) {
        this.destination = destination;
        loopTimer.reset();
        controller.follow(robot.pose(), RoutePlanner.route(robot.pose(), destination), tolerance);
    }
}
