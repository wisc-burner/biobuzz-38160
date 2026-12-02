package org.firstinspires.ftc.teamcode.core;

import static org.firstinspires.ftc.teamcode.Constants.CAMERA_FORWARD_IN;
import static org.firstinspires.ftc.teamcode.Constants.CAMERA_HEIGHT_IN;
import static org.firstinspires.ftc.teamcode.Constants.CAMERA_LEFT_IN;
import static org.firstinspires.ftc.teamcode.Constants.CAMERA_PITCH_UP_DEG;
import static org.firstinspires.ftc.teamcode.Constants.CAMERA_ROLL_DEG;
import static org.firstinspires.ftc.teamcode.Constants.CAMERA_YAW_DEG;
import static org.firstinspires.ftc.teamcode.Constants.FIX_GAIN;
import static org.firstinspires.ftc.teamcode.Constants.FIX_HEIGHT_TOLERANCE_IN;
import static org.firstinspires.ftc.teamcode.Constants.FIX_MAX_OFF_AXIS_DEG;
import static org.firstinspires.ftc.teamcode.Constants.FIX_MAX_RANGE_IN;
import static org.firstinspires.ftc.teamcode.Constants.FIX_MAX_TURN_DEG_PER_SEC;
import static org.firstinspires.ftc.teamcode.Constants.FIX_MIN_PERCENT_VISIBLE;

import java.util.List;

/**
 * Turns cluster sightings into robot positions.
 *
 * ftcPose points from the camera to the center of the Cell opening, and we know where that is on
 * the field while the Cell is raised. Heading comes from the IMU, which is far steadier than the
 * rotation solved from a tag seen at a steep angle, so the camera only has to supply position.
 */
public final class TagLocalizer {
    private TagLocalizer() {}

    /** A Cell opening as seen from the robot's center. */
    public static final class Target {
        public final double forward;
        public final double left;
        public final double height;

        Target(double forward, double left, double height) {
            this.forward = forward;
            this.left = left;
            this.height = height;
        }
    }

    public static Target toRobotFrame(Sighting sighting) {
        double pitch = Math.toRadians(CAMERA_PITCH_UP_DEG);
        double yaw = Math.toRadians(CAMERA_YAW_DEG);
        double roll = Math.toRadians(CAMERA_ROLL_DEG);

        // Undo the twist about the lens axis, then the upward tilt.
        double right = sighting.cameraX * Math.cos(roll) - sighting.cameraZ * Math.sin(roll);
        double above = sighting.cameraX * Math.sin(roll) + sighting.cameraZ * Math.cos(roll);
        double level = sighting.cameraY * Math.cos(pitch) - above * Math.sin(pitch);
        double up = sighting.cameraY * Math.sin(pitch) + above * Math.cos(pitch);
        double left = -right;

        // Undo the camera's yaw, then add where it is mounted on the robot.
        return new Target(
                CAMERA_FORWARD_IN + level * Math.cos(yaw) - left * Math.sin(yaw),
                CAMERA_LEFT_IN + level * Math.sin(yaw) + left * Math.cos(yaw),
                CAMERA_HEIGHT_IN + up);
    }

    /** Where the robot must be for {@code target} to be where the camera sees it. */
    public static Pose2d robotPosition(Target target, double heading, Cell cell) {
        double cos = Math.cos(heading);
        double sin = Math.sin(heading);
        return new Pose2d(
                cell.x() - (target.forward * cos - target.left * sin),
                cell.y() - (target.forward * sin + target.left * cos),
                heading);
    }

    /** Updates the Hive state and pose estimate from one batch of sightings. */
    public static void apply(List<Sighting> sightings, PoseEstimator estimator, HiveTracker hive) {
        for (Sighting sighting : sightings) {
            if (sighting.percentVisible < FIX_MIN_PERCENT_VISIBLE) {
                continue;
            }
            Target target = toRobotFrame(sighting);
            Pose2d fix = robotPosition(target, estimator.headingAt(sighting.frameTime), sighting.cell);
            if (estimator.isTrusted() && !inFrontOf(fix, sighting.cell)) {
                // A Cell seen from behind its opening, e.g. the far end of a Hive, or while crossing
                // under one. Its tags read the wrong way up (a lowered Cell looks raised) and put the
                // robot 60-80 in off at competition. Trusting them teleported the pose and drove
                // into the wall, and could fake a Tip. Real views put the robot in front.
                // But if the pose says we ARE in front of a raised Cell, the heading must be wrong.
                boolean heightMakesSense = Math.abs(target.height - Field.OPENING_Z) < FIX_HEIGHT_TOLERANCE_IN;
                if (sighting.isRaised() && heightMakesSense && inFrontOf(estimator.pose(), sighting.cell)) {
                    estimator.noteContradiction();
                }
                continue;
            }
            hive.observe(sighting);

            double range = Math.hypot(target.forward, target.left);
            boolean steady = Math.abs(estimator.turnRate()) < Math.toRadians(FIX_MAX_TURN_DEG_PER_SEC);
            boolean heightMakesSense = Math.abs(target.height - Field.OPENING_Z) < FIX_HEIGHT_TOLERANCE_IN;
            boolean straightEnough = offAxisDegrees(fix, sighting.cell) <= FIX_MAX_OFF_AXIS_DEG;
            if (sighting.isRaised() && steady && heightMakesSense && range < FIX_MAX_RANGE_IN
                    && (straightEnough || !estimator.isTrusted())) {
                if (!estimator.isTrusted() && !inFrontOf(fix, sighting.cell)) {
                    // A raised Cell can only be seen from in front of its opening. The guessed
                    // heading must be the wrong way round: the robot was set down facing the other wall.
                    estimator.setHeading(estimator.pose().heading + Math.PI);
                    fix = robotPosition(target, estimator.headingAt(sighting.frameTime), sighting.cell);
                }
                estimator.addFix(sighting.frameTime, fix.x, fix.y, FIX_GAIN * sighting.percentVisible / 100.0);
            }
        }
    }

    /** How far round from straight out of the opening the robot is, 0 to 180 degrees. */
    static double offAxisDegrees(Pose2d robot, Cell cell) {
        return Math.toDegrees(Math.atan2(Math.abs(robot.y - cell.y()), cell.outward * (robot.x - cell.x())));
    }

    private static boolean inFrontOf(Pose2d robot, Cell cell) {
        return cell.outward * (robot.x - cell.x()) > 0;
    }
}
