package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.teamcode.core.Alliance;
import org.firstinspires.ftc.teamcode.core.Cell;
import org.firstinspires.ftc.teamcode.core.Field;
import org.firstinspires.ftc.teamcode.core.Pose2d;
import org.firstinspires.ftc.teamcode.core.Sighting;
import org.firstinspires.ftc.teamcode.core.SnapGoals;
import org.firstinspires.ftc.teamcode.core.TagLocalizer;

import java.util.Locale;

/** The robot's state as JSON, for logs that get read later on a laptop. */
public final class RobotJson {
    private RobotJson() {}

    /** Everything that might explain a shot. Reads the battery, so call it a few times a second at most. */
    public static String state(Robot robot, double matchSeconds) {
        Pose2d pose = robot.pose();
        Cell cell = robot.targetCell();
        return String.format(Locale.US,
                "{\"seconds\":%.2f,\"alliance\":\"%s\",\"cell\":\"%s\",\"distance_in\":%.1f,\"trusted\":%b,"
                        + "\"since_fix_s\":%.2f,\"x\":%.1f,\"y\":%.1f,\"heading_deg\":%.1f,\"aim_error_deg\":%.1f,"
                        + "\"flywheel\":%.0f,\"target\":%.0f,\"battery_v\":%.2f,\"snap\":%s,"
                        + "\"raised_red\":\"%s\",\"raised_blue\":\"%s\",\"gyro_stuck\":%b,\"imu_restarts\":%d,\"heading_lost\":%b,\"sightings\":%s}",
                matchSeconds, robot.alliance, cell, SnapGoals.shotDistance(pose, cell), robot.estimator.isTrusted(),
                robot.estimator.secondsSinceFix(), pose.x, pose.y, Math.toDegrees(pose.heading),
                aimErrorDegrees(pose, cell), robot.shooter.velocity(), robot.shooter.target(),
                robot.batteryVolts(), string(robot.snap.status()),
                robot.hive.raised(Alliance.RED), robot.hive.raised(Alliance.BLUE), robot.gyro.stuck(),
                robot.drive.imuRestarts(), robot.estimator.headingLost(), sightings(robot, pose));
    }

    /** How far the launcher points from the Cell, positive meaning counter-clockwise of it. */
    public static double aimErrorDegrees(Pose2d pose, Cell cell) {
        return Math.toDegrees(Pose2d.wrap(Field.launcherAimedAlong(pose.heading) - pose.bearingTo(cell.position())));
    }

    /**
     * Every Cell in the latest camera frame: where it appeared from the robot (fwd, left, height)
     * and where that puts the robot (at).
     */
    public static String sightings(Robot robot, Pose2d pose) {
        double now = System.nanoTime() / 1e9;
        StringBuilder json = new StringBuilder("[");
        for (Sighting sighting : robot.sightings) {
            TagLocalizer.Target target = TagLocalizer.toRobotFrame(sighting);
            Pose2d at = TagLocalizer.robotPosition(target, pose.heading, sighting.cell);
            if (json.length() > 1) {
                json.append(',');
            }
            json.append(String.format(Locale.US,
                    "{\"cell\":\"%s\",\"raised\":%b,\"roll\":%.0f,\"visible\":%d,\"age_s\":%.2f,"
                            + "\"fwd\":%.1f,\"left\":%.1f,\"height\":%.1f,\"at\":[%.1f,%.1f]}",
                    sighting.cell, sighting.isRaised(), sighting.rollDegrees, sighting.percentVisible,
                    now - sighting.frameTime, target.forward, target.left, target.height, at.x, at.y));
        }
        return json.append(']').toString();
    }

    private static String string(String value) {
        return "\"" + value.replace("\\", "\\\\").replace("\"", "\\\"") + "\"";
    }
}
