package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.core.Alliance;
import org.firstinspires.ftc.teamcode.core.Cell;
import org.firstinspires.ftc.teamcode.core.Pose2d;
import org.firstinspires.ftc.teamcode.core.ShotDetector;
import org.firstinspires.ftc.teamcode.core.SnapGoals;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.ArrayDeque;
import java.util.Date;
import java.util.Deque;
import java.util.Locale;

/**
 * Records every shot with everything that might explain a miss, for filling in SHOT_TABLE.
 *
 * Each shot goes to telemetry, the robot log (tag "Shot") and FIRST/shots.csv on the hub. Pull the
 * file with: adb pull /sdcard/FIRST/shots.csv
 *
 * A shot's id is its run (when the OpMode started) plus its number, which matches the #n on the
 * driver hub. The file keeps growing across runs; one with an older layout is renamed out of the way.
 *
 * Columns: match is the Driver Station's match number (blank outside a match). aim_error_deg is how
 * far the launcher pointed from the Cell, positive meaning counter-clockwise of it. since_fix_s is
 * how old the last camera fix was. sightings is JSON: every Cell in the latest camera frame, where it
 * appeared from the robot (fwd, left, height), and where that puts the robot (at).
 */
public final class ShotLog {
    private static final int SHOTS_SHOWN = 4;
    private static final File FILE = new File(AppUtil.FIRST_FOLDER, "shots.csv");
    private static final String HEADER = "run,shot,opmode,match,alliance,seconds,cell,distance_in,trusted,"
            + "flywheel,target,battery_v,x,y,heading_deg,aim_error_deg,since_fix_s,snap,raised_red,raised_blue,"
            + "sightings";

    private final ShotDetector detector = new ShotDetector();
    private final Deque<String> recent = new ArrayDeque<>();
    private final String run = new SimpleDateFormat("MM-dd HH:mm:ss", Locale.US).format(new Date());
    private final String opMode;
    private int count;

    /** @param opMode which OpMode is shooting, written on every row */
    public ShotLog(String opMode) {
        this.opMode = opMode;
    }

    /** Call once per loop, after {@link Robot#update}. */
    public void update(Robot robot, double matchSeconds) {
        if (!detector.update(System.nanoTime() / 1e9, robot.shooter.target(), robot.shooter.velocity(),
                robot.shooter.feeding())) {
            return;
        }
        count++;
        Pose2d pose = robot.pose();
        Cell cell = robot.targetCell();
        double distance = SnapGoals.shotDistance(pose, cell);
        boolean trusted = robot.estimator.isTrusted();
        String line = String.format("#%d  %.1f in%s  %.0f / %.0f",
                count, distance, trusted ? "" : " (NOT TRUSTED)",
                detector.launchVelocity(), robot.shooter.target());
        recent.addFirst(line);
        if (recent.size() > SHOTS_SHOWN) {
            recent.removeLast();
        }
        RobotLog.ii("Shot", line);

        int match = matchNumber();
        append(String.format(Locale.US,
                "%s,%d,%s,%s,%s,%.2f,%s,%.1f,%b,%.0f,%.0f,%.2f,%.1f,%.1f,%.1f,%.1f,%.2f,%s,%s,%s,%s",
                run, count, opMode, match > 0 ? String.valueOf(match) : "", robot.alliance, matchSeconds,
                cell, distance, trusted, detector.launchVelocity(), robot.shooter.target(),
                robot.batteryVolts(), pose.x, pose.y, Math.toDegrees(pose.heading), RobotJson.aimErrorDegrees(pose, cell),
                robot.estimator.secondsSinceFix(), quote(robot.snap.status()),
                robot.hive.raised(Alliance.RED), robot.hive.raised(Alliance.BLUE),
                quote(RobotJson.sightings(robot, pose))));
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Shots", "%d  (distance, flywheel / target)", count);
        for (String line : recent) {
            telemetry.addLine("  " + line);
        }
    }

    /** The Driver Station's match number, or 0 when it did not send one. The SDK keeps it private. */
    private static int matchNumber() {
        try {
            java.lang.reflect.Field field = OpModeManagerImpl.class.getDeclaredField("matchNumber");
            field.setAccessible(true);
            return field.getInt(null);
        } catch (ReflectiveOperationException | RuntimeException e) {
            return 0;
        }
    }

    /** One CSV cell, safe to hold commas and quotes. */
    private static String quote(String value) {
        return "\"" + value.replace("\"", "\"\"") + "\"";
    }

    private static void append(String row) {
        if (FILE.exists() && !HEADER.equals(firstLine())) {
            File old = new File(FILE.getParent(), "shots-old-" + System.currentTimeMillis() + ".csv");
            if (!FILE.renameTo(old)) {
                RobotLog.ee("Shot", "could not move old %s aside", FILE);
            }
        }
        boolean isNew = !FILE.exists();
        try (FileWriter writer = new FileWriter(FILE, true)) {
            if (isNew) {
                writer.write(HEADER + "\n");
            }
            writer.write(row + "\n");
        } catch (IOException e) {
            RobotLog.ee("Shot", e, "could not write %s", FILE);
        }
    }

    private static String firstLine() {
        try (BufferedReader reader = new BufferedReader(new FileReader(FILE))) {
            return reader.readLine();
        } catch (IOException e) {
            return null;
        }
    }
}
