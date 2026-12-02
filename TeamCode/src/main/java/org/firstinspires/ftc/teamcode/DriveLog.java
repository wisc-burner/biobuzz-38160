package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/**
 * While self-driving, writes the robot's state a few times a second to FIRST/drivelog/(run).jsonl,
 * so a drive that went wrong can be replayed afterwards. tools/robot-wifi.sh copies it off.
 */
public final class DriveLog {
    private static final double INTERVAL_SECONDS = 0.2;

    private final File file;
    private double nextWrite;

    /** @param opMode which OpMode is driving, added to the file name */
    public DriveLog(String opMode) {
        String run = new SimpleDateFormat("MM-dd_HH-mm-ss", Locale.US).format(new Date());
        file = new File(AppUtil.FIRST_FOLDER, "drivelog/" + run + "_" + opMode + ".jsonl");
    }

    /** Call once per loop, after {@link Robot#update}. */
    public void update(Robot robot, double matchSeconds, boolean driving) {
        double now = System.nanoTime() / 1e9;
        if (!driving || now < nextWrite) {
            return;
        }
        nextWrite = now + INTERVAL_SECONDS;
        File dir = file.getParentFile();
        if (dir != null && !dir.isDirectory() && !dir.mkdirs()) {
            return;
        }
        try (FileWriter writer = new FileWriter(file, true)) {
            writer.write(RobotJson.state(robot, matchSeconds) + "\n");
        } catch (IOException e) {
            RobotLog.ee("DriveLog", e, "could not write %s", file);
        }
    }
}
