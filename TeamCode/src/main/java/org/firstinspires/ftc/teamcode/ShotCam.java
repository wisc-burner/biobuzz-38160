package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.core.BurstTimer;

import java.io.File;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/**
 * A few camera frames of every shot, to see afterwards what the robot saw as it fired.
 *
 * Each time the feeder starts it waits SHOT_CAM_DELAY_SECONDS, then saves SHOT_CAM_FPS frames a
 * second for SHOT_CAM_SECONDS, to FIRST/shotcam/(run)/feed-NN/ on the hub: frame-NN.jpg plus
 * info.jsonl, one line of robot state per frame. tools/robot-wifi.sh copies them off and deletes
 * them; tools/shotcam_video.py turns each feed into a video with the state as subtitles.
 */
public final class ShotCam {
    private final BurstTimer timer = new BurstTimer(
            Constants.SHOT_CAM_DELAY_SECONDS, Constants.SHOT_CAM_SECONDS, Constants.SHOT_CAM_FPS);
    private final File runDir;

    /** @param opMode which OpMode is shooting, added to the folder name */
    public ShotCam(String opMode) {
        String run = new SimpleDateFormat("MM-dd_HH-mm-ss", Locale.US).format(new Date());
        runDir = new File(AppUtil.FIRST_FOLDER, "shotcam/" + run + "_" + opMode);
    }

    /** Call once per loop, after {@link Robot#update}. */
    public void update(Robot robot, double matchSeconds) {
        if (!Constants.SHOT_CAM_ENABLED
                || !timer.update(System.nanoTime() / 1e9, robot.shooter.feeding())) {
            return;
        }
        File dir = new File(runDir, String.format(Locale.US, "feed-%02d", timer.burst()));
        robot.vision.grabFrame(
                new File(dir, String.format(Locale.US, "frame-%02d.jpg", timer.frame())),
                new File(dir, "info.jsonl"),
                RobotJson.state(robot, matchSeconds));
    }
}
