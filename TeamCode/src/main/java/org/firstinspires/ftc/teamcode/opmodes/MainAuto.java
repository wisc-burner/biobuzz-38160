package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.DriveLog;
import org.firstinspires.ftc.teamcode.ShotCam;
import org.firstinspires.ftc.teamcode.ShotLog;
import org.firstinspires.ftc.teamcode.Snap;
import org.firstinspires.ftc.teamcode.core.Alliance;
import org.firstinspires.ftc.teamcode.core.Cell;
import org.firstinspires.ftc.teamcode.core.Field;
import org.firstinspires.ftc.teamcode.core.Pose2d;
import org.firstinspires.ftc.teamcode.core.ShotTable;
import org.firstinspires.ftc.teamcode.core.Sighting;
import org.firstinspires.ftc.teamcode.core.SnapGoals;
import org.firstinspires.ftc.teamcode.core.TagLocalizer;

/**
 * Shoots the 4 pre-loaded Pollen, optionally runs the Garden for 4 more, then parks.
 * LEAVE is 3 points, an auto PARK is 5, and a Tip is 20.
 *
 * Set the robot down square to the audience or rear wall. If the camera sees a raised Cell during
 * INIT, the robot works out where it is by itself. If not, it believes the Start chosen below.
 *
 * Choose during INIT:
 *   B / X           red / blue
 *   Dpad up / down  start in line with the raised Cell (near) / against the opposite wall (far)
 *   Bumpers         start delay, down / up, in seconds
 *   Dpad left/right Garden run off / on
 */
@Autonomous(name = "Main Auto", group = "Match", preselectTeleOp = "Main TeleOp")
public class MainAuto extends LinearOpMode {
    private static final double DRIVE_TIMEOUT_SECONDS = 8;

    private Robot robot;
    private final ElapsedTime matchTimer = new ElapsedTime();
    private final ShotLog shotLog = new ShotLog("auto");
    private final ShotCam shotCam = new ShotCam("auto");
    private final DriveLog driveLog = new DriveLog("auto");

    @Override
    public void runOpMode() {
        Alliance alliance = Alliance.RED;
        boolean near = true;
        int delaySeconds = 0;
        boolean gardenRun = false;
        Alliance guessedAlliance = null;
        boolean guessedNear = near;

        robot = new Robot(hardwareMap, alliance);
        // Every match starts this way round (manual 10.3.1), so auto need not wait to see it.
        for (Alliance each : Alliance.values()) {
            robot.hive.setRaised(Cell.startingRaised(each));
        }
        while (opModeInInit()) {
            if (gamepad1.bWasPressed()) alliance = Alliance.RED;
            if (gamepad1.xWasPressed()) alliance = Alliance.BLUE;
            if (gamepad1.dpadUpWasPressed()) near = true;
            if (gamepad1.dpadDownWasPressed()) near = false;
            if (gamepad1.rightBumperWasPressed()) delaySeconds = Math.min(delaySeconds + 1, 15);
            if (gamepad1.leftBumperWasPressed()) delaySeconds = Math.max(delaySeconds - 1, 0);
            if (gamepad1.dpadLeftWasPressed()) gardenRun = false;
            if (gamepad1.dpadRightWasPressed()) gardenRun = true;

            robot.alliance = alliance;
            if (alliance != guessedAlliance || near != guessedNear) {
                // Only a guess: a raised Cell in view replaces it, heading included if it is the wrong way round.
                robot.estimator.setPose(Field.startPose(alliance, near), false);
                guessedAlliance = alliance;
                guessedNear = near;
            }
            robot.update();

            telemetry.addData("Alliance", alliance);
            telemetry.addData("Start", near ? "near raised Cell" : "far wall");
            telemetry.addData("Position from", robot.estimator.isTrusted()
                    ? "camera" : "Start above (no raised Cell seen yet)");
            telemetry.addData("Delay", "%d s", delaySeconds);
            telemetry.addData("Garden run", gardenRun);
            telemetry.addData("Tags in view", robot.sightings.size());
            robot.addTelemetry(telemetry);
            // What the camera makes of each Cell. Auto drives to Target Cell, so check it is the one in front.
            for (Sighting sighting : robot.sightings) {
                Pose2d fix = TagLocalizer.robotPosition(
                        TagLocalizer.toRobotFrame(sighting), robot.pose().heading, sighting.cell);
                telemetry.addLine(String.format("%s %s (roll %.0f), robot would be at %s",
                        sighting.cell, sighting.isRaised() ? "RAISED" : "lowered", sighting.rollDegrees, fix));
            }
            telemetry.update();
        }
        if (isStopRequested()) {
            return;
        }
        if (!robot.estimator.isTrusted()) {
            robot.estimator.setPose(Field.startPose(alliance, near), true); // Never saw a raised Cell.
        }

        matchTimer.reset();
        robot.poker.up();
        robot.snap.setOwnSideOnly(true);
        pause(delaySeconds);

        scoreFromBestSpot(4);
        if (gardenRun) {
            collectGarden();
            scoreFromBestSpot(4);
        }
        park();
    }

    private void scoreFromBestSpot(int pollen) {
        if (mustPark()) {
            return;
        }
        robot.shooter.spin(ShotTable.atShotSpot()); // Arrive already up to speed.
        ElapsedTime timer = new ElapsedTime();
        while (tick() && !mustPark() && timer.seconds() < DRIVE_TIMEOUT_SECONDS) {
            robot.snap.hold(Snap.Goal.SCORE);
            robot.shooter.spin(robot.shotVelocity());
            if (robot.snap.atGoal()) {
                break;
            }
        }
        robot.drive.stop();

        double feedSecondsLeft = pollen * Constants.FEED_SECONDS_PER_POLLEN;
        ElapsedTime loop = new ElapsedTime();
        while (tick() && !mustPark() && feedSecondsLeft > 0) {
            boolean feeding = robot.shooter.readyToFeed(Constants.AUTO_VELOCITY_TOLERANCE);
            robot.shooter.feed(feeding ? 1 : 0);
            if (feeding) {
                robot.intake.in();
                feedSecondsLeft -= loop.seconds();
            } else {
                robot.intake.stop();
            }
            loop.reset();
        }
        robot.snap.release();
        robot.shooter.feed(0);
        robot.intake.stop();
        robot.shooter.stopFlywheel();
    }

    private void collectGarden() {
        Pose2d[] run = Field.gardenRun(robot.alliance);
        driveTo(run[0]);
        robot.intake.in();
        driveTo(run[1]);
        robot.intake.stop();
    }

    private void park() {
        robot.snap.release();
        robot.shooter.stopFlywheel();
        // The long drive here is on wheel odometry alone, which ended 8-18 in short in practice,
        // and the spot only reaches a few inches into the zone. So drive there gently, then creep
        // straight at the wall until the wheels stop: against the wall the robot is surely in.
        Pose2d spot = SnapGoals.park(robot.pose(), robot.alliance);
        robot.snap.driveTo(spot, Constants.PARK_MAX_DRIVE_POWER);
        ElapsedTime timer = new ElapsedTime();
        while (tick() && timer.seconds() < DRIVE_TIMEOUT_SECONDS) {
            if (robot.snap.updateRoute()) {
                break;
            }
        }
        creepIntoWall(spot);
        robot.drive.stop();
        while (tick()) {
            idle();
        }
    }

    /** Drives straight toward the wall {@code spot} faces at low power until the wheels stall. */
    private void creepIntoWall(Pose2d spot) {
        // Park spots face along Y; which way round depends on the turn needed. The wall is our own.
        double wallY = robot.alliance == Alliance.RED ? -1 : 1;
        double towardWall = Math.signum(Math.sin(robot.pose().heading) * wallY);
        if (towardWall == 0) {
            return;
        }
        double start = robot.drive.forwardInches();
        double lastMoved = start;
        ElapsedTime sinceMoved = new ElapsedTime();
        ElapsedTime total = new ElapsedTime();
        while (tick() && total.seconds() < 4) {
            double now = robot.drive.forwardInches();
            if (Math.abs(now - start) > Constants.PARK_CREEP_MAX_IN) {
                break;
            }
            if (Math.abs(now - lastMoved) > 0.3) {
                lastMoved = now;
                sinceMoved.reset();
            } else if (sinceMoved.seconds() > 0.4 && total.seconds() > 0.5) {
                break; // Wheels have stopped: against the wall.
            }
            robot.drive.arcade(towardWall * Constants.PARK_CREEP_POWER, 0);
        }
        robot.drive.stop();
    }

    private void driveTo(Pose2d destination) {
        robot.snap.driveTo(destination);
        ElapsedTime timer = new ElapsedTime();
        while (tick() && timer.seconds() < DRIVE_TIMEOUT_SECONDS) {
            if (robot.snap.updateRoute()) {
                break;
            }
        }
        robot.drive.stop();
    }

    private void pause(int seconds) {
        ElapsedTime timer = new ElapsedTime();
        while (tick() && timer.seconds() < seconds) {
            idle();
        }
    }

    private boolean mustPark() {
        return matchTimer.seconds() > Constants.AUTO_PARK_BY_SECONDS;
    }

    /** Runs at the top of every auto loop, and keeps teleop's starting pose up to date. */
    private boolean tick() {
        if (!opModeIsActive()) {
            return false;
        }
        robot.update();
        robot.saveMatchState();
        shotLog.update(robot, matchTimer.seconds());
        shotCam.update(robot, matchTimer.seconds());
        driveLog.update(robot, matchTimer.seconds(), true); // All of auto: it is short.
        telemetry.addData("Time", "%.1f", matchTimer.seconds());
        shotLog.addTelemetry(telemetry);
        robot.addTelemetry(telemetry);
        telemetry.update();
        return true;
    }
}
