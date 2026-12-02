package org.firstinspires.ftc.teamcode.core;

import static org.firstinspires.ftc.teamcode.Constants.AUTO_DRIVE_KP;
import static org.firstinspires.ftc.teamcode.Constants.AUTO_MAX_ACCEL;
import static org.firstinspires.ftc.teamcode.Constants.AUTO_MAX_DRIVE_POWER;
import static org.firstinspires.ftc.teamcode.Constants.AUTO_MAX_TURN_POWER;
import static org.firstinspires.ftc.teamcode.Constants.AUTO_MIN_DRIVE_POWER;
import static org.firstinspires.ftc.teamcode.Constants.AUTO_MIN_TURN_POWER;
import static org.firstinspires.ftc.teamcode.Constants.AUTO_TURN_KP;
import static org.firstinspires.ftc.teamcode.Constants.FINAL_APPROACH_IN;
import static org.firstinspires.ftc.teamcode.Constants.HEADING_TOLERANCE_DEG;
import static org.firstinspires.ftc.teamcode.Constants.MAX_DRIVE_HEADING_ERROR_DEG;
import static org.firstinspires.ftc.teamcode.Constants.MAX_SPIN_TURNS;
import static org.firstinspires.ftc.teamcode.Constants.POSITION_TOLERANCE_IN;
import static org.firstinspires.ftc.teamcode.Constants.WAYPOINT_TOLERANCE_IN;

import java.util.Collections;
import java.util.List;

/**
 * Drives a tank robot along a route, then turns to the final heading.
 *
 * A tank robot cannot strafe, so the plan is always: point at the next waypoint, drive, and rotate
 * at the end. It drives whichever way round (forwards or backwards) needs the least turning.
 *
 * Near the end it stops pointing at the goal. A couple of inches of camera noise swings the
 * direction to a point that close by a long way, and turning to follow it never finishes.
 */
public final class DriveController {
    /** Powers for {@code Drive.arcade}. Positive turn is counter-clockwise. */
    public static final class Command {
        public final double forward;
        public final double turn;

        Command(double forward, double turn) {
            this.forward = forward;
            this.turn = turn;
        }
    }

    private static final double HEADING_TOLERANCE = Math.toRadians(HEADING_TOLERANCE_DEG);
    private static final double MAX_DRIVE_HEADING_ERROR = Math.toRadians(MAX_DRIVE_HEADING_ERROR_DEG);
    private static final double FLIP_DIRECTION_AT = Math.toRadians(110);
    /** When shooting, turn on the spot until aimed this well before driving to range. */
    private static final double AIM_BEFORE_DRIVING = Math.toRadians(15);
    /** Pushed further than tolerance * this while settling: go back to driving. */
    private static final double RESUME_FACTOR = 2;

    private List<Pose2d> route = Collections.emptyList();
    private int leg;
    private boolean reversing;
    private boolean finalApproach;
    private boolean settling;
    private boolean atGoal;
    private double lastForward;
    private double positionTolerance = POSITION_TOLERANCE_IN;
    private double maxDrivePower = AUTO_MAX_DRIVE_POWER;
    private double turned;
    private double lastHeading;
    private boolean gaveUp;
    private String phase = "";
    /** When shooting: the Cell to keep the launcher on, and how far from it to stop. */
    private Pose2d aimAt;
    private double aimRange;
    private double aimMinRange;

    public void follow(Pose2d robot, List<Pose2d> newRoute) {
        follow(robot, newRoute, POSITION_TOLERANCE_IN);
    }

    /** @param tolerance how close to the end it must stop, along the robot, in inches */
    public void follow(Pose2d robot, List<Pose2d> newRoute, double tolerance) {
        aimAt = null;
        maxDrivePower = AUTO_MAX_DRIVE_POWER;
        positionTolerance = tolerance;
        route = newRoute;
        leg = 0;
        finalApproach = false;
        settling = false;
        atGoal = false;
        turned = 0;
        lastHeading = robot.heading;
        gaveUp = false;
        chooseDirection(robot);
    }

    /**
     * Like {@link #follow}, but the end is a shot: near it, aim the launcher at {@code target} first,
     * then drive straight along that line until {@code range} inches from it. Stopping on a point
     * left sideways error that became range error once it turned to aim, and the shot window is
     * only a couple of inches deep.
     */
    public void followToShoot(Pose2d robot, List<Pose2d> newRoute, Pose2d target, double range,
                              double minRange, double tolerance) {
        follow(robot, newRoute, tolerance);
        aimAt = target;
        aimRange = range;
        aimMinRange = minRange;
    }

    /** Caps forward power for the current route, e.g. to slip less on a long drive. */
    public void setMaxDrivePower(double power) {
        maxDrivePower = power;
    }

    /** True once the robot is on the final pose. Stays live: a shove clears it until recovered. */
    public boolean atGoal() {
        return atGoal;
    }

    /** True if it spun {@code MAX_SPIN_TURNS} without arriving and stopped. Cleared by {@link #follow}. */
    public boolean gaveUp() {
        return gaveUp;
    }

    /** What it is doing right now, for telemetry. */
    public String phase() {
        return phase;
    }

    public Command update(Pose2d robot, double dt) {
        if (route.isEmpty()) {
            return new Command(0, 0);
        }
        turned += Math.abs(Pose2d.wrap(robot.heading - lastHeading));
        lastHeading = robot.heading;
        if (!atGoal && turned > MAX_SPIN_TURNS * 2 * Math.PI) {
            gaveUp = true;
        }
        if (gaveUp) {
            lastForward = 0;
            phase = String.format("STOPPED: spun %.1f turns without arriving", turned / (2 * Math.PI));
            return new Command(0, 0);
        }
        Pose2d goal = route.get(route.size() - 1);
        if (leg < route.size() - 1 && robot.distanceTo(route.get(leg)) < WAYPOINT_TOLERANCE_IN) {
            leg++;
            chooseDirection(robot);
        }

        boolean lastLeg = leg == route.size() - 1;
        double distanceToGoal = robot.distanceTo(goal);
        if (lastLeg && distanceToGoal < FINAL_APPROACH_IN) {
            finalApproach = true;
        } else if (finalApproach && distanceToGoal > FINAL_APPROACH_IN * RESUME_FACTOR) {
            finalApproach = false; // Shoved well away: drive back properly.
            settling = false;
            chooseDirection(robot);
        }

        if (finalApproach && aimAt != null) {
            return aim(robot, dt);
        }
        if (finalApproach) {
            // How far the goal is straight ahead (negative: behind). Sideways error is left alone.
            double along = (goal.x - robot.x) * Math.cos(robot.heading)
                    + (goal.y - robot.y) * Math.sin(robot.heading);
            if (Math.abs(along) < positionTolerance) {
                settling = true;
            } else if (Math.abs(along) > positionTolerance * RESUME_FACTOR) {
                settling = false;
            }
            if (!settling) {
                atGoal = false;
                phase = String.format("final: %.1f in %s", Math.abs(along), along > 0 ? "ahead" : "behind");
                double forward = Math.copySign(drivePower(Math.abs(along)), along);
                return new Command(limitAcceleration(forward, dt), 0);
            }
            double headingError = Pose2d.wrap(goal.heading - robot.heading);
            atGoal = Math.abs(headingError) < HEADING_TOLERANCE;
            if (atGoal) {
                turned = 0; // Corrections after a shove start a fresh count.
            }
            phase = String.format("final: turning, %.0f deg off", Math.toDegrees(headingError));
            lastForward = 0;
            return new Command(0, atGoal ? 0 : turnPower(headingError));
        }
        atGoal = false;

        Pose2d target = route.get(leg);
        double headingError = travelError(robot, target);
        if (Math.abs(headingError) > FLIP_DIRECTION_AT) {
            reversing = !reversing; // Overshot the target: back up rather than turn all the way round.
            headingError = travelError(robot, target);
        }

        double forward = 0;
        if (Math.abs(headingError) < MAX_DRIVE_HEADING_ERROR) {
            double remaining = RoutePlanner.length(robot, route.subList(leg, route.size()));
            forward = drivePower(remaining) * Math.cos(headingError) * (reversing ? -1 : 1);
        }
        phase = String.format("leg %d/%d %s, %.0f deg off, %.0f in to go, turned %.1f",
                leg + 1, route.size(), reversing ? "backward" : "forward", Math.toDegrees(headingError),
                distanceToGoal, turned / (2 * Math.PI));
        return new Command(limitAcceleration(forward, dt), turnPower(headingError));
    }

    private Command aim(Pose2d robot, double dt) {
        double toTarget = robot.bearingTo(aimAt);
        double headingError = Pose2d.wrap(Field.launcherAimedAlong(toTarget) - robot.heading);
        double rangeError = robot.distanceTo(aimAt) - aimRange; // Positive: too far away.
        // Driving forward one inch changes the range by this much.
        double rangePerInch = -Math.cos(toTarget - robot.heading);
        // Never settle closer than minRange: in qual 7 it settled at 40.7 in, within tolerance of
        // 41.5 but too close to score.
        boolean tooClose = robot.distanceTo(aimAt) < aimMinRange;
        if (Math.abs(rangeError) < positionTolerance && !tooClose) {
            settling = true;
        } else if (Math.abs(rangeError) > positionTolerance * RESUME_FACTOR || tooClose) {
            settling = false;
        }
        boolean aimed = Math.abs(headingError) < HEADING_TOLERANCE;
        double turn = aimed ? 0 : turnPower(headingError);
        if (!settling && Math.abs(headingError) < AIM_BEFORE_DRIVING) {
            atGoal = false;
            phase = String.format("aim: %.1f in too %s", Math.abs(rangeError), rangeError > 0 ? "far" : "close");
            double forward = -Math.signum(rangeError * rangePerInch) * drivePower(Math.abs(rangeError));
            return new Command(limitAcceleration(forward, dt), turn);
        }
        atGoal = settling && aimed;
        if (atGoal) {
            turned = 0; // Corrections after a shove start a fresh count.
        }
        phase = String.format("aim: turning, %.0f deg off", Math.toDegrees(headingError));
        lastForward = 0;
        return new Command(0, turn);
    }

    private double travelError(Pose2d robot, Pose2d target) {
        double travelDirection = robot.bearingTo(target) + (reversing ? Math.PI : 0);
        return Pose2d.wrap(travelDirection - robot.heading);
    }

    private void chooseDirection(Pose2d robot) {
        Pose2d target = route.get(leg);
        double bearing = robot.bearingTo(target);
        double forwardsTurn = Math.abs(Pose2d.wrap(bearing - robot.heading));
        double backwardsTurn = Math.abs(Pose2d.wrap(bearing + Math.PI - robot.heading));
        if (leg == route.size() - 1) {
            forwardsTurn += Math.abs(Pose2d.wrap(target.heading - bearing));
            backwardsTurn += Math.abs(Pose2d.wrap(target.heading - bearing - Math.PI));
        }
        reversing = backwardsTurn < forwardsTurn;
    }

    private double limitAcceleration(double forward, double dt) {
        if (Math.abs(forward) > Math.abs(lastForward)) {
            double step = AUTO_MAX_ACCEL * dt;
            forward = lastForward + Math.max(-step, Math.min(step, forward - lastForward));
        }
        lastForward = forward;
        return forward;
    }

    private double drivePower(double inches) {
        return Math.min(maxDrivePower, AUTO_MIN_DRIVE_POWER + AUTO_DRIVE_KP * inches);
    }

    private static double turnPower(double radians) {
        double power = Math.min(AUTO_MAX_TURN_POWER, AUTO_MIN_TURN_POWER + AUTO_TURN_KP * Math.abs(radians));
        return Math.copySign(power, radians);
    }
}
