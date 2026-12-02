package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.core.ImuGuard;

/** Two-motor tank drivetrain and the Control Hub's IMU. */
public final class Drive {
    // Change these to match how the Control Hub is mounted, then check yaw in Diagnostics.
    private static final RevHubOrientationOnRobot.LogoFacingDirection HUB_LOGO =
            RevHubOrientationOnRobot.LogoFacingDirection.UP;
    private static final RevHubOrientationOnRobot.UsbFacingDirection HUB_USB =
            RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;

    private final DcMotorEx left;
    private final DcMotorEx right;
    private final IMU imu;
    private final ImuGuard imuGuard = new ImuGuard();
    /** Set while a background thread re-initializes the IMU; nothing else may touch it then. */
    private volatile boolean imuRestarting;
    private int logLinesSinceRestart;
    private int rejectedLogged;
    private double forward;

    public Drive(HardwareMap hardwareMap) {
        // The intake end is the front, so the motor configured as leftDrive is on the robot's right.
        // Flipping the front without swapping sides would leave turns backwards for the IMU.
        left = hardwareMap.get(DcMotorEx.class, Constants.RIGHT_DRIVE);
        right = hardwareMap.get(DcMotorEx.class, Constants.LEFT_DRIVE);
        right.setDirection(DcMotor.Direction.REVERSE);
        for (DcMotorEx motor : new DcMotorEx[] {left, right}) {
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // Encoders still count in this mode.
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        imu = hardwareMap.get(IMU.class, Constants.IMU);
        initializeImu();
    }

    /** @param turn counter-clockwise positive */
    public void arcade(double forward, double turn) {
        this.forward = forward;
        // The launcher leads when forward is negative (the intake is the front); the robot then
        // drifts counter-clockwise, so lean clockwise in proportion. See DRIVE_VEER_TRIM.
        turn += Constants.DRIVE_VEER_TRIM * forward;
        double leftPower = forward - turn;
        double rightPower = forward + turn;
        double scale = Math.max(1, Math.max(Math.abs(leftPower), Math.abs(rightPower)));
        left.setPower(leftPower / scale);
        right.setPower(rightPower / scale);
    }

    public void stop() {
        arcade(0, 0);
    }

    /** The forward power last asked for. */
    public double forwardPower() {
        return forward;
    }

    /** Average distance driven since init. Does not change when turning on the spot. */
    public double forwardInches() {
        return (left.getCurrentPosition() + right.getCurrentPosition()) / 2.0 / Constants.DRIVE_TICKS_PER_IN;
    }

    /**
     * Total turn since init according to the wheels, counter-clockwise positive. Rough, because
     * skid steering slips; only for checking the IMU.
     */
    public double wheelTurnRadians() {
        double inches = (right.getCurrentPosition() - left.getCurrentPosition()) / Constants.DRIVE_TICKS_PER_IN;
        return inches / Constants.TRACK_WIDTH_IN;
    }

    /**
     * Restarts the IMU, for when it has frozen. Takes a moment, so only call it with the robot
     * stopped. Yaw starts again from about 0, so the heading must be set afterwards.
     */
    public void restartImu() {
        if (imuRestarting) {
            return; // Already being restarted in the background.
        }
        imuGuard.restarting(System.nanoTime() / 1e9);
        initializeImu();
        imu.resetYaw();
    }

    /**
     * Yaw in radians, counter-clockwise positive. Failed IMU reads are dropped (the last good yaw is
     * kept), and an IMU that has stopped answering is re-initialized in the background. See
     * {@link ImuGuard} for why.
     */
    public double yawRadians() {
        if (imuRestarting) {
            return imuGuard.held();
        }
        YawPitchRollAngles angles = imu.getRobotYawPitchRollAngles();
        // On a failed read the SDK returns "no rotation" stamped with acquisition time 0.
        boolean valid = angles.getAcquisitionTime() != 0;
        double now = System.nanoTime() / 1e9;
        long rejectedBefore = imuGuard.rejectedReads();
        boolean wasSettling = imuGuard.settling();
        double yaw = imuGuard.update(now, valid, angles.getYaw(AngleUnit.RADIANS),
                angles.getPitch(AngleUnit.RADIANS), angles.getRoll(AngleUnit.RADIANS));
        // Log what the IMU says around trouble, a few lines at a time: right after a restart, and
        // readings thrown out as junk.
        boolean rejected = imuGuard.rejectedReads() > rejectedBefore;
        if ((wasSettling && logLinesSinceRestart < 15) || (rejected && rejectedLogged < 40)) {
            RobotLog.ww("Drive", "IMU %s: valid=%b yaw=%.1f pitch=%.1f roll=%.1f",
                    rejected ? "junk read" : "after restart", valid, angles.getYaw(AngleUnit.DEGREES),
                    angles.getPitch(AngleUnit.DEGREES), angles.getRoll(AngleUnit.DEGREES));
            if (rejected) {
                rejectedLogged++;
            } else {
                logLinesSinceRestart++;
            }
        }
        if (imuGuard.shouldRestart(now)) {
            imuGuard.restarting(now);
            logLinesSinceRestart = 0;
            restartImuInBackground();
        }
        return yaw;
    }

    /** How many times the IMU had to be re-initialized, and how many reads failed. For telemetry. */
    public String imuHealth() {
        return imuGuard.restarts() + " restarts, " + imuGuard.failedReads() + " failed reads, "
                + imuGuard.rejectedReads() + " junk reads";
    }

    public int imuRestarts() {
        return imuGuard.restarts();
    }

    private void restartImuInBackground() {
        imuRestarting = true;
        RobotLog.ww("Drive", "IMU stopped answering; re-initializing it (restart #%d)", imuGuard.restarts());
        Thread thread = new Thread(() -> {
            try {
                initializeImu();
            } catch (RuntimeException e) {
                RobotLog.ee("Drive", e, "IMU re-initialization failed");
            } finally {
                imuRestarting = false;
            }
        }, "ImuRestart");
        thread.setDaemon(true);
        thread.start();
    }

    private void initializeImu() {
        boolean ok = imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(HUB_LOGO, HUB_USB)));
        if (!ok) {
            RobotLog.ee("Drive", "IMU initialize() reported failure");
        }
    }
}
