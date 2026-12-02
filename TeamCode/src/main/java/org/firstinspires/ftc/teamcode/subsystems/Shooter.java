package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.core.SpeedSettle;

/** Flywheel and feeder servo. Pollen is only fed once the flywheel is up to speed. */
public final class Shooter {
    private final DcMotorEx flywheel;
    private final CRServo feeder;
    private final SpeedSettle settle = new SpeedSettle(Constants.FLYWHEEL_SETTLE_SECONDS);

    private double target;
    private double velocity;
    private boolean feedAllowed;
    private double feedPower;

    public Shooter(HardwareMap hardwareMap) {
        flywheel = hardwareMap.get(DcMotorEx.class, Constants.FLYWHEEL);
        feeder = hardwareMap.get(CRServo.class, Constants.FEEDER);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    /** Call once per loop. */
    public void update() {
        velocity = flywheel.getVelocity();
        if (target > 0) {
            settle.add(now(), velocity - target);
        } else {
            settle.clear();
        }
    }

    public void spin(double ticksPerSecond) {
        if (Math.abs(ticksPerSecond - target) > 0.5) { // Each write to the hub costs loop time.
            target = ticksPerSecond;
            flywheel.setVelocity(ticksPerSecond);
        }
    }

    public void reverse() {
        target = 0;
        flywheel.setPower(Constants.FLYWHEEL_REVERSE_POWER);
    }

    public void stopFlywheel() {
        target = 0;
        feedAllowed = false;
        flywheel.setPower(0);
    }

    public void feed(double power) {
        feedPower = power;
        feeder.setPower(power);
    }

    /** True while the feeder is pushing Pollen toward the flywheel. */
    public boolean feeding() {
        return feedPower > 0;
    }

    /**
     * True when it is safe to feed. Feeding starts once the flywheel has stayed within the tolerance
     * for FLYWHEEL_SETTLE_SECONDS (so not while overshooting during spin-up), then
     * keeps going through the dip each shot causes until {@link #holdFire} or the flywheel stops.
     * Stopping on the dip would leave a Pollen pressed against the wheel, holding it below speed so
     * feeding never restarted.
     */
    public boolean readyToFeed(double tolerance) {
        if (target <= 0) {
            feedAllowed = false;
        } else if (settled(tolerance)) {
            feedAllowed = true;
        }
        return feedAllowed;
    }

    /** The next feed waits for the flywheel to be up to speed again. */
    public void holdFire() {
        feedAllowed = false;
    }

    /**
     * Within {@code tolerance} and has stayed there for FLYWHEEL_SETTLE_SECONDS, allowing for the
     * coarse speed readings (FLYWHEEL_READING_STEP).
     */
    public boolean settled(double tolerance) {
        return target > 0 && settle.settled(now(), tolerance + Constants.FLYWHEEL_READING_STEP / 2);
    }

    public boolean atSpeed(double tolerance) {
        return target > 0 && Math.abs(velocity - target) <= tolerance;
    }

    public double velocity() {
        return velocity;
    }

    public double target() {
        return target;
    }

    private static double now() {
        return System.nanoTime() / 1e9;
    }
}
