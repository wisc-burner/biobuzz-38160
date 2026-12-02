package org.firstinspires.ftc.teamcode;

/**
 * Every number a student should need to tune lives here.
 *
 * Units are inches, seconds and degrees unless the name says otherwise.
 * Values marked ESTIMATE have not been measured on a real robot yet.
 * TeamCode/README.md lists the order to tune them in.
 *
 * This file must stay free of FTC SDK imports so the core package can be tested on a laptop.
 */
public final class Constants {
    private Constants() {}

    // Robot configuration names. The first six match REV's REVStarterBot2026.xml.
    public static final String LEFT_DRIVE = "leftDrive";
    public static final String RIGHT_DRIVE = "rightDrive";
    public static final String INTAKE = "intakeMotor";
    public static final String FLYWHEEL = "flywheel";
    public static final String FEEDER = "crServo";
    public static final String POKER = "pollenServo";
    public static final String WEBCAM = "Webcam 1";
    public static final String IMU = "imu";

    // Robot shape.
    public static final double ROBOT_LENGTH_IN = 17;            // ESTIMATE: measure bumper to bumper.
    public static final double ROBOT_WIDTH_IN = 16;             // ESTIMATE
    /** Left wheel center to right wheel center. ESTIMATE: only used to check the IMU is not stuck. */
    public static final double TRACK_WIDTH_IN = 14;
    /** Inferred from REV's auto, which backs away from the wall to launch. Verify in Diagnostics. */
    public static final boolean LAUNCHER_FACES_REAR = true;
    /** REV's docs say "side", one code comment says "front". Check your robot. */
    public static final boolean POKER_ON_LEFT = false;
    public static final double POKER_FORWARD_IN = -4;           // ESTIMATE: poker ahead of robot center.
    /** The lowest point of a Hive is 30.6 in above the tiles (manual Figure 9-10). */
    public static final boolean CAN_DRIVE_UNDER_HIVE = true;

    // Drivetrain.
    /** ESTIMATE: 28 CPR * 3.61 * 5.23 UltraPlanetary stages / (90 mm wheel circumference). */
    public static final double DRIVE_TICKS_PER_IN = 47.5;
    public static final double STICK_DEADBAND = 0.05;
    public static final double DRIVER_TURN_SCALE = 0.8;
    /**
     * Turn power added per unit of forward power, to cancel the drivetrain's pull. Measured Nov 21:
     * 9 ft straight with the launcher leading veered 15 in left (about 16 deg of turn). Positive
     * turns clockwise when driving launcher-first. Tune: drive 9 ft each way, adjust until straight.
     */
    public static final double DRIVE_VEER_TRIM = 0.03;
    /**
     * Fastest the driver's forward power may change, per second, either way. 2.5 means stopped to
     * full in 0.4 s, and full forward to full reverse in 0.8 s. Lower it if the robot still tips.
     */
    public static final double DRIVER_MAX_ACCEL = 2.5;

    // Self-driving (DriveController). Powers are 0 to 1.
    public static final double AUTO_MAX_DRIVE_POWER = 0.7;
    public static final double AUTO_MAX_TURN_POWER = 0.6;
    public static final double AUTO_MIN_DRIVE_POWER = 0.08;     // Just enough to overcome friction.
    public static final double AUTO_MIN_TURN_POWER = 0.12;
    public static final double AUTO_DRIVE_KP = 0.04;            // Power per inch of error.
    public static final double AUTO_TURN_KP = 1.2;              // Power per radian of error.
    public static final double AUTO_MAX_ACCEL = 2.5;            // Power per second while speeding up.
    public static final double POSITION_TOLERANCE_IN = 2.5;
    public static final double HEADING_TOLERANCE_DEG = 2.5;
    public static final double WAYPOINT_TOLERANCE_IN = 6;
    /**
     * Closer than this to the end, stop pointing at it: just drive straight forward or back, then
     * turn to the final heading. Turning to face a point this near chased camera noise in circles.
     */
    public static final double FINAL_APPROACH_IN = 6;
    /** Stop driving and turn on the spot when pointed this far off the path. */
    public static final double MAX_DRIVE_HEADING_ERROR_DEG = 50;
    /**
     * Self-driving gives up after turning this many full circles without arriving. A real drive
     * needs at most about one. Seen at competition: SCORE driving sometimes spun in circles.
     */
    public static final double MAX_SPIN_TURNS = 1.5;
    /** Space kept between robot center and field obstacles when planning a route. */
    public static final double ROUTE_CLEARANCE_IN = 11;

    // Launcher. The +/-20 and +/-50 windows are REV's own values.
    public static final double TELEOP_VELOCITY_TOLERANCE = 13;
    public static final double AUTO_VELOCITY_TOLERANCE = 30;
    /**
     * Feeding waits until the flywheel has stayed within tolerance this long. Spinning up, it
     * overshoots by 200+ and takes about a second to come back; feeding as it first passed
     * through the target sent the first Pollen over the bin.
     */
    public static final double FLYWHEEL_SETTLE_SECONDS = 0.25;
    /**
     * The hub reports flywheel speed in steps of this size (1260, 1280, ...), so a reading can be
     * up to half a step from the true speed. Settling allows for that on top of the tolerance;
     * without it, a target of 1274 read as 1260 (14 off) every few loops and never fed.
     */
    public static final double FLYWHEEL_READING_STEP = 20;
    public static final double FLYWHEEL_REVERSE_POWER = -0.55;
    /**
     * A drop this big from steady speed, while feeding, counts as a shot. Was 60, which missed shots:
     * speed reads in steps of 20, so a real 50 dip can read as 40. ESTIMATE: check against real shots.
     */
    public static final double SHOT_DIP_TICKS_PER_SEC = 40;
    /** Time the feeder must run per Pollen in auto. ESTIMATE */
    public static final double FEED_SECONDS_PER_POLLEN = 1.0;

    /**
     * {shot distance, flywheel ticks/s}, shortest distance first. Shot distance is robot center to
     * the Cell opening along the floor, as Diagnostics shows it. Speeds between rows are blended and
     * speeds past either end are held. Every shot uses this table, including when the robot does not
     * know where it is: then it assumes it is at SHOT_DISTANCE_IN.
     * Measured Nov 21 on a competition field, after the camera pitch fix: 1246 scored 7 of 7 from
     * 43 in, but in matches +25 above that landed 2 in under the bin's rim and +75 went over, so
     * every row is +50. The outer rows are ESTIMATES that keep the old slope. Re-measure them.
     */
    public static final double[][] SHOT_TABLE = {
            {30, 1215},
            {43, 1290},
            {56, 1365},
    };

    // Where the robot likes to shoot from.
    /**
     * Robot center to the Cell opening, along the floor, where self-driving goes to shoot, as
     * Diagnostics shows it. Measured Nov 21 on a competition field: nothing scores from 40 in or
     * closer, 41 is best, and at 40 straight on the back is only a couple of inches off the wall.
     * The window is narrow, so self-driving stops within SHOT_POSITION_TOLERANCE_IN of this.
     */
    public static final double SHOT_DISTANCE_IN = 42;
    /** Closer than this, self-driving backs up to SHOT_DISTANCE_IN instead of shooting from there. */
    public static final double SHOT_MIN_DISTANCE_IN = 41;
    /**
     * How close to SHOT_DISTANCE_IN self-driving must stop, along the robot. Tighter than
     * POSITION_TOLERANCE_IN because a little short misses and a little long hits the wall.
     */
    public static final double SHOT_POSITION_TOLERANCE_IN = 0.75;
    /** Allowed shot positions fan out this far either side of straight-on. */
    public static final double SHOT_SECTOR_DEG = 30;
    /** Between SHOT_MIN_DISTANCE_IN and this far pasta SHOT_DISTANCE_IN: turn to aim without driving. */
    public static final double SHOT_BAND_IN = 5;
    /** How many inches of driving one radian of extra turning is worth. */
    public static final double TURN_COST_IN_PER_RAD = 8;
    /** Straight-on shots are more reliable; extra inches charged per radian off-axis. */
    public static final double OFF_AXIS_COST_IN_PER_RAD = 12;

    // Poker. The arm is mounted so the end of the servo's travel (0) is just below down; moving
    // toward 1 swings it back up. Past about 0.5 it heads for the drive motor.
    public static final double POKER_DOWN = 0.06;               // Just off the end of travel so it holds itself up off the floor.
    public static final double POKER_UP = 0.4;                  // Tested: stands straight up.
    public static final double FLOWER_STANDOFF_IN = 13;         // ESTIMATE: robot center to Flower center.

    // Camera. Faces the launcher, tilted up, because the tags are on the underside of each Cell.
    /**
     * Positive means toward the intake. A tape said 3, but 0 is what makes the camera agree with the
     * wall check below (it also soaks up any error in ROBOT_LENGTH_IN and the real field size).
     */
    public static final double CAMERA_FORWARD_IN = 0;
    public static final double CAMERA_LEFT_IN = 0;              // ESTIMATE
    public static final double CAMERA_HEIGHT_IN = 12;           // ESTIMATE: above the tiles.
    /**
     * Wall check, the way to set this and CAMERA_FORWARD_IN: in Diagnostics, back the robot against
     * the rear wall, launcher straight on to the raised Cell. Raise or lower this until "height" reads
     * 58.4, then set CAMERA_FORWARD_IN so "shot distance" reads about 46. At 45 the height read 63.9
     * and distances read 9 in short, so self-driving backed into the wall (Nov 21, real field).
     * Re-check whenever the ghetto mount gets bumped.
     */
    public static final double CAMERA_PITCH_UP_DEG = 37;
    /**
     * Twist of the camera about its own lens axis. Positive: seen from behind the camera, looking
     * where it looks, its top leans left. Measured Nov 21 on the ghetto mount.
     */
    public static final double CAMERA_ROLL_DEG = 5;
    public static final double CAMERA_YAW_DEG = LAUNCHER_FACES_REAR ? 180 : 0;
    /**
     * Short avoids motion blur; too short is too dark to find tags far away. Tune it in
     * Diagnostics under field light: the shortest that still sees a Cell from across the field.
     */
    public static final int CAMERA_EXPOSURE_MS = 10;
    public static final int CAMERA_GAIN = 250;                  // Brightens short exposures. The C920 tops out at 255.
    /** Fixed focus, so the C920 does not hunt (and blur) while moving. 0 is far away. ESTIMATE */
    public static final double CAMERA_FOCUS = 0;
    public static final float TAG_DECIMATION = 2;

    // Shot camera (ShotCam): a few frames of every shot, saved on the hub for review afterwards.
    public static final boolean SHOT_CAM_ENABLED = true;          // Turn off if pose fixes slow down.
    public static final double SHOT_CAM_DELAY_SECONDS = 0.7;      // After the feeder starts.
    public static final double SHOT_CAM_SECONDS = 4;
    public static final double SHOT_CAM_FPS = 4;

    // Trusting the camera.
    public static final double FIX_GAIN = 0.25;                 // Fraction of each correction applied.
    public static final double FIX_GATE_IN = 18;                // Larger jumps are treated as suspect...
    public static final int FIX_REJECTS_TO_ACCEPT = 5;          // ...until this many arrive in a row.
    public static final double FIX_MAX_RANGE_IN = 110;
    public static final double FIX_MAX_TURN_DEG_PER_SEC = 120;  // Blurry frames while spinning.
    public static final double FIX_HEIGHT_TOLERANCE_IN = 8;     // Sanity check on the solved tag height.
    public static final int FIX_MIN_PERCENT_VISIBLE = 50;
    /**
     * Ignore a Cell seen from further than this off straight out of its opening. Steep views put
     * the robot 5-10 in out and scattered (auto, Nov 21: 75 deg off, fixes wandered 10 in).
     */
    public static final double FIX_MAX_OFF_AXIS_DEG = 60;
    /** Consecutive frames that must agree before believing a Hive tipped. */
    public static final int HIVE_FLIP_FRAMES = 5;

    // Match timing.
    public static final double TELEOP_SECONDS = 120;
    public static final double AUTO_PARK_BY_SECONDS = 24;       // Stop scoring and go park.
    /** The long drive to park is on wheel odometry alone; slower slips less. */
    public static final double PARK_MAX_DRIVE_POWER = 0.45;
    /**
     * After reaching the park spot, creep straight at the wall at this power until the wheels
     * stop. Against the wall the robot is sure to be in the zone, whatever odometry thinks.
     */
    public static final double PARK_CREEP_POWER = 0.25;
    /** Never creep further than this, in case the pose was badly wrong. */
    public static final double PARK_CREEP_MAX_IN = 30;
    public static final double RESUME_POSE_WINDOW_SECONDS = 30; // Auto's pose expires after this.
}
