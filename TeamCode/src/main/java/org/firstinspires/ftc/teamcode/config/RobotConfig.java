package org.firstinspires.ftc.teamcode.config;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;

/**
 * EVERY robot-specific number lives here. Change this file first.
 *
 * The drive and intake names and directions are the ones from our first test program ("Mecanum Drive"),
 * so the robot configuration that already works needs no changes. The launcher names and numbers
 * are from goBILDA's StarterBot example code.
 * Names must match the device names in your Driver Station robot configuration.
 * Anything marked TUNE has a reasonable default but should be measured on your robot.
 * Any device that is missing from the configuration is skipped (the code still runs),
 * and telemetry tells you which ones it could not find.
 */
public final class RobotConfig {
    private RobotConfig() {}

    // =====================================================================
    // Drivetrain (mecanum)
    // =====================================================================
    // StarterBot: 4 x goBILDA 5203 312 rpm motors, 104 mm GripForce mecanum wheels (Strafer chassis)
    public static String FRONT_LEFT = "frontLeft";
    public static String FRONT_RIGHT = "frontRight";
    public static String BACK_LEFT = "backLeft";
    public static String BACK_RIGHT = "backRight";
    /** Run "Test 02: Drive Motors" first. If a wheel spins backward, flip its flag here. */
    public static boolean REVERSE_FRONT_LEFT = true;
    public static boolean REVERSE_BACK_LEFT = true;
    public static boolean REVERSE_FRONT_RIGHT = false;
    public static boolean REVERSE_BACK_RIGHT = false;

    // =====================================================================
    // Odometry (where are we on the field?)
    // =====================================================================
    // --- goBILDA Pinpoint computer + 2 odometry pods (our main system) ---
    /** false = ignore the Pinpoint and use the drive motor encoders. Also happens by itself if it is missing. */
    public static boolean USE_PINPOINT = true;
    public static String PINPOINT = "pinpoint";
    /** We bought the 4-Bar pods. Set true only if the robot has the older Swingarm pods. */
    public static boolean SWINGARM_PODS = false;
    /** Run "Test 03: Odometry". Push the robot forward: x must go UP. Push it left: y must go UP. */
    public static boolean REVERSE_FORWARD_POD = false;
    public static boolean REVERSE_STRAFE_POD = false;
    /** MEASURE (Test 03 does it for you): how far LEFT of the robot's center the forward pod is. Right = negative. */
    public static double FORWARD_POD_LEFT_IN = 0.0;
    /** MEASURE (Test 03 does it for you): how far in FRONT of the center the sideways pod is. Behind = negative. */
    public static double STRAFE_POD_FORWARD_IN = 0.0;

    // --- Drive motor encoders + hub gyro (the backup system) ---
    // goBILDA 5203 312 rpm motor (537.7 ticks per turn) with 104 mm mecanum wheels.
    public static double DRIVE_TICKS_PER_REV = 537.7;
    public static double DRIVE_WHEEL_DIAMETER_IN = 4.094;  // 104 mm
    /**
     * Mecanum wheels slip when going sideways, so the robot moves less than the wheels say.
     * TUNE: push it 48 in sideways and set this to 48 / (distance shown with this at 1.0).
     */
    public static double STRAFE_MULTIPLIER = 0.9;

    // --- IMU (built into the Control Hub) ---
    public static String IMU_NAME = "imu";
    public static RevHubOrientationOnRobot.LogoFacingDirection HUB_LOGO =
            RevHubOrientationOnRobot.LogoFacingDirection.UP;
    public static RevHubOrientationOnRobot.UsbFacingDirection HUB_USB =
            RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;

    // =====================================================================
    // Intake
    // =====================================================================
    // StarterBot: one intake motor + two continuous-rotation servos spinning the Gecko wheels.
    public static String INTAKE = "intake";
    public static boolean REVERSE_INTAKE = false;
    public static String INTAKE_SERVO_LEFT = "leftIntake";
    public static String INTAKE_SERVO_RIGHT = "rightIntake";
    public static boolean REVERSE_INTAKE_SERVO_LEFT = true;
    public static boolean REVERSE_INTAKE_SERVO_RIGHT = false;
    public static double INTAKE_POWER = 1.0;
    public static double OUTTAKE_POWER = -0.6;
    /** Intake speed while it pushes balls up to the launcher (goBILDA example adds 0.5). */
    public static double TRANSFER_POWER = 0.5;

    // =====================================================================
    // Launcher (flywheel + windmill feeder). Only launching into an upward-facing CELL can TIP the HIVE (G417).
    // =====================================================================
    // StarterBot: one launcher motor (5203 with the 1:1 conversion kit, 28 ticks/rev) and a
    // continuous-rotation "windmill" servo that feeds balls into it.
    public static String FLYWHEEL = "launcher";
    /** Second launcher motor, if you add one. Skipped when it is not in the configuration. */
    public static String FLYWHEEL_2 = "launcher2";
    public static boolean REVERSE_FLYWHEEL = false;
    public static boolean REVERSE_FLYWHEEL_2 = true;
    public static double FLYWHEEL_TICKS_PER_REV = 28;
    /** goBILDA example: 1250 ticks/s = 2678 rpm. TUNE: find the speed that lands in the CELL. */
    public static double LAUNCH_RPM = 2678;
    /** The dashboard can't ask for more than this. */
    public static double LAUNCH_MAX_RPM = 5000;
    /** goBILDA example feeds once above 1200 ticks/s (2571 rpm). */
    public static double LAUNCH_RPM_TOLERANCE = 107;
    /** Velocity PIDF for the launcher (goBILDA example values). */
    public static double FLY_P = 40, FLY_I = 0, FLY_D = 0, FLY_F = 12.5;

    public static String FEEDER_SERVO = "windmillServo";
    public static boolean REVERSE_FEEDER = true;
    public static double FEEDER_POWER = 1.0;
    /** Feed time per ball (only counted while the launcher is up to speed). TUNE */
    public static double FEED_SECONDS_PER_BALL = 0.40;

    // =====================================================================
    // Limelight 3A
    // =====================================================================
    public static String LIMELIGHT = "limelight";
    /** Where the Limelight sends its live video (its usual port; the dashboard also tries this + 2). */
    public static int CAMERA_VIDEO_PORT = 5800;
    /** Where the Limelight takes settings (its REST API). */
    public static int CAMERA_SETTINGS_PORT = 5807;
    /** Pipeline slot with the AprilTag (fiducial, 36h11) pipeline. Used to aim at the HIVE. */
    public static int PIPELINE_APRILTAG = 0;
    /** Pipeline slot with the pollen neural detector from limelight/model. */
    public static int PIPELINE_POLLEN = 2;
    /** Spare pipeline slot for the color picture in the dashboard's ball test. */
    public static int PIPELINE_COLOR = 9;
    public static double POLLEN_MIN_CONFIDENCE = 0.5;
    /** If the camera is mounted upside down, set true (flips tx). */
    public static boolean CAMERA_UPSIDE_DOWN = false;

    // Pollen chase (from the BIOBUZZ pollen-vision repo by Teams 5193 / 10653, MIT)
    public static double CHASE_MAX_DRIVE = 0.35;
    public static double CHASE_MAX_TURN = 0.30;
    public static double CHASE_TURN_KP = 0.02;     // turn power per degree of tx
    public static double CHASE_TX_DEADBAND_DEG = 2.0;
    public static double CHASE_FAR_AREA = 0.02;    // full speed while the ball is smaller than this
    public static double CHASE_STOP_AREA = 0.14;   // ball is at the intake: stop (TUNE for your camera height)
    /** The ball must be this close to straight ahead before we roll over it. */
    public static double CHASE_LINED_UP_DEG = 6.0;
    public static double CHASE_LOST_TIMEOUT_S = 0.5;
    /** Ball reached the intake: roll over it at this power for this long. TUNE */
    public static double PICKUP_POWER = 0.25;
    public static double PICKUP_SECONDS = 0.6;
    /**
     * G407 (never hold more than 4). There is no ball sensor, so one pickup counts EVERY ball the
     * intake could reach: this far to each side, and this far behind the nearest ball. Measured in
     * ball widths. Bigger = safer, but collects fewer. Check with Test 09.
     */
    public static double REACH_SIDE_BALLS = 2.0;
    public static double REACH_DEEP_BALLS = 2.0;
    /** Turn at this power to look for POLLEN, and give up after this long with none in view. */
    public static double LOOK_AROUND_POWER = 0.25;
    public static double LOOK_AROUND_SECONDS = 5.0;

    // HIVE aiming from the AprilTags on the bottom of each CELL
    public static double AIM_TURN_KP = 0.025;      // turn power per degree of tx
    public static double AIM_MAX_TURN = 0.35;
    public static double AIM_TOLERANCE_DEG = 1.5;
    /** Shooter not centered on the camera? Put the tx (degrees) the camera reads when the shot is lined up. */
    public static double AIM_TX_OFFSET_DEG = 0.0;

    // =====================================================================
    // Autonomous driving
    // =====================================================================
    public static double MOVE_KP = 0.055;          // power per inch of position error
    public static double TURN_KP = 1.4;            // power per radian of heading error
    public static double MOVE_MAX_POWER = 0.75;
    public static double TURN_MAX_POWER = 0.6;
    public static double MOVE_MIN_POWER = 0.09;    // enough to overcome friction
    public static double POSITION_TOLERANCE_IN = 1.0;
    public static double HEADING_TOLERANCE_DEG = 2.0;
    /** It must stay on target this long, so it does not count a spot it is sliding through. */
    public static double SETTLE_SECONDS = 0.10;
    /** Only launch when we are this close to the launch spot (and roughly facing the HIVE). */
    public static double LAUNCH_SPOT_TOLERANCE_IN = 8.0;
    public static double LAUNCH_HEADING_TOLERANCE_DEG = 8.0;

    // =====================================================================
    // Match rules (BIOBUZZ 2026-27)
    // =====================================================================
    public static double AUTO_SECONDS = 30.0;
    /** Auto drops whatever it is doing at this time and drives to PARK (5 pts + SWARM RP). TUNE */
    public static double AUTO_PARK_DEADLINE_S = 25.0;
    /** G407: never CONTROL more than 4 scoring elements. */
    public static int MAX_CONTROLLED = 4;
    /**
     * G402: in AUTO, keep the robot CENTER at least this far from the center line.
     * An 18 in robot turned 45 degrees sticks out 12.7 in, plus a little room to brake.
     */
    public static double AUTO_SIDE_MARGIN_IN = 16.0;

    // ------------------------------------------------------------------ robot size
    /** Front to back, in inches. The dashboard draws the robot this big. */
    public static double ROBOT_LENGTH_IN = 18;
}
