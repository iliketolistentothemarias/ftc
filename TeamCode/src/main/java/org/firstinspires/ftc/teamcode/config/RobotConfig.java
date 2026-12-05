package org.firstinspires.ftc.teamcode.config;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;

/**
 * EVERY robot-specific number lives here. Change this file first.
 *
 * The defaults match the goBILDA FTC StarterBot with Mecanum Wheels (2026-27), including
 * the device names used in goBILDA's own example code, so the StarterBot needs no changes here.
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
    public static String FRONT_LEFT = "left_front_drive";
    public static String FRONT_RIGHT = "right_front_drive";
    public static String BACK_LEFT = "left_back_drive";
    public static String BACK_RIGHT = "right_back_drive";
    /** Run "Test: Drive Motors" first. If a wheel spins backward, flip its flag here. */
    public static boolean REVERSE_FRONT_LEFT = true;
    public static boolean REVERSE_BACK_LEFT = true;
    public static boolean REVERSE_FRONT_RIGHT = false;
    public static boolean REVERSE_BACK_RIGHT = false;

    // =====================================================================
    // Odometry (tick-based)
    // =====================================================================
    public enum OdometryMode {
        /** Two parallel dead wheels (left/right) + one perpendicular wheel. Most accurate. */
        THREE_DEAD_WHEELS,
        /** One parallel + one perpendicular dead wheel, heading from the hub IMU. */
        TWO_DEAD_WHEELS_IMU,
        /** No dead wheels: uses the 4 drive motor encoders, heading from the hub IMU. */
        DRIVE_ENCODERS_IMU
    }
    /**
     * Pick the one that matches your robot. The StarterBot has no odometry pods, so it uses
     * DRIVE_ENCODERS_IMU. If you add 2 goBILDA odometry pods, plug them into the 2 free motor
     * encoder ports on the Expansion Hub and switch to TWO_DEAD_WHEELS_IMU (more accurate).
     */
    public static OdometryMode ODOMETRY_MODE = OdometryMode.DRIVE_ENCODERS_IMU;

    // --- Drive-motor encoders (DRIVE_ENCODERS_IMU) ---
    // Defaults: goBILDA 5203 312 rpm (537.7 ticks/rev) with 104 mm mecanum wheels.
    public static double DRIVE_TICKS_PER_REV = 537.7;      // TUNE: your motor's ticks per output rev
    public static double DRIVE_WHEEL_DIAMETER_IN = 4.094;  // 104 mm
    public static double DRIVE_GEAR_RATIO = 1.0;           // wheel revs per motor output rev
    /** Mecanum wheels slip sideways. Push the robot 48 in sideways; set this to 48 / measured. TUNE */
    public static double STRAFE_MULTIPLIER = 1.1;

    // --- Dead wheels (THREE_DEAD_WHEELS / TWO_DEAD_WHEELS_IMU) ---
    // A dead wheel plugs into a motor port's encoder input. Its "name" is the name of the
    // MOTOR configured on that port (e.g. if the left pod is on the frontLeftMotor port,
    // set ODO_LEFT = "frontLeftMotor").
    public static String ODO_LEFT = "odoLeft";
    public static String ODO_RIGHT = "odoRight";   // also used as the single parallel wheel in TWO_DEAD_WHEELS_IMU
    public static String ODO_PERP = "odoPerp";
    // Defaults: goBILDA 4-Bar / Swingarm pod, 2000 ticks/rev, 32 mm wheel.
    // REV Through Bore encoder + 35 mm wheel: 8192 ticks/rev, 1.378 in.
    public static double DEAD_WHEEL_TICKS_PER_REV = 2000;
    public static double DEAD_WHEEL_DIAMETER_IN = 1.26;
    /** Run "Test: Odometry". Push the robot forward: left/right must count UP. Push left: perp must count UP. */
    public static boolean REVERSE_ODO_LEFT = false;
    public static boolean REVERSE_ODO_RIGHT = false;
    public static boolean REVERSE_ODO_PERP = false;
    /** Distance between the left and right dead wheels (THREE_DEAD_WHEELS). TUNE with the spin test. */
    public static double TRACK_WIDTH_IN = 12.0;
    /** How far the perpendicular wheel is in FRONT of the robot's center (negative = behind). */
    public static double PERP_FORWARD_OFFSET_IN = -6.0;
    /** TWO_DEAD_WHEELS_IMU: how far LEFT of center the parallel wheel is (negative = right). */
    public static double PARALLEL_LEFT_OFFSET_IN = -6.0;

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
    public static String INTAKE_SERVO_LEFT = "left_intake_servo";
    public static String INTAKE_SERVO_RIGHT = "right_intake_servo";
    public static boolean REVERSE_INTAKE_SERVO_LEFT = false;
    public static boolean REVERSE_INTAKE_SERVO_RIGHT = true;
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
    /** Pipeline slot with the AprilTag (fiducial, 36h11) pipeline. Used to aim at the HIVE. */
    public static int PIPELINE_APRILTAG = 0;
    /** Pipeline slot with the pollen neural detector from limelight/model. */
    public static int PIPELINE_POLLEN = 2;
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
    public static double CHASE_LOST_TIMEOUT_S = 0.5;

    // HIVE aiming from the AprilTags on the bottom of each CELL
    public static double AIM_TURN_KP = 0.025;      // turn power per degree of tx
    public static double AIM_MAX_TURN = 0.35;
    public static double AIM_TOLERANCE_DEG = 1.5;
    /** Shooter not centered on the camera? Put the tx (degrees) the camera reads when the shot is lined up. */
    public static double AIM_TX_OFFSET_DEG = 0.0;

    // =====================================================================
    // Autonomous path following
    // =====================================================================
    public static double MOVE_KP = 0.055;          // power per inch of position error
    public static double TURN_KP = 1.4;            // power per radian of heading error
    public static double MOVE_MAX_POWER = 0.75;
    public static double TURN_MAX_POWER = 0.6;
    public static double MOVE_MIN_POWER = 0.09;    // enough to overcome friction
    public static double POSITION_TOLERANCE_IN = 1.0;
    public static double HEADING_TOLERANCE_DEG = 2.0;

    // =====================================================================
    // Match rules (BIOBUZZ 2026-27)
    // =====================================================================
    public static double AUTO_SECONDS = 30.0;
    /** Auto drops whatever it is doing at this time and drives to PARK (5 pts + SWARM RP). TUNE */
    public static double AUTO_PARK_DEADLINE_S = 25.0;
    /** G407: never CONTROL more than 4 scoring elements. */
    public static int MAX_CONTROLLED = 4;
    /** G402: in AUTO, keep the robot center at least this far from the center line on our side. */
    public static double AUTO_SIDE_MARGIN_IN = 10.0;
}
