package org.firstinspires.ftc.teamcode.odometry;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;
import org.firstinspires.ftc.teamcode.util.Pose2d;

/**
 * Tick odometry from the 4 drive motor encoders, with the heading from the Control Hub's gyro.
 * Needs no extra parts, but it is less accurate than the pods because mecanum wheels slip.
 *
 * Every loop: read how many ticks each wheel moved -> turn ticks into inches -> work out how far
 * the robot went forward and sideways -> rotate that into field directions -> add it up.
 */
public class WheelOdometry implements PoseSource {
    private static final double INCHES_PER_TICK =
            Math.PI * RobotConfig.DRIVE_WHEEL_DIAMETER_IN / RobotConfig.DRIVE_TICKS_PER_REV;

    private final MecanumDrive drive;
    private final IMU imu;

    private int lastFL, lastFR, lastBL, lastBR;
    private double lastYaw;
    /** field heading = gyro angle + yawOffset */
    private double yawOffset;
    private double x, y, heading;

    public WheelOdometry(HardwareMap map, MecanumDrive drive) {
        this.drive = drive;
        imu = map.get(IMU.class, RobotConfig.IMU_NAME);
        imu.initialize(new IMU.Parameters(
                new RevHubOrientationOnRobot(RobotConfig.HUB_LOGO, RobotConfig.HUB_USB)));
        imu.resetYaw();
        setPose(new Pose2d(0, 0, 0));
    }

    private double yaw() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
    }

    @Override
    public void update() {
        // 1. Inches each wheel rolled since the last loop.
        int fl = drive.frontLeft.getCurrentPosition(), fr = drive.frontRight.getCurrentPosition();
        int bl = drive.backLeft.getCurrentPosition(), br = drive.backRight.getCurrentPosition();
        double flIn = (fl - lastFL) * INCHES_PER_TICK, frIn = (fr - lastFR) * INCHES_PER_TICK;
        double blIn = (bl - lastBL) * INCHES_PER_TICK, brIn = (br - lastBR) * INCHES_PER_TICK;
        lastFL = fl; lastFR = fr; lastBL = bl; lastBR = br;

        // 2. How far the robot itself moved. Strafing LEFT turns fr and bl forward, fl and br backward.
        double forward = (flIn + frIn + blIn + brIn) / 4.0;
        double left = (-flIn + frIn + blIn - brIn) / 4.0 * RobotConfig.STRAFE_MULTIPLIER;

        // 3. How much it turned.
        double yaw = yaw();
        double turned = Pose2d.wrap(yaw - lastYaw);
        lastYaw = yaw;

        // 4. Rotate into field directions, using the heading halfway through the move.
        double middle = heading + turned / 2.0;
        x += forward * Math.cos(middle) - left * Math.sin(middle);
        y += forward * Math.sin(middle) + left * Math.cos(middle);
        heading = Pose2d.wrap(yaw + yawOffset);
    }

    @Override
    public Pose2d getPose() { return Pose2d.ofRadians(x, y, heading); }

    @Override
    public void setPose(Pose2d pose) {
        x = pose.x;
        y = pose.y;
        heading = pose.heading;
        lastFL = drive.frontLeft.getCurrentPosition();
        lastFR = drive.frontRight.getCurrentPosition();
        lastBL = drive.backLeft.getCurrentPosition();
        lastBR = drive.backRight.getCurrentPosition();
        lastYaw = yaw();
        yawOffset = heading - lastYaw;
    }

    @Override
    public String status() { return "wheel encoders + hub gyro"; }
}
