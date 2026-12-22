package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.util.Hw;

/**
 * Mecanum drivetrain. Everything uses the same sign convention:
 *   forward > 0 drives forward, left > 0 strafes left, turn > 0 turns counter-clockwise.
 */
public class MecanumDrive {
    public final DcMotorEx frontLeft, frontRight, backLeft, backRight;
    private final DcMotorEx[] all;
    /** The last powers sent: front left, front right, back left, back right. */
    public final double[] powers = new double[4];

    public MecanumDrive(HardwareMap map) {
        frontLeft = Hw.driveMotor(map, RobotConfig.FRONT_LEFT, true, true);
        frontRight = Hw.driveMotor(map, RobotConfig.FRONT_RIGHT, true, false);
        backLeft = Hw.driveMotor(map, RobotConfig.BACK_LEFT, false, true);
        backRight = Hw.driveMotor(map, RobotConfig.BACK_RIGHT, false, false);
        all = new DcMotorEx[] {frontLeft, frontRight, backLeft, backRight};

        frontLeft.setDirection(dir(RobotConfig.REVERSE_FRONT_LEFT));
        backLeft.setDirection(dir(RobotConfig.REVERSE_BACK_LEFT));
        frontRight.setDirection(dir(RobotConfig.REVERSE_FRONT_RIGHT));
        backRight.setDirection(dir(RobotConfig.REVERSE_BACK_RIGHT));

        for (DcMotorEx m : all) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            // Reset once so encoder odometry starts from 0, then run open-loop for fast response.
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }

    private static DcMotorSimple.Direction dir(boolean reverse) {
        return reverse ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD;
    }

    /** Robot-centric drive. All inputs roughly -1..1. */
    public void drive(double forward, double left, double turn) {
        double fl = forward - left - turn;
        double fr = forward + left + turn;
        double bl = forward + left - turn;
        double br = forward - left + turn;
        double max = Math.max(1.0, Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
                Math.max(Math.abs(bl), Math.abs(br))));
        powers[0] = fl / max;
        powers[1] = fr / max;
        powers[2] = bl / max;
        powers[3] = br / max;
        for (int i = 0; i < all.length; i++) all[i].setPower(powers[i]);
    }

    /**
     * Field-centric drive: (vx, vy) is the desired direction in FIELD coordinates,
     * robotHeading is the robot's field heading in radians.
     */
    public void driveField(double vx, double vy, double turn, double robotHeading) {
        double cos = Math.cos(robotHeading), sin = Math.sin(robotHeading);
        double forward = vx * cos + vy * sin;
        double left = -vx * sin + vy * cos;
        drive(forward, left, turn);
    }

    public void stop() {
        drive(0, 0, 0);
    }
}
