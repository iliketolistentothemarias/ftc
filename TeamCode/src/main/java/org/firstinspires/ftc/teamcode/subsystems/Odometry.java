package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.config.RobotConfig.OdometryMode;
import org.firstinspires.ftc.teamcode.util.Pose2d;

/**
 * Tick-based odometry: turns encoder ticks into the robot's field position (x, y, heading).
 *
 * Each loop it reads how many ticks every wheel moved since last loop, converts ticks to
 * inches, works out how far the robot moved forward, sideways and how much it turned
 * (in the robot's own frame), then rotates that into field coordinates and adds it up.
 *
 * Supports three setups (see RobotConfig.ODOMETRY_MODE):
 *   THREE_DEAD_WHEELS     left + right parallel pods and a perpendicular pod
 *   TWO_DEAD_WHEELS_IMU   one parallel pod + a perpendicular pod, heading from the IMU
 *   DRIVE_ENCODERS_IMU    the four drive motor encoders, heading from the IMU
 */
public class Odometry {
    public final OdometryMode mode;

    private DcMotorEx odoLeft, odoRight, odoPerp;
    private final MecanumDrive drive;
    private IMU imu;

    private final double deadWheelInPerTick;
    private final double driveInPerTick;

    // Last tick readings
    private int lastLeft, lastRight, lastPerp;
    private int lastFL, lastFR, lastBL, lastBR;
    private double lastImuYaw;
    /** field heading = imu yaw + imuOffset */
    private double imuOffset;

    private double x, y, heading;

    public Odometry(HardwareMap map, MecanumDrive drive) {
        this.mode = RobotConfig.ODOMETRY_MODE;
        this.drive = drive;
        deadWheelInPerTick = Math.PI * RobotConfig.DEAD_WHEEL_DIAMETER_IN / RobotConfig.DEAD_WHEEL_TICKS_PER_REV;
        driveInPerTick = Math.PI * RobotConfig.DRIVE_WHEEL_DIAMETER_IN * RobotConfig.DRIVE_GEAR_RATIO
                / RobotConfig.DRIVE_TICKS_PER_REV;

        if (mode == OdometryMode.THREE_DEAD_WHEELS) {
            odoLeft = map.get(DcMotorEx.class, RobotConfig.ODO_LEFT);
        }
        if (mode != OdometryMode.DRIVE_ENCODERS_IMU) {
            odoRight = map.get(DcMotorEx.class, RobotConfig.ODO_RIGHT);
            odoPerp = map.get(DcMotorEx.class, RobotConfig.ODO_PERP);
        }
        if (mode != OdometryMode.THREE_DEAD_WHEELS) {
            imu = map.get(IMU.class, RobotConfig.IMU_NAME);
            imu.initialize(new IMU.Parameters(
                    new RevHubOrientationOnRobot(RobotConfig.HUB_LOGO, RobotConfig.HUB_USB)));
            imu.resetYaw();
        }
        readAll();
        setPose(new Pose2d(0, 0, 0));
    }

    // ---------------------------------------------------------------- raw ticks
    public int leftTicks() { return odoLeft == null ? 0 : sign(RobotConfig.REVERSE_ODO_LEFT) * odoLeft.getCurrentPosition(); }
    public int rightTicks() { return odoRight == null ? 0 : sign(RobotConfig.REVERSE_ODO_RIGHT) * odoRight.getCurrentPosition(); }
    public int perpTicks() { return odoPerp == null ? 0 : sign(RobotConfig.REVERSE_ODO_PERP) * odoPerp.getCurrentPosition(); }

    private static int sign(boolean reverse) { return reverse ? -1 : 1; }

    private double imuYaw() {
        return imu == null ? 0 : imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
    }

    private void readAll() {
        lastLeft = leftTicks();
        lastRight = rightTicks();
        lastPerp = perpTicks();
        lastFL = drive.frontLeft.getCurrentPosition();
        lastFR = drive.frontRight.getCurrentPosition();
        lastBL = drive.backLeft.getCurrentPosition();
        lastBR = drive.backRight.getCurrentPosition();
        lastImuYaw = imuYaw();
    }

    // ---------------------------------------------------------------- pose
    public void setPose(Pose2d p) {
        x = p.x;
        y = p.y;
        heading = p.heading;
        lastImuYaw = imuYaw();
        imuOffset = heading - lastImuYaw;
    }

    public Pose2d getPose() {
        return Pose2d.ofRadians(x, y, heading);
    }

    /** Call once per loop, after the bulk cache was cleared. */
    public void update() {
        double dForward, dLeft, dTheta;

        switch (mode) {
            case THREE_DEAD_WHEELS: {
                int l = leftTicks(), r = rightTicks(), p = perpTicks();
                double dl = (l - lastLeft) * deadWheelInPerTick;
                double dr = (r - lastRight) * deadWheelInPerTick;
                double dp = (p - lastPerp) * deadWheelInPerTick;
                lastLeft = l; lastRight = r; lastPerp = p;
                dTheta = (dr - dl) / RobotConfig.TRACK_WIDTH_IN;
                dForward = (dl + dr) / 2.0;
                dLeft = dp - RobotConfig.PERP_FORWARD_OFFSET_IN * dTheta;
                break;
            }
            case TWO_DEAD_WHEELS_IMU: {
                int r = rightTicks(), p = perpTicks();
                double dPar = (r - lastRight) * deadWheelInPerTick;
                double dp = (p - lastPerp) * deadWheelInPerTick;
                lastRight = r; lastPerp = p;
                double yaw = imuYaw();
                dTheta = Pose2d.wrap(yaw - lastImuYaw);
                lastImuYaw = yaw;
                dForward = dPar + RobotConfig.PARALLEL_LEFT_OFFSET_IN * dTheta;
                dLeft = dp - RobotConfig.PERP_FORWARD_OFFSET_IN * dTheta;
                break;
            }
            case DRIVE_ENCODERS_IMU:
            default: {
                int fl = drive.frontLeft.getCurrentPosition(), fr = drive.frontRight.getCurrentPosition();
                int bl = drive.backLeft.getCurrentPosition(), br = drive.backRight.getCurrentPosition();
                double dfl = (fl - lastFL) * driveInPerTick, dfr = (fr - lastFR) * driveInPerTick;
                double dbl = (bl - lastBL) * driveInPerTick, dbr = (br - lastBR) * driveInPerTick;
                lastFL = fl; lastFR = fr; lastBL = bl; lastBR = br;
                double yaw = imuYaw();
                dTheta = Pose2d.wrap(yaw - lastImuYaw);
                lastImuYaw = yaw;
                dForward = (dfl + dfr + dbl + dbr) / 4.0;
                // strafe RIGHT moves fl and br forward, fr and bl backward
                dLeft = -(dfl - dfr - dbl + dbr) / 4.0 * RobotConfig.STRAFE_MULTIPLIER;
                break;
            }
        }

        // Pose exponential: exact for constant-curvature motion over one loop
        double s, c;
        if (Math.abs(dTheta) < 1e-6) {
            s = 1.0 - dTheta * dTheta / 6.0;
            c = dTheta / 2.0;
        } else {
            s = Math.sin(dTheta) / dTheta;
            c = (1.0 - Math.cos(dTheta)) / dTheta;
        }
        double moveF = dForward * s - dLeft * c;
        double moveL = dForward * c + dLeft * s;

        double cos = Math.cos(heading), sin = Math.sin(heading);
        x += moveF * cos - moveL * sin;
        y += moveF * sin + moveL * cos;

        if (imu != null) {
            heading = Pose2d.wrap(lastImuYaw + imuOffset); // IMU heading does not drift with slip
        } else {
            heading = Pose2d.wrap(heading + dTheta);
        }
    }
}
