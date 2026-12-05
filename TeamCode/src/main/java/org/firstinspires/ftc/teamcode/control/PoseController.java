package org.firstinspires.ftc.teamcode.control;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;
import org.firstinspires.ftc.teamcode.util.Pose2d;

/**
 * Drives a mecanum robot straight to a field pose (x, y, heading) at the same time,
 * using odometry feedback. Simple, fast, no external libraries.
 */
public final class PoseController {
    private PoseController() {}

    /** Drive one step toward target. Returns true once within tolerance (the robot is then stopped). */
    public static boolean driveTo(MecanumDrive drive, Pose2d current, Pose2d target, double maxPower) {
        double ex = target.x - current.x;
        double ey = target.y - current.y;
        double dist = Math.hypot(ex, ey);
        double eh = Pose2d.wrap(target.heading - current.heading);

        boolean posOk = dist < RobotConfig.POSITION_TOLERANCE_IN;
        boolean headOk = Math.abs(eh) < Math.toRadians(RobotConfig.HEADING_TOLERANCE_DEG);
        if (posOk && headOk) {
            drive.stop();
            return true;
        }

        // Translation: proportional, capped, with a minimum so it never stalls just short.
        double speed = 0;
        if (!posOk) {
            speed = Math.min(maxPower, RobotConfig.MOVE_KP * dist);
            speed = Math.max(speed, RobotConfig.MOVE_MIN_POWER);
        }
        double vx = dist > 1e-6 ? ex / dist * speed : 0;
        double vy = dist > 1e-6 ? ey / dist * speed : 0;

        double turn = 0;
        if (!headOk) {
            turn = clamp(RobotConfig.TURN_KP * eh, RobotConfig.TURN_MAX_POWER);
            if (Math.abs(turn) < RobotConfig.MOVE_MIN_POWER) turn = Math.copySign(RobotConfig.MOVE_MIN_POWER, turn);
        }

        drive.driveField(vx, vy, turn, current.heading);
        return false;
    }

    public static double clamp(double v, double max) {
        return Math.max(-max, Math.min(max, v));
    }
}
