package org.firstinspires.ftc.teamcode.control;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.vision.PollenTracker;
import org.firstinspires.ftc.teamcode.vision.Vision;

/** Camera-driven helpers shared by AUTO and TELEOP. */
public final class Assist {
    private Assist() {}

    /** Robot-centric command: forward power and counter-clockwise turn power. */
    public static class Command {
        public final double forward, turn;
        public final boolean arrived;
        Command(double forward, double turn, boolean arrived) {
            this.forward = forward; this.turn = turn; this.arrived = arrived;
        }
    }

    /**
     * Drive toward a POLLEN group: turn to center it, drive forward, slow down as it gets close,
     * and report `arrived` when the nearest ball is at the intake. Returns null with no target.
     */
    public static Command chasePollen(PollenTracker.Target t) {
        if (t == null) return null;
        if (t.area >= RobotConfig.CHASE_STOP_AREA) return new Command(0, 0, true);

        // Limelight tx > 0 means the target is to the RIGHT, which needs a clockwise (negative) turn.
        double turn = Math.abs(t.tx) < RobotConfig.CHASE_TX_DEADBAND_DEG ? 0 : -RobotConfig.CHASE_TURN_KP * t.tx;
        turn = PoseController.clamp(turn, RobotConfig.CHASE_MAX_TURN);

        double k = (t.area - RobotConfig.CHASE_FAR_AREA) / (RobotConfig.CHASE_STOP_AREA - RobotConfig.CHASE_FAR_AREA);
        k = Math.max(0, Math.min(1, k));
        double forward = RobotConfig.CHASE_MAX_DRIVE * (1.0 - k);
        forward = Math.max(forward, 0.12);           // keep creeping in at the end
        if (Math.abs(t.tx) > 15) forward *= 0.3;     // don't charge ahead while badly misaligned
        return new Command(forward, turn, false);
    }

    /** Turn power to point the launcher at the upward CELL. `arrived` = lined up. Null with no tags. */
    public static Command aimAtHive(Vision.HiveTarget h) {
        if (h == null) return null;
        double err = h.tx - RobotConfig.AIM_TX_OFFSET_DEG;
        boolean ok = Math.abs(err) < RobotConfig.AIM_TOLERANCE_DEG;
        double turn = ok ? 0 : PoseController.clamp(-RobotConfig.AIM_TURN_KP * err, RobotConfig.AIM_MAX_TURN);
        if (!ok && Math.abs(turn) < 0.07) turn = Math.copySign(0.07, turn);
        return new Command(0, turn, ok);
    }
}
