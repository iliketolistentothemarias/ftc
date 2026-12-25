package org.firstinspires.ftc.teamcode.brain;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.config.Field;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.util.Pose2d;

import java.util.ArrayList;
import java.util.List;

/**
 * Drives to a spot as fast as the wheels allow, around the HIVE frame, without stopping at the corners.
 * Full speed until the braking point, then brakes evenly. Turns on the way.
 */
public class Navigator {
    /** Stay this far from the HIVE frame (robot center). Half the robot's diagonal is 12.7. */
    private static final double FRAME_ROOM = 15.5;
    private static final double LOOK_AHEAD_IN = 7;
    private static final double CORNER_SPEED = 42;      // in/s
    private static final double LAST_INCHES_KP = 4.5;   // in/s per inch
    private static final double VELOCITY_KP = 0.5;
    private static final double STRAFE_BOOST = 1.15;

    private final Robot robot;
    /** +1 or -1: only use corners on this side of the center line (AUTO, G402). 0 = both. */
    private int onlySide = 0;

    public Navigator(Robot robot) { this.robot = robot; }

    public void stayOnSide(int signOfX) { onlySide = signOfX; }

    /** One step. Returns true when it is there (within `inches`) and nearly still. */
    public boolean driveTo(Pose2d target, double inches) { return driveTo(target, inches, false); }

    /** @param rush true = don't slow down for the target, just pass through it */
    public boolean driveTo(Pose2d target, double inches, boolean rush) {
        Pose2d p = robot.pose();
        List<double[]> path = route(p.x, p.y, target.x, target.y, onlySide);
        double left = length(path);
        double turn = Pose2d.wrap(target.heading - p.heading);
        double speedNow = Math.hypot(robot.vx(), robot.vy());
        boolean turned = Math.abs(turn) < Math.toRadians(rush ? 10 : 3);
        if (left <= inches && turned && (rush || speedNow < 8)) {
            if (!rush) robot.drive.stop();
            return true;
        }

        double wanted = Math.min(RobotConfig.TOP_SPEED, Math.sqrt(2 * RobotConfig.SLOW_DOWN * left));
        if (!rush) wanted = Math.min(wanted, LAST_INCHES_KP * left + 3);
        else wanted = Math.max(wanted, 25);
        if (path.size() > 2) { // slow down a little for the next corner
            double toCorner = Math.hypot(path.get(1)[0] - p.x, path.get(1)[1] - p.y);
            wanted = Math.min(wanted, Math.sqrt(CORNER_SPEED * CORNER_SPEED + 2 * RobotConfig.SLOW_DOWN * toCorner));
        }
        if (left < inches * 0.5 && !rush) wanted = 0;

        double[] aim = pointAlong(path, Math.min(LOOK_AHEAD_IN, left));
        double dx = aim[0] - p.x, dy = aim[1] - p.y, d = Math.max(1e-6, Math.hypot(dx, dy));
        push(dx / d * wanted, dy / d * wanted, turnPower(turn, robot.turnRate()));
        return false;
    }

    /** Drive at this speed (field directions, in/s). */
    public void push(double wantX, double wantY, double turnPower) {
        double px = (wantX + VELOCITY_KP * (wantX - robot.vx())) / RobotConfig.TOP_SPEED;
        double py = (wantY + VELOCITY_KP * (wantY - robot.vy())) / RobotConfig.TOP_SPEED;
        double h = robot.pose().heading, cos = Math.cos(h), sin = Math.sin(h);
        double forward = px * cos + py * sin, left = (-px * sin + py * cos) * STRAFE_BOOST;
        // Turning comes first: at full speed the wheels have no power left for both.
        double room = Math.max(0.25, 1 - Math.abs(turnPower)), size = Math.abs(forward) + Math.abs(left);
        if (size > room) {
            forward *= room / size;
            left *= room / size;
        }
        robot.drive.drive(forward, left, turnPower);
    }

    public static double turnPower(double error, double turnRate) {
        double power = RobotConfig.FAST_TURN_KP * error - RobotConfig.FAST_TURN_KD * turnRate;
        if (Math.abs(error) > Math.toRadians(1)) power += Math.copySign(0.04, error); // friction
        return Math.max(-RobotConfig.FAST_TURN_MAX, Math.min(RobotConfig.FAST_TURN_MAX, power));
    }

    // ------------------------------------------------------------------ how long would it take?
    /** Seconds to drive there, including turning. Used to plan ahead and to know when to PARK. */
    public static double seconds(Pose2d from, Pose2d to, int onlySide) {
        List<double[]> path = route(from.x, from.y, to.x, to.y, onlySide);
        double d = length(path), v = RobotConfig.TOP_SPEED * 0.9;
        double rampUp = v / RobotConfig.SPEED_UP, rampDown = v / RobotConfig.SLOW_DOWN;
        double ramps = v * (rampUp + rampDown) / 2;
        double drive = d > ramps ? (d - ramps) / v + rampUp + rampDown
                : (rampUp + rampDown) * Math.sqrt(d / ramps);
        double turn = Math.abs(Pose2d.wrap(to.heading - from.heading));
        return Math.max(drive + (path.size() - 2) * 0.15 + 0.25 * Math.min(1, turn), turn / 3.5) + 0.25;
    }

    // ------------------------------------------------------------------ the way around the HIVE
    /** Points from start to end that keep clear of the HIVE frame. The first one is the start. */
    static List<double[]> route(double x0, double y0, double x1, double y1, int onlySide) {
        double bx = Field.FRAME_X + FRAME_ROOM, by = Field.FRAME_Y + FRAME_ROOM;
        List<double[]> best = new ArrayList<>();
        best.add(new double[] {x0, y0});
        if (clear(x0, y0, x1, y1, bx, by)) {
            best.add(new double[] {x1, y1});
            return best;
        }
        double out = 1.0, shortest = Double.POSITIVE_INFINITY;
        double[][] around = null;
        for (int side = -1; side <= 1; side += 2) {
            if (onlySide != 0 && side != onlySide) continue;
            for (int first = -1; first <= 1; first += 2) {
                double[] a = {side * (bx + out), first * (by + out)}, b = {a[0], -a[1]};
                double one = Math.hypot(a[0] - x0, a[1] - y0) + Math.hypot(x1 - a[0], y1 - a[1]);
                if (clear(x0, y0, a[0], a[1], bx, by) && clear(a[0], a[1], x1, y1, bx, by) && one < shortest) {
                    shortest = one;
                    around = new double[][] {a};
                }
                double two = Math.hypot(a[0] - x0, a[1] - y0) + 2 * (by + out) + Math.hypot(x1 - b[0], y1 - b[1]);
                if (two < shortest) {
                    shortest = two;
                    around = new double[][] {a, b};
                }
            }
        }
        for (double[] corner : around) best.add(corner);
        best.add(new double[] {x1, y1});
        return best;
    }

    /** Does the straight line miss the box? A start or end inside the box counts from where it leaves it. */
    private static boolean clear(double x0, double y0, double x1, double y1, double bx, double by) {
        double enter = 0, leave = 1, dx = x1 - x0, dy = y1 - y0;
        double[][] sides = {{-dx, x0 + bx}, {dx, bx - x0}, {-dy, y0 + by}, {dy, by - y0}};
        for (double[] s : sides) {
            if (Math.abs(s[0]) < 1e-9) {
                if (s[1] <= 0) return true;
            } else if (s[0] < 0) {
                enter = Math.max(enter, s[1] / s[0]);
            } else {
                leave = Math.min(leave, s[1] / s[0]);
            }
        }
        // Cutting less than 2 inches off a corner is fine: there is that much room.
        return (leave - enter) * Math.hypot(dx, dy) < 2;
    }

    private static double length(List<double[]> path) {
        double sum = 0;
        for (int i = 1; i < path.size(); i++) sum += Math.hypot(path.get(i)[0] - path.get(i - 1)[0], path.get(i)[1] - path.get(i - 1)[1]);
        return sum;
    }

    private static double[] pointAlong(List<double[]> path, double distance) {
        for (int i = 1; i < path.size(); i++) {
            double[] a = path.get(i - 1), b = path.get(i);
            double d = Math.hypot(b[0] - a[0], b[1] - a[1]);
            if (distance <= d && d > 1e-9) {
                double k = distance / d;
                return new double[] {a[0] + k * (b[0] - a[0]), a[1] + k * (b[1] - a[1])};
            }
            distance -= d;
        }
        return path.get(path.size() - 1);
    }
}
