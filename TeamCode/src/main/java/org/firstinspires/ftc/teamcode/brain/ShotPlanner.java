package org.firstinspires.ftc.teamcode.brain;

import org.firstinspires.ftc.teamcode.config.Field;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Pose2d;

/**
 * Answers one question: "from here, moving like this, how do I hit the raised CELL?"
 * The answer is a heading, a launcher speed and the chance that the ball goes in.
 *
 * How it works: it flies a pretend ball (gravity + air drag) for every distance once, when the
 * program starts, and keeps the results in a table. After that an answer takes microseconds.
 *
 * The launcher's angle is fixed, so distance decides the speed. The only number that must be tuned on
 * the real robot is RobotConfig.LAUNCH_SPEED_SHARE (Test 12 does it).
 */
public final class ShotPlanner {
    public static final class Shot {
        /** Point the robot's FRONT this way (radians). The launcher may be on the back. */
        public final double heading;
        public final double rpm;
        /** Ball exit to the CELL opening, in inches. */
        public final double range;
        /** 0..1: how often a shot from here should go in, with normal small errors. */
        public final double chance;
        /** How far off the heading may be and still launch (radians). */
        public final double tolerance;
        /** What the driver should do when the chance is bad. "" when it is fine. */
        public final String advice;

        Shot(double heading, double rpm, double range, double chance, double tolerance, String advice) {
            this.heading = heading; this.rpm = rpm; this.range = range;
            this.chance = chance; this.tolerance = tolerance; this.advice = advice;
        }
    }

    private static final double IN = 0.0254, GRAVITY = 9.81;
    /** Air drag for a POLLEN (24.9 g, 2.8 in, full of holes): slows it by DRAG x speed squared. */
    private static final double DRAG = 0.048;
    private static final double BALL_RADIUS = Field.POLLEN_SIZE / 2;
    private static final double STEP_S = 0.01;

    private static final int NEAREST = 14, FARTHEST = 90, RANGE_STEP = 2, ANGLE_STEP = 10, WIDEST = 80;
    private static final int RANGES = (FARTHEST - NEAREST) / RANGE_STEP + 1, ANGLES = WIDEST / ANGLE_STEP + 1;

    // Normal small errors (1 sigma) used for the chance.
    private static final double SPEED_ERROR = 0.025, ANGLE_ERROR = Math.toRadians(1.5), PLACE_ERROR = 1.5;
    /** We don't know exactly how steep our launcher throws. Close to the HIVE that matters most. */
    private static final double STEEPNESS_ERROR_DEG = 1.0;
    /** A bell curve in 7 steps: how many sigmas off, and how likely. */
    private static final double[] SIGMAS = {-2.4, -1.6, -0.8, 0, 0.8, 1.6, 2.4};
    private static final double[] LIKELY = {0.019, 0.089, 0.232, 0.320, 0.232, 0.089, 0.019};

    private final Alliance alliance;
    private final double[] speeds = new double[RANGES];   // m/s the ball needs, NaN = cannot
    private final double[] times = new double[RANGES];    // s in the air
    private final double[][] chances = new double[RANGES][ANGLES];

    public ShotPlanner(Alliance alliance) {
        this.alliance = alliance;
        for (int i = 0; i < RANGES; i++) build(i);
    }

    // ------------------------------------------------------------------ asking
    /**
     * @param vx,vy how fast the robot is moving on the field, in/s. The ball keeps that speed, so we
     *              aim to the side to make up for it.
     */
    public Shot solve(Pose2d robot, double vx, double vy, Field.Side up) {
        double aimX = Field.hiveX(alliance), aimY = up.sign * Field.AIM_OUT;
        double x = aimX, y = aimY, range = 0;
        for (int i = 0; i < 4; i++) { // the lead depends on the time in the air, which depends on the lead
            range = Math.hypot(x - robot.x, y - robot.y) - RobotConfig.LAUNCH_EXIT_FROM_CENTER_IN;
            double t = lookUp(times, range);
            if (Double.isNaN(t)) break;
            x = aimX - vx * t;
            y = aimY - vy * t;
        }
        double direction = Math.atan2(y - robot.y, x - robot.x);
        double heading = RobotConfig.LAUNCHES_BACKWARD ? Pose2d.wrap(direction + Math.PI) : direction;
        double speed = lookUp(speeds, range);

        // 0 = straight in front of the opening, 90 = beside it, more = behind it
        double out = (robot.y - aimY) * up.sign, side = Math.abs(robot.x - aimX);
        double offAxis = Math.toDegrees(Math.atan2(side, out));
        double chance = Double.isNaN(speed) || rpmFor(speed) > RobotConfig.LAUNCH_MAX_RPM ? 0 : chance(range, offAxis);
        double tolerance = Math.atan(4 * Math.cos(Math.toRadians(Math.min(offAxis, 80))) / Math.max(range, 1));
        tolerance = Math.max(Math.toRadians(1.2), Math.min(Math.toRadians(4), tolerance));

        String advice = "";
        if (chance < RobotConfig.LAUNCH_MIN_CHANCE) { // the best range is about 50 in
            if (offAxis > 62) advice = "go to the " + (up == Field.Side.AUDIENCE ? "AUDIENCE" : "FAR") + " side of the HIVE";
            else advice = range < 50 ? "back away from the HIVE" : "get closer to the HIVE";
        }
        return new Shot(heading, Double.isNaN(speed) ? RobotConfig.LAUNCH_RPM : rpmFor(speed), range, chance, tolerance, advice);
    }

    private double chance(double range, double offAxis) {
        double r = (range - NEAREST) / RANGE_STEP, a = offAxis / ANGLE_STEP;
        if (r < 0 || r >= RANGES - 1 || a >= ANGLES - 1) return 0;
        int i = (int) r, j = (int) a;
        double fr = r - i, fa = a - j;
        return (1 - fr) * ((1 - fa) * chances[i][j] + fa * chances[i][j + 1])
                + fr * ((1 - fa) * chances[i + 1][j] + fa * chances[i + 1][j + 1]);
    }

    private static double lookUp(double[] table, double range) {
        double r = (Math.max(range, NEAREST) - NEAREST) / RANGE_STEP;
        if (r >= RANGES - 1) return Double.NaN;
        int i = (int) r;
        return table[i] + (r - i) * (table[i + 1] - table[i]);
    }

    /** Launcher speed that throws a ball at this many m/s. */
    public static double rpmFor(double metersPerSecond) {
        double aroundWheel = Math.PI * RobotConfig.FLYWHEEL_DIAMETER_IN * IN;
        return metersPerSecond / RobotConfig.LAUNCH_SPEED_SHARE / aroundWheel * 60;
    }

    // ------------------------------------------------------------------ building the table
    private void build(int i) {
        double range = NEAREST + i * RANGE_STEP;
        double angle0 = RobotConfig.LAUNCH_ANGLE_DEG, high = speedFor(range, angle0);
        if (Double.isNaN(high)) {
            speeds[i] = times[i] = Double.NaN;
            return;
        }
        speeds[i] = high;
        times[i] = timeTo(high, range);
        // All the things that make a shot long or short, as if they were all speed errors.
        double fromPlace = (speedFor(range + 0.1, angle0) - high) / 0.1 * PLACE_ERROR / high;
        double fromSteepness = (speedFor(range, angle0 + 0.5) - high) / 0.5 * STEEPNESS_ERROR_DEG / high;
        double speedError = Math.sqrt(SPEED_ERROR * SPEED_ERROR + fromPlace * fromPlace + fromSteepness * fromSteepness);
        double sideways = Math.hypot(range * Math.tan(ANGLE_ERROR), PLACE_ERROR);
        for (int s = 0; s < SIGMAS.length; s++) {
            double[] path = fly(high * (1 + SIGMAS[s] * speedError), range + 25, angle0);
            for (int j = 0; j < ANGLES; j++) {
                double angle = Math.toRadians(j * ANGLE_STEP);
                for (int w = 0; w < SIGMAS.length; w++) {
                    if (goesIn(path, range, angle, SIGMAS[w] * sideways)) chances[i][j] += LIKELY[s] * LIKELY[w];
                }
            }
        }
    }

    /** Speed (m/s) that passes through the aim point at this range, or NaN when no speed does. */
    private static double speedFor(double range, double angleDeg) {
        double low = 2, high = 20; // more speed always arrives higher, so narrow it down
        for (int k = 0; k < 24; k++) {
            double mid = (low + high) / 2;
            if (heightAt(mid, range, angleDeg) < Field.AIM_HEIGHT) low = mid; else high = mid;
        }
        return high > 19.9 ? Double.NaN : high;
    }

    /** The ball's height above every inch of floor (0, 1, 2... in from the exit), until it is back down. */
    private static double[] fly(double speed, double maxInches, double angleDeg) {
        double[] heights = new double[(int) maxInches + 2];
        java.util.Arrays.fill(heights, -1);
        double angle = Math.toRadians(angleDeg);
        double vx = speed * Math.cos(angle), vz = speed * Math.sin(angle);
        double x = 0, z = RobotConfig.LAUNCH_HEIGHT_IN * IN;
        int next = 0;
        while (z > 0 && next < heights.length) {
            double v = Math.hypot(vx, vz);
            double nx = x + vx * STEP_S, nz = z + vz * STEP_S;
            while (next < heights.length && next * IN <= nx) {
                heights[next] = (z + (nz - z) * (next * IN - x) / (nx - x)) / IN;
                next++;
            }
            vx -= DRAG * v * vx * STEP_S;
            vz -= (GRAVITY + DRAG * v * vz) * STEP_S;
            x = nx;
            z = nz;
        }
        return heights;
    }

    private static double heightAt(double speed, double range, double angleDeg) {
        double[] path = fly(speed, range + 2, angleDeg);
        int i = (int) range;
        return path[i] < 0 || path[i + 1] < 0 ? -1 : path[i] + (range - i) * (path[i + 1] - path[i]);
    }

    private static double timeTo(double speed, double range) {
        double angle = Math.toRadians(RobotConfig.LAUNCH_ANGLE_DEG);
        double vx = speed * Math.cos(angle), vz = speed * Math.sin(angle), x = 0, t = 0;
        while (x < range * IN && t < 5) {
            double v = Math.hypot(vx, vz);
            x += vx * STEP_S;
            vx -= DRAG * v * vx * STEP_S;
            vz -= (GRAVITY + DRAG * v * vz) * STEP_S;
            t += STEP_S;
        }
        return t;
    }

    /**
     * Follow the path until it crosses the opening, and check that it is inside it.
     * @param angle    how far to the side of the opening the robot stands
     * @param sideways how far beside the aim point the ball would pass
     */
    private static boolean goesIn(double[] path, double range, double angle, double sideways) {
        double cos = Math.cos(angle), sin = Math.sin(angle);
        for (int s = 1; s < path.length; s++) {
            if (path[s] < 0) return false;
            double out = Field.AIM_OUT + (range - s) * cos - sideways * sin;
            double front = (out - Field.LIP_OUT) * Math.cos(Field.OPENING_TILT)
                    + (path[s] - Field.LIP_HEIGHT) * Math.sin(Field.OPENING_TILT);
            if (front > 0) continue; // not there yet
            double up = (path[s] - Field.LIP_HEIGHT) * Math.cos(Field.OPENING_TILT)
                    - (out - Field.LIP_OUT) * Math.sin(Field.OPENING_TILT);
            double across = (range - s) * sin + sideways * cos;
            return insideOpening(across, up);
        }
        return false;
    }

    /** Does a ball fit through here? `up` is measured along the opening from its lower edge. */
    public static boolean insideOpening(double across, double up) {
        if (up < BALL_RADIUS || up > Field.OPENING_TALL - BALL_RADIUS) return false;
        double half = Field.OPENING_WIDTH / 2;
        if (up > Field.OPENING_SHOULDER) half *= (Field.OPENING_TALL - up) / (Field.OPENING_TALL - Field.OPENING_SHOULDER);
        return Math.abs(across) < half - BALL_RADIUS;
    }
}
