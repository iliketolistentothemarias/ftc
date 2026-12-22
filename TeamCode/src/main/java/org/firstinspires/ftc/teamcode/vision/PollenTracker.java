package org.firstinspires.ftc.teamcode.vision;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.RobotConfig;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * Picks which pile of POLLEN to drive to.
 *
 * Adapted from PollenChase.java in github.com/SASApantheon5193/biobuzz-pollen-vision
 * (Copyright FTC Teams 5193 and 10653, MIT License - see LICENSE-pollen-vision).
 *
 * Balls whose centers are within ~3 ball-widths are one group. A group scores 1 point per
 * ball + 8 x the image area of its nearest ball, so bigger and closer piles win. Once we are
 * heading for a group, another one must score 25% more to steal our attention.
 *
 * Inside the chosen group we steer at one real ball, not at the middle of the group: aiming at the
 * middle drives the robot between the balls.
 */
public class PollenTracker {
    static final double GROUP_GAP = 3.3;
    static final double SCORE_PER_BALL = 1.0;
    static final double SCORE_PER_AREA = 8.0;
    static final double SWITCH_HYSTERESIS = 1.25;
    /** Limelight 3A FOV: sqrt(54.5 * 42.2) ~ 48 degrees */
    static final double DEG_PER_SQRT_AREA = 48.0;

    public static class Ball {
        final double tx, ty, area, conf;
        public Ball(double tx, double ty, double area, double conf) {
            this.tx = tx; this.ty = ty; this.area = area; this.conf = conf;
        }
    }

    /** The ball we are driving to, and the group it is in. area = how big it looks (0..1 of the picture). */
    public static class Target {
        public final double tx, area, score, confidence;
        /** Middle of the group, used to recognise the same group in the next picture. */
        final double groupTx;
        public final int count, ballsSeen, groupsSeen;
        /** How many balls a single pickup could grab at once (1 or more). */
        public final int inReach;
        Target(Ball ball, Group group, int inReach, int ballsSeen, int groupsSeen) {
            this.inReach = inReach;
            this.tx = ball.tx; this.area = ball.area; this.confidence = ball.conf;
            this.groupTx = group.centerTx(); this.score = group.score(); this.count = group.balls.size();
            this.ballsSeen = ballsSeen; this.groupsSeen = groupsSeen;
        }
    }

    private static class Group {
        final List<Ball> balls = new ArrayList<>();
        double sumWeightedTx, sumWeight, maxArea;
        double centerTx() { return sumWeight > 0 ? sumWeightedTx / sumWeight : 0; }
        /** The easiest ball to get: of the ones about as close as the nearest, the one straightest ahead. */
        Ball easiest() {
            Ball best = null;
            for (Ball b : balls) {
                if (b.area < 0.7 * maxArea) continue;
                if (best == null || Math.abs(b.tx) < Math.abs(best.tx)) best = b;
            }
            return best;
        }
        double score() { return SCORE_PER_BALL * balls.size() + SCORE_PER_AREA * maxArea; }
    }

    private final ElapsedTime sinceSeen = new ElapsedTime();
    private Target last = null;

    public void reset() { last = null; }

    /** Returns the current target, holding the last one for a short time if a frame is missed. */
    public Target update(List<Ball> balls) {
        List<Group> groups = group(balls);
        Group best = null;
        for (Group g : groups) if (best == null || g.score() > best.score()) best = g;

        if (best != null) {
            if (last != null && sinceSeen.seconds() < RobotConfig.CHASE_LOST_TIMEOUT_S) {
                Group current = null;
                for (Group g : groups) {
                    double off = Math.abs(g.centerTx() - last.groupTx);
                    if (off < 10 && (current == null || off < Math.abs(current.centerTx() - last.groupTx))) current = g;
                }
                if (current != null && current != best && best.score() < SWITCH_HYSTERESIS * current.score()) {
                    best = current;
                }
            }
            sinceSeen.reset();
            Ball ball = best.easiest();
            last = new Target(ball, best, countInReach(balls, ball), balls.size(), groups.size());
            return last;
        }
        if (last != null && sinceSeen.seconds() < RobotConfig.CHASE_LOST_TIMEOUT_S) return last;
        last = null;
        return null;
    }

    /** How many balls a pickup of `target` could grab: those not too far to the side of it or behind it. */
    private static int countInReach(List<Ball> balls, Ball target) {
        double targetAway = ballWidthsAway(target.area);
        int n = 0;
        for (Ball b : balls) {
            double away = ballWidthsAway(b.area);
            double side = away * Math.tan(Math.toRadians(Math.abs(b.tx - target.tx)));
            if (side <= RobotConfig.REACH_SIDE_BALLS && away - targetAway <= RobotConfig.REACH_DEEP_BALLS) n++;
        }
        return Math.max(1, n);
    }

    /** Distance from the camera, in ball widths: the smaller a ball looks, the farther away it is. */
    private static double ballWidthsAway(double area) {
        return 1.0 / Math.toRadians(DEG_PER_SQRT_AREA * Math.sqrt(Math.max(area, 1e-6)));
    }

    private static List<Group> group(List<Ball> balls) {
        int n = balls.size();
        int[] parent = new int[n];
        for (int i = 0; i < n; i++) parent[i] = i;
        for (int i = 0; i < n; i++) {
            for (int j = i + 1; j < n; j++) {
                Ball a = balls.get(i), b = balls.get(j);
                double wa = DEG_PER_SQRT_AREA * Math.sqrt(Math.max(a.area, 1e-6));
                double wb = DEG_PER_SQRT_AREA * Math.sqrt(Math.max(b.area, 1e-6));
                double dist = Math.hypot(a.tx - b.tx, a.ty - b.ty);
                if (dist < GROUP_GAP * 0.5 * (wa + wb)) {
                    int ra = find(parent, i), rb = find(parent, j);
                    if (ra != rb) parent[ra] = rb;
                }
            }
        }
        Map<Integer, Group> groups = new HashMap<>();
        for (int i = 0; i < n; i++) {
            int root = find(parent, i);
            Group g = groups.get(root);
            if (g == null) { g = new Group(); groups.put(root, g); }
            Ball d = balls.get(i);
            g.balls.add(d);
            g.sumWeightedTx += d.tx * d.area;
            g.sumWeight += d.area;
            g.maxArea = Math.max(g.maxArea, d.area);
        }
        return new ArrayList<>(groups.values());
    }

    private static int find(int[] parent, int i) {
        while (parent[i] != i) { parent[i] = parent[parent[i]]; i = parent[i]; }
        return i;
    }
}
