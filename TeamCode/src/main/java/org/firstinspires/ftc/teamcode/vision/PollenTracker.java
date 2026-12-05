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

    /** The group we are driving to. area = image area of its nearest ball (0..1). */
    public static class Target {
        public final double tx, area, score, confidence;
        public final int count, ballsSeen, groupsSeen;
        Target(double tx, double area, double score, double confidence, int count, int ballsSeen, int groupsSeen) {
            this.tx = tx; this.area = area; this.score = score; this.confidence = confidence;
            this.count = count; this.ballsSeen = ballsSeen; this.groupsSeen = groupsSeen;
        }
    }

    private static class Group {
        int count;
        double sumWeightedTx, sumWeight, maxArea, maxConf;
        double centerTx() { return sumWeight > 0 ? sumWeightedTx / sumWeight : 0; }
        double score() { return SCORE_PER_BALL * count + SCORE_PER_AREA * maxArea; }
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
                    double off = Math.abs(g.centerTx() - last.tx);
                    if (off < 10 && (current == null || off < Math.abs(current.centerTx() - last.tx))) current = g;
                }
                if (current != null && current != best && best.score() < SWITCH_HYSTERESIS * current.score()) {
                    best = current;
                }
            }
            sinceSeen.reset();
            last = new Target(best.centerTx(), best.maxArea, best.score(), best.maxConf,
                    best.count, balls.size(), groups.size());
            return last;
        }
        if (last != null && sinceSeen.seconds() < RobotConfig.CHASE_LOST_TIMEOUT_S) return last;
        last = null;
        return null;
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
            g.count++;
            g.sumWeightedTx += d.tx * d.area;
            g.sumWeight += d.area;
            g.maxArea = Math.max(g.maxArea, d.area);
            g.maxConf = Math.max(g.maxConf, d.conf);
        }
        return new ArrayList<>(groups.values());
    }

    private static int find(int[] parent, int i) {
        while (parent[i] != i) { parent[i] = parent[parent[i]]; i = parent[i]; }
        return i;
    }
}
