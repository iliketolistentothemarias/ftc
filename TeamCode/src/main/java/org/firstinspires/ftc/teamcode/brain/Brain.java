package org.firstinspires.ftc.teamcode.brain;

import org.firstinspires.ftc.teamcode.config.Field;
import org.firstinspires.ftc.teamcode.config.Field.Side;
import org.firstinspires.ftc.teamcode.config.FieldPoses;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Pose2d;

import java.util.ArrayList;
import java.util.List;

/**
 * THE DECISION MAKER. It plays the rest of AUTO in its head: every order of "launch here", "collect
 * there" and "PARK" that fits in the time that is left. It keeps the one worth the most points and
 * tells the robot the first step. After every step it thinks again with what REALLY happened, so a
 * missed shot, an empty FLOWER or a slow drive changes the plan.
 *
 * Why this and not a chatbot-style AI (LLM)? The Control Hub is a small computer with no internet in a match,
 * and an answer is needed in milliseconds. This finds the best plan it can score, and never makes up a move.
 */
public class Brain {
    // What things are worth, in points.
    private static final double TIP = 20, PARK = 5;
    /** A ball in the CELL is not worth points in AUTO, but it is part of the next TIP. */
    private static final double BALL_IN_CELL = 1.5, BALL_ON_BOARD = 0.8;
    /** Between two equal plans, take the faster one. */
    private static final double PER_SECOND = 0.05;

    private static final double AIM_S = 0.35, PER_BALL_S = 0.42, TIP_S = 1.6, LAST_TIP_S = 2.0;

    /** A place with POLLEN. */
    public static class Source {
        public final String name;
        /** First stop a little in front of it, lined up. Then drive in. */
        public final Pose2d approach, dock;
        public final double seconds;
        public int balls;
        /** The balls lie loose on the floor (GARDEN), not in a FLOWER. */
        public final boolean onFloor;
        Source(String name, Pose2d approach, Pose2d dock, double seconds, int balls) {
            this.name = name; this.approach = approach; this.dock = dock; this.seconds = seconds; this.balls = balls;
            onFloor = name.equals("GARDEN");
        }
    }

    public enum Kind { LAUNCH, COLLECT, PARK }

    public static class Step {
        public final Kind kind;
        public final Pose2d where;
        /** For COLLECT. */
        public final Source source;
        /** For LAUNCH: how many. */
        public final int balls;
        Step(Kind kind, Pose2d where, Source source, int balls) {
            this.kind = kind; this.where = where; this.source = source; this.balls = balls;
        }
        @Override public String toString() {
            return kind == Kind.LAUNCH ? "launch " + balls : kind == Kind.COLLECT ? source.name : "PARK";
        }
    }

    /** What the robot knows right now. */
    public static class Situation {
        public Pose2d pose;
        public double secondsLeft;
        public int onBoard;
        public Side up;
        public double cellWeight;
        /** Seconds until the HIVE has settled and we may launch again. */
        public double tipping;
    }

    private static class Spot {
        final Pose2d pose;
        final double chance;
        Spot(Pose2d pose, double chance) { this.pose = pose; this.chance = chance; }
    }

    private final Alliance alliance;
    private final int side;
    /** Is PARK part of the plan? */
    public boolean mayPark;
    private final Pose2d park;
    public final List<Source> sources = new ArrayList<>();
    private final List<Spot> audienceSpots = new ArrayList<>(), farSpots = new ArrayList<>();
    private String planText = "";

    // The best plan found so far while searching.
    private double bestValue;
    private boolean bestIsInTime = true;
    private List<Step> bestPlan;

    /** @param stayOnOurSide true in AUTO (G402) */
    public Brain(Alliance alliance, ShotPlanner shots, boolean stayOnOurSide, boolean mayPark) {
        this.alliance = alliance;
        this.mayPark = mayPark;
        side = !stayOnOurSide ? 0 : alliance == Alliance.RED ? -1 : 1;
        park = alliance.fromRed(FieldPoses.PARK);

        double d = Field.WALL - FieldPoses.FLOWER_DOCK_IN;
        double sideY = Field.SIDE_FLOWER.y, farX = Field.FAR_FLOWER.x;
        add("side FLOWER", new Pose2d(-d + 6, sideY, 180), new Pose2d(-d, sideY, 180), RobotConfig.FLOWER_SECONDS, 4);
        add("far FLOWER", new Pose2d(farX, d - 6, 90), new Pose2d(farX, d, 90), RobotConfig.FLOWER_SECONDS, 4);
        Pose2d g = FieldPoses.GARDEN;
        add("GARDEN", new Pose2d(g.x + 2, g.y + 9, g.headingDeg()), g, RobotConfig.GARDEN_SECONDS, 3);

        for (int x = -60; x <= 60; x += 6) {
            if (side != 0 && x * side < RobotConfig.AUTO_SIDE_MARGIN_IN) continue;
            for (int y = 36; y <= 58; y += 5) {
                addSpot(shots, x, -y, Side.AUDIENCE, audienceSpots);
                addSpot(shots, x, y, Side.FAR, farSpots);
            }
        }
    }

    private void add(String name, Pose2d approach, Pose2d dock, double seconds, int balls) {
        sources.add(new Source(name, alliance.fromRed(approach), alliance.fromRed(dock), seconds, balls));
    }

    private void addSpot(ShotPlanner shots, double x, double y, Side side, List<Spot> to) {
        ShotPlanner.Shot shot = shots.solve(new Pose2d(x, y, 0), 0, 0, side);
        if (shot.chance >= 0.92) to.add(new Spot(Pose2d.ofRadians(x, y, shot.heading), shot.chance));
    }

    /** Leave for the LOADING ZONE when this many seconds are left. */
    public double secondsToPark(Pose2d from) {
        return Navigator.seconds(from, park, side) + RobotConfig.PARK_SPARE_SECONDS;
    }

    public Pose2d park() { return park; }

    /** The nearest good place to launch from. */
    public Pose2d nearestSpot(Pose2d from, Side up) { return spotOnTheWay(from, null, up).pose; }

    /** The plan in words, for the screen. */
    public String planText() { return planText; }

    /** False: this plan gives up the safe time to PARK (5 points), because it gets a TIP (20 points) instead. */
    public boolean leavesTimeToPark() { return bestIsInTime; }

    /** The best next step. Never null: when nothing else fits, PARK. */
    public Step decide(Situation now) {
        bestValue = Double.NEGATIVE_INFINITY;
        bestPlan = new ArrayList<>();
        look(now.pose, now.secondsLeft, now.onBoard, now.up, now.cellWeight, now.tipping, 0, new ArrayList<>());
        if (bestPlan.isEmpty()) bestPlan.add(new Step(Kind.PARK, park, null, 0));
        StringBuilder text = new StringBuilder();
        for (Step s : bestPlan) text.append(text.length() == 0 ? "" : " > ").append(s);
        planText = text.toString();
        return bestPlan.get(0);
    }

    /** Try everything that can come next, then everything after that, and so on. */
    private void look(Pose2d pose, double left, int onBoard, Side up, double weight, double tipping,
                      double value, List<Step> plan) {
        // 1. Stop here and PARK.
        double toPark = secondsToPark(pose);
        boolean parks = mayPark && left >= toPark - RobotConfig.PARK_SPARE_SECONDS;
        double total = value + (parks ? PARK : 0) + onBoard * BALL_ON_BOARD;
        if (total > bestValue) {
            bestValue = total;
            bestIsInTime = left >= toPark;
            bestPlan = new ArrayList<>(plan);
            bestPlan.add(new Step(Kind.PARK, park, null, 0));
        }

        // 2. Launch, from the spot that is best on the way to whatever comes after it.
        if (onBoard > 0) {
            int balls = Math.min(onBoard, HiveTracker.ballsToTip(weight));
            List<Pose2d> next = new ArrayList<>();
            next.add(park);
            for (Source s : sources) if (s.balls > 0) next.add(s.approach);
            List<Spot> tried = new ArrayList<>();
            for (Pose2d after : next) {
                Spot spot = spotOnTheWay(pose, after, up);
                if (tried.contains(spot)) continue;
                tried.add(spot);
                double t = Math.max(Navigator.seconds(pose, spot.pose, side) + AIM_S, tipping) + balls * PER_BALL_S;
                boolean tips = balls >= HiveTracker.ballsToTip(weight);
                // A TIP is worth more than PARK, as long as it still happens before the end.
                if (left - t < (mayPark && !tips ? secondsToPark(spot.pose) : LAST_TIP_S)) continue;
                double worth = tips ? TIP * Math.pow(spot.chance, 2) : balls * BALL_IN_CELL * spot.chance;
                plan.add(new Step(Kind.LAUNCH, spot.pose, null, balls));
                look(spot.pose, left - t, onBoard - balls, tips ? up.other() : up, tips ? 0 : weight + balls,
                        tips ? TIP_S : 0, value + worth - PER_SECOND * t, plan);
                plan.remove(plan.size() - 1);
            }
        }

        // 3. Collect. Never risk holding more than 4 (G407).
        for (Source s : sources) {
            if (s.balls == 0 || onBoard + s.balls > RobotConfig.MAX_CONTROLLED) continue;
            double t = Navigator.seconds(pose, s.approach, side) + 0.3 + s.seconds;
            if (left - t < LAST_TIP_S) continue;
            int got = s.balls;
            s.balls = 0;
            plan.add(new Step(Kind.COLLECT, s.dock, s, got));
            look(s.dock, left - t, onBoard + got, up, weight, Math.max(0, tipping - t), value - PER_SECOND * t, plan);
            plan.remove(plan.size() - 1);
            s.balls = got;
        }
    }

    /** The launch spot that costs the least driving between `from` and `after` (null = just the nearest). */
    private Spot spotOnTheWay(Pose2d from, Pose2d after, Side up) {
        Spot best = null;
        double lowest = Double.POSITIVE_INFINITY;
        for (Spot s : up == Side.AUDIENCE ? audienceSpots : farSpots) {
            double cost = Navigator.seconds(from, s.pose, side) + 6 * (1 - s.chance);
            if (after != null) cost += Navigator.seconds(s.pose, after, side);
            if (cost < lowest) {
                lowest = cost;
                best = s;
            }
        }
        return best;
    }
}
