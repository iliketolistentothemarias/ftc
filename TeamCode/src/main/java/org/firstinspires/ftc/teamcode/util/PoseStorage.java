package org.firstinspires.ftc.teamcode.util;

import org.firstinspires.ftc.teamcode.config.Field;

/**
 * Hands the robot's position from AUTO to TELEOP, so field-centric driving and HIVE aiming
 * keep working without re-zeroing. Static fields survive between OpModes until the app restarts.
 */
public final class PoseStorage {
    private PoseStorage() {}

    public static Pose2d lastPose = null;
    public static Alliance lastAlliance = null;
    public static long savedAtMs = 0;
    /** What AUTO knew about our HIVE. */
    public static Field.Side raisedCell = null;
    public static double cellWeight = 0;
    public static int ballsOnBoard = 0;

    public static void save(Pose2d pose, Alliance alliance) {
        lastPose = pose;
        lastAlliance = alliance;
        raisedCell = null;
        savedAtMs = System.currentTimeMillis();
    }

    public static void save(Pose2d pose, Alliance alliance, Field.Side raisedCell, double cellWeight, int ballsOnBoard) {
        save(pose, alliance);
        PoseStorage.raisedCell = raisedCell;
        PoseStorage.cellWeight = cellWeight;
        PoseStorage.ballsOnBoard = ballsOnBoard;
    }

    /** Only trust a pose saved in the last 2 minutes (AUTO -> TELEOP is about 8 seconds). */
    public static Pose2d recent(Alliance alliance) {
        if (lastPose == null || lastAlliance != alliance) return null;
        if (System.currentTimeMillis() - savedAtMs > 120_000) return null;
        return lastPose;
    }
}
