package org.firstinspires.ftc.teamcode.util;

/**
 * Hands the robot's position from AUTO to TELEOP, so field-centric driving and HIVE aiming
 * keep working without re-zeroing. Static fields survive between OpModes until the app restarts.
 */
public final class PoseStorage {
    private PoseStorage() {}

    public static Pose2d lastPose = null;
    public static Alliance lastAlliance = null;
    public static long savedAtMs = 0;

    public static void save(Pose2d pose, Alliance alliance) {
        lastPose = pose;
        lastAlliance = alliance;
        savedAtMs = System.currentTimeMillis();
    }

    /** Only trust a pose saved in the last 2 minutes (AUTO -> TELEOP is about 8 seconds). */
    public static Pose2d recent(Alliance alliance) {
        if (lastPose == null || lastAlliance != alliance) return null;
        if (System.currentTimeMillis() - savedAtMs > 120_000) return null;
        return lastPose;
    }
}
