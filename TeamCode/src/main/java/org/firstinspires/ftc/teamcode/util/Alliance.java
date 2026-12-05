package org.firstinspires.ftc.teamcode.util;

import org.firstinspires.ftc.teamcode.config.RobotConfig;

/**
 * RED or BLUE. Turns a RED field pose into this alliance's pose and knows our HIVE's AprilTags.
 */
public enum Alliance {
    RED(30, 37),
    BLUE(38, 45);

    /** BIOBUZZ HIVE CELL AprilTag IDs (manual 9.9): red 30-37, blue 38-45, 4 tags per CELL. */
    public final int firstTagId, lastTagId;

    Alliance(int firstTagId, int lastTagId) {
        this.firstTagId = firstTagId;
        this.lastTagId = lastTagId;
    }

    /**
     * How BLUE's poses relate to RED's. The GARDENS are in opposite corners, which suggests the
     * field is rotated 180° (ROTATE). If your field is a left/right mirror image instead, use MIRROR.
     * CHECK THIS against the field drawings (manual Figures 9-4 / 9-5) before your first BLUE run.
     */
    public enum Symmetry { ROTATE, MIRROR }
    public static Symmetry SYMMETRY = Symmetry.ROTATE;

    /** Convert a pose written for RED into this alliance's pose. */
    public Pose2d fromRed(Pose2d red) {
        if (this == RED) return red;
        if (SYMMETRY == Symmetry.ROTATE) {
            return Pose2d.ofRadians(-red.x, -red.y, red.heading + Math.PI);
        }
        return Pose2d.ofRadians(-red.x, red.y, Math.PI - red.heading);
    }

    /** Heading the robot has when it points straight away from this alliance's drivers. */
    public double driverForwardHeading() {
        return this == RED ? 0 : Math.PI;
    }

    /** G402 guard: is the robot center still safely on our half of the field? */
    public boolean safelyOnOurSide(Pose2d p) {
        double m = RobotConfig.AUTO_SIDE_MARGIN_IN;
        return this == RED ? p.x <= -m : p.x >= m;
    }

    public boolean isOurHiveTag(int id) {
        return id >= firstTagId && id <= lastTagId;
    }

    /** Each CELL has 4 tags; returns 0 or 1 for which CELL this tag belongs to. */
    public int cellOf(int id) {
        return (id - firstTagId) / 4;
    }
}
