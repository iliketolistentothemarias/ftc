package org.firstinspires.ftc.teamcode.config;

import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Pose2d;

/**
 * The real BIOBUZZ field, from the drawings in the Competition Manual (section 9). Good to about 1 inch.
 * Inches. Same directions as FieldPoses: the center is (0, 0), +x is toward BLUE, +y is away from the audience.
 *
 * Each alliance has one HIVE in the middle of the field with a CELL at each end. ONE CELL FACES UP AT A
 * TIME, and only that one may be launched into (G417). Every TIP swaps them, so the robot has to go
 * around to the other side.
 */
public final class Field {
    private Field() {}

    public static final double WALL = 72;

    /** An end of the field, and the CELL that opens toward it. */
    public enum Side {
        AUDIENCE(-1), FAR(1);
        /** -1 or +1: which way along y. */
        public final int sign;
        Side(int sign) { this.sign = sign; }
        public Side other() { return this == AUDIENCE ? FAR : AUDIENCE; }
    }

    // ------------------------------------------------------------------ HIVE
    /** RED's HIVE is this far left of the center, BLUE's this far right (they are 25.5 in apart). */
    public static final double HIVE_X = 12.75;
    /** The raised CELL's opening: it leans back 30 degrees. Its lower edge is this far out from the center line... */
    public static final double LIP_OUT = 19.26, LIP_HEIGHT = 53.5, OPENING_TILT = Math.toRadians(30);
    /** ...and it is this big. The sides go straight up to OPENING_SHOULDER, then slope to a point. */
    public static final double OPENING_WIDTH = 20, OPENING_TALL = 14, OPENING_SHOULDER = 8.5;
    /** Aim a bit below the middle, 6.7 in up the opening. */
    public static final double AIM_UP = 6.7;
    public static final double AIM_OUT = LIP_OUT - AIM_UP * Math.sin(OPENING_TILT);
    public static final double AIM_HEIGHT = LIP_HEIGHT + AIM_UP * Math.cos(OPENING_TILT);

    /** Middle of the 4 AprilTags under the RAISED CELL, and where each tag is, left to right. */
    public static final double TAGS_OUT = 13.04, TAGS_HEIGHT = 49.9;
    public static final double[] TAG_OFFSETS = {-6.5, -2.75, 2.75, 6.5};

    public static double hiveX(Alliance alliance) { return alliance == Alliance.RED ? -HIVE_X : HIVE_X; }

    /** The CELL that faces up when the match starts. It already holds 3 NECTAR. */
    public static Side firstSide(Alliance alliance) { return alliance == Alliance.RED ? Side.AUDIENCE : Side.FAR; }

    // How many balls TIP a HIVE (official calibration: 7 POLLEN must not, 8 must; 3 NECTAR + 3 POLLEN must).
    public static final double NECTAR_WEIGHT = 1.67, TIP_WEIGHT = 7.5;
    public static final double FIRST_CELL_WEIGHT = 3 * NECTAR_WEIGHT;

    /** The frame stands on the floor here: this far from the center in x and y. Drive around it. */
    public static final double FRAME_X = 24.73, FRAME_Y = 19.5;

    // ------------------------------------------------------------------ places with POLLEN (written for RED)
    /** The two FLOWERS on RED's half: the middle of the ball column, against the wall. */
    public static final Pose2d SIDE_FLOWER = new Pose2d(-70, -24, 180);
    public static final Pose2d FAR_FLOWER = new Pose2d(-24, 70, 90);

    /** All 4 FLOWERS. The heading is the way the robot must face to collect from it. */
    public static final Pose2d[] FLOWERS = {
            SIDE_FLOWER, FAR_FLOWER, Alliance.BLUE.fromRed(SIDE_FLOWER), Alliance.BLUE.fromRed(FAR_FLOWER)};

    /** 4 POLLEN in a row in RED's GARDEN, along the audience wall, starting in the corner. */
    public static final double GARDEN_FIRST_X = -70.6, GARDEN_Y = -70.6, POLLEN_SIZE = 2.8;

    /** RED's LOADING ZONE. Part of the robot must be inside to PARK. */
    public static final double LOADING_ZONE_DEPTH = 11, LOADING_ZONE_FROM_Y = 24, LOADING_ZONE_TO_Y = 48;
}
