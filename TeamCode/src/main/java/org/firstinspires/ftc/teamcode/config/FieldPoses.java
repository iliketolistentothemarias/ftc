package org.firstinspires.ftc.teamcode.config;

import org.firstinspires.ftc.teamcode.util.Pose2d;

/**
 * Where the robot goes, written for the RED alliance. BLUE is the same field turned around, which
 * {@link org.firstinspires.ftc.teamcode.util.Alliance} does automatically.
 *
 * FIELD COORDINATES (inches, degrees):
 *   origin  = center of the field
 *   +x      = to the right as seen from the audience (RED side is x < 0, BLUE is x > 0)
 *   +y      = away from the audience
 *   heading = 0 when the robot's FRONT (intake) faces +x, counter-clockwise positive
 *   the field is 144 x 144 in, so walls are at x = +-72 and y = +-72
 *
 * These come from the official drawings (see Field.java). The launch spots are not in here: the robot
 * works those out by itself (see brain/ShotPlanner).
 */
public final class FieldPoses {
    private FieldPoses() {}

    /** Starting spots. Must touch the wall, not be in the LOADING ZONE, and hold exactly 4 POLLEN (G304). */
    public enum Start {
        // The robot is 18 in long, so its center is 9 in from the wall it touches.
        BY_OUR_CELL("Start 1 - front on the wall behind our raised CELL", new Pose2d(-36, -63, -90)),
        BY_THE_DRIVERS("Start 2 - front on the drivers' wall", new Pose2d(-63, 4, 180));

        public final String label;
        public final Pose2d redPose;
        Start(String label, Pose2d redPose) { this.label = label; this.redPose = redPose; }
    }

    /** Partly inside our LOADING ZONE (PARK = 5 pts). Any heading that is square to the walls is fine. */
    public static Pose2d PARK = new Pose2d(-61.5, 36, 180);

    /** Robot center to the wall while the intake pulls POLLEN out of a FLOWER. TUNE with Test 10. */
    public static double FLOWER_DOCK_IN = 13.5;
    /** Over the 3 GARDEN balls it can reach (the 4th is stuck in the corner). TUNE with Test 10. */
    public static Pose2d GARDEN = new Pose2d(-62.5, -60, -90);
}
