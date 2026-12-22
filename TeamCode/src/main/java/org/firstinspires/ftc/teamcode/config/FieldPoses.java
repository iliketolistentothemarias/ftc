package org.firstinspires.ftc.teamcode.config;

import org.firstinspires.ftc.teamcode.util.Pose2d;

/**
 * Where the robot goes in AUTO, written for the RED alliance. BLUE is mirrored automatically
 * (see {@link org.firstinspires.ftc.teamcode.util.Alliance}).
 *
 * FIELD COORDINATES (inches, degrees):
 *   origin  = center of the field
 *   +x      = to the right as seen from the audience (RED side is x < 0, BLUE is x > 0)
 *   +y      = away from the audience
 *   heading = 0 when the robot faces +x, counter-clockwise positive
 *   the field is 144 x 144 in, so walls are at x = +-72 and y = +-72
 *
 * THESE ARE PLACEHOLDERS. The manual only gives positions in figures, so measure your field:
 *   1. Put the robot at a start position and run "Test 03: Odometry" with that start selected.
 *   2. Drive by hand to each spot below; press A to record. Copy the numbers in here.
 *   3. Set MEASURED = true. Until then AUTO shows a warning on the Driver Station.
 */
public final class FieldPoses {
    private FieldPoses() {}

    /** Change to true after you replaced the placeholder numbers below with measured ones. */
    public static boolean MEASURED = false;

    /** Starting spots. Must touch the wall, not be in the LOADING ZONE, and hold exactly 4 POLLEN (G304). */
    public enum Start {
        // Robot is 18 in long, so touching the x = -72 wall puts its center at x = -63.
        HIVE_SIDE("Start 1 - near our HIVE", new Pose2d(-63, 24, 0)),
        AUDIENCE_SIDE("Start 2 - audience side", new Pose2d(-63, -30, 0));

        public final String label;
        public final Pose2d redPose;
        Start(String label, Pose2d redPose) { this.label = label; this.redPose = redPose; }
    }

    /** Where we launch from. The heading roughly faces the upward CELL; AprilTag aiming fine-tunes it. */
    public static Pose2d LAUNCH = new Pose2d(-36, 18, 45);

    /** Spot to start looking for POLLEN with the camera (near our GARDEN). */
    public static Pose2d POLLEN_SEARCH = new Pose2d(-48, -40, -90);

    /** End of AUTO: at least partly inside our LOADING ZONE (PARK = 5 pts). */
    public static Pose2d PARK = new Pose2d(-50, -60, 0);
}
