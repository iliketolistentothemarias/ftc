package org.firstinspires.ftc.teamcode.brain;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.Field;
import org.firstinspires.ftc.teamcode.config.Field.Side;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.dashboard.Dashboard;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Pose2d;
import org.firstinspires.ftc.teamcode.vision.Vision;

/**
 * Knows which CELL of our HIVE faces up right now, and how many more balls TIP it.
 *
 * Three clues, best first:
 *   1. The camera sees tags. They are under the CELLS and only the raised CELL shows them to a robot
 *      standing on its side. So "I see our tags from here" means "the CELL on this side is up".
 *   2. The camera SHOULD see tags from here, saw some earlier, and sees none: the HIVE has TIPPED.
 *   3. Without a camera: count our own shots. Enough balls = it TIPS.
 *
 * While it is not sure (a TIP is probably happening) the robot must not launch: G417.
 */
public class HiveTracker {
    /** From the last launch until the HIVE has settled on its other side: flight + tip. */
    private static final double TIP_TAKES_S = 1.6;
    /** Still seeing the tags this long after the last launch: it did not TIP. */
    private static final double STILL_UP_S = 1.3;
    private static final double SETTLE_S = 0.7;
    private static final double BELIEVE_SEEN_S = 0.10, BELIEVE_MISSING_S = 0.35;
    /** Closer to the middle than this, a tag says nothing about the side. */
    private static final double CLEARLY_ON_A_SIDE_IN = 24;

    private final Alliance alliance;
    private Side up;
    private double weight;
    private int tips = 0;
    private boolean everSeen = false, seenNow = false, missingNow = false, flippedByCounting = false;
    private double aimCorrection = 0;

    private final ElapsedTime sinceShot = new ElapsedTime(), sinceFlip = new ElapsedTime();
    private final ElapsedTime notSeeing = new ElapsedTime(), notMissing = new ElapsedTime();

    public HiveTracker(Alliance alliance) {
        this.alliance = alliance;
        startOfMatch();
    }

    /** The official starting position: 3 NECTAR in the raised CELL. */
    public void startOfMatch() { set(Field.firstSide(alliance), Field.FIRST_CELL_WEIGHT); }

    /** Continue from what AUTO knew. */
    public void set(Side up, double weight) {
        this.up = up;
        this.weight = weight;
    }

    public Side up() { return up; }
    /** How full the raised CELL should be, in POLLEN weights. */
    public double weight() { return weight; }
    public int tips() { return tips; }
    public boolean seesTags() { return seenNow; }

    /** False while a TIP is probably happening. Don't launch then. */
    public boolean sure() {
        return weight < Field.TIP_WEIGHT && !missingNow && (tips == 0 || sinceFlip.seconds() > SETTLE_S);
    }

    public int ballsToTip() { return ballsToTip(weight); }
    public static int ballsToTip(double weight) { return Math.max(0, (int) Math.ceil(Field.TIP_WEIGHT - weight - 1e-6)); }

    /** Add this to the heading: what the camera says minus what odometry says (radians). */
    public double aimCorrection() { return aimCorrection; }

    /** Tell it that a ball went out. */
    public void shot() {
        weight += 1;
        sinceShot.reset();
    }

    /** The driver says: it is the other one. */
    public void flip(String why) {
        up = up.other();
        weight = 0;
        tips++;
        aimCorrection = 0;
        flippedByCounting = false;
        sinceFlip.reset();
        notSeeing.reset();
        notMissing.reset();
        Dashboard.event("Raised CELL is now on the " + up + " side (" + why + ")");
    }

    /** The camera shows that it is the other one. */
    private void flipSeen(String why) {
        boolean countedWrong = flippedByCounting;
        flip(why);
        // We only THOUGHT it had TIPPED: one of our balls missed, so it needs one more.
        if (countedWrong) weight = Field.TIP_WEIGHT - 1;
    }

    /** Call once per loop. `view` is null when the camera is doing something else or is not there. */
    public void update(Pose2d pose, Vision.HiveView view) {
        Side here = Math.abs(pose.y) < CLEARLY_ON_A_SIDE_IN ? null : pose.y < 0 ? Side.AUDIENCE : Side.FAR;
        int cell = here == null ? -1 : cellOn(here);
        seenNow = view != null && cell >= 0 && view.count[cell] >= 2;
        if (!seenNow) notSeeing.reset();
        boolean missing = view != null && !seenNow && everSeen && here == up && shouldSeeTags(pose);
        if (!missing) notMissing.reset();
        missingNow = missing && notMissing.seconds() > 0.05;

        if (seenNow && notSeeing.seconds() >= BELIEVE_SEEN_S) {
            everSeen = true;
            if (here != up) {
                flipSeen("camera");
            } else {
                if (weight >= Field.TIP_WEIGHT && sinceShot.seconds() > STILL_UP_S) {
                    weight = Field.TIP_WEIGHT - 1; // it should have TIPPED, so something missed: one more
                    Dashboard.event("No TIP yet: one more ball");
                }
                correctAim(pose, view.tx[cell], view.count[cell]);
            }
        } else if (missing && notMissing.seconds() >= BELIEVE_MISSING_S) {
            flipSeen("the tags are gone");
        } else if (weight >= Field.TIP_WEIGHT && sinceShot.seconds() > TIP_TAKES_S && !seenNow) {
            flip("counted the balls");
            flippedByCounting = true;
        }
    }

    /** Which half of our 8 tag numbers hangs under the CELL on this side (manual 9.9). */
    private int cellOn(Side side) {
        boolean firstFour = alliance == Alliance.RED ? side == Side.FAR : side == Side.AUDIENCE;
        return firstFour ? 0 : 1;
    }

    private double tagsX() { return Field.hiveX(alliance); }
    private double tagsY(Side side) { return side.sign * Field.TAGS_OUT; }

    /** Direction from the camera to the raised CELL's tags, seen from the camera's own middle line (radians, left = +). */
    private double expectedBearing(Pose2d p) {
        double cx = p.x + RobotConfig.CAMERA_FORWARD_IN * Math.cos(p.heading);
        double cy = p.y + RobotConfig.CAMERA_FORWARD_IN * Math.sin(p.heading);
        double looks = p.heading + (RobotConfig.CAMERA_FACES_BACK ? Math.PI : 0);
        return Pose2d.wrap(Math.atan2(tagsY(up) - cy, tagsX() - cx) - looks);
    }

    /**
     * Where the tags say the robot is, minus where odometry says it is: {dx, dy} in inches. Null when the
     * middle of the CELL is not clearly in view or the answer makes no sense. The gyro gives the heading.
     */
    public double[] positionError(Pose2d p, Vision.HiveView view) {
        if (!seenNow || view == null) return null;
        int cell = cellOn(up);
        if (view.count[cell] < Field.TAG_OFFSETS.length) return null;
        double steep = Math.toRadians(RobotConfig.CAMERA_TILT_DEG + view.ty[cell]);
        double distance = (Field.TAGS_HEIGHT - RobotConfig.CAMERA_HEIGHT_IN) / Math.tan(steep);
        double toTags = p.heading + (RobotConfig.CAMERA_FACES_BACK ? Math.PI : 0)
                - Math.toRadians(view.tx[cell] - RobotConfig.AIM_TX_OFFSET_DEG);
        double x = tagsX() - distance * Math.cos(toTags) - RobotConfig.CAMERA_FORWARD_IN * Math.cos(p.heading);
        double y = tagsY(up) - distance * Math.sin(toTags) - RobotConfig.CAMERA_FORWARD_IN * Math.sin(p.heading);
        double dx = x - p.x, dy = y - p.y;
        return Math.hypot(dx, dy) < 10 ? new double[] {dx, dy} : null;
    }

    /** If the robot really is where odometry says, the camera is tilted up this much. NaN without tags. */
    public double measuredTilt(Pose2d p, Vision.HiveView view) {
        int cell = cellOn(up);
        if (!seenNow || view == null || view.count[cell] < Field.TAG_OFFSETS.length) return Double.NaN;
        double cx = p.x + RobotConfig.CAMERA_FORWARD_IN * Math.cos(p.heading);
        double cy = p.y + RobotConfig.CAMERA_FORWARD_IN * Math.sin(p.heading);
        double distance = Math.hypot(tagsX() - cx, tagsY(up) - cy);
        return Math.toDegrees(Math.atan2(Field.TAGS_HEIGHT - RobotConfig.CAMERA_HEIGHT_IN, distance)) - view.ty[cell];
    }

    private boolean shouldSeeTags(Pose2d p) {
        double distance = Math.hypot(tagsX() - p.x, tagsY(up) - p.y);
        double height = Math.toDegrees(Math.atan2(Field.TAGS_HEIGHT - RobotConfig.CAMERA_HEIGHT_IN, distance));
        return distance > 25 && distance < 70
                && Math.abs(Math.toDegrees(expectedBearing(p))) < 15
                && Math.abs(height - RobotConfig.CAMERA_TILT_DEG) < 12;
    }

    private void correctAim(Pose2d pose, double tx, int tags) {
        if (tags < Field.TAG_OFFSETS.length) return; // only the middle of all 4 is the middle of the CELL
        double measured = -Math.toRadians(tx - RobotConfig.AIM_TX_OFFSET_DEG); // tx is positive to the RIGHT
        double off = Pose2d.wrap(measured - expectedBearing(pose));
        double limit = Math.toRadians(8);
        off = Math.max(-limit, Math.min(limit, off));
        aimCorrection += 0.15 * (off - aimCorrection);
    }
}
