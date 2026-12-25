package org.firstinspires.ftc.teamcode.vision;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Hw;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * Owns the Limelight 3A. Two jobs, one pipeline at a time:
 *   POLLEN   - neural detector finds yellow POLLEN on the floor (see PollenTracker)
 *   APRILTAG - finds the 36h11 tags under our HIVE's CELLS so we can aim the launcher
 *
 * Results from the wrong pipeline (the first frames after a switch) are ignored.
 */
public class Vision {
    public enum Mode { POLLEN, APRILTAG }

    private final Limelight3A limelight;
    private volatile Mode mode = null;
    private volatile boolean color = false;
    private String sees = "";
    public final PollenTracker pollen = new PollenTracker();

    /** Where our upward CELL is. */
    public static class HiveTarget {
        public final double tx, ty;
        public final int tagCount;
        HiveTarget(double tx, double ty, int tagCount) { this.tx = tx; this.ty = ty; this.tagCount = tagCount; }
    }

    /** Our HIVE's tags in one picture. [0] = the CELL with our 4 lower tag numbers, [1] = the other CELL. */
    public static class HiveView {
        public final int[] count = new int[2];
        /** Middle of the tags that were found, in degrees. */
        public final double[] tx = new double[2], ty = new double[2];
    }

    public Vision(HardwareMap map) {
        limelight = Hw.tryGet(map, Limelight3A.class, RobotConfig.LIMELIGHT);
        if (limelight != null) {
            limelight.setPollRateHz(100);
            limelight.start();
            setMode(Mode.APRILTAG);
        }
    }

    public boolean present() { return limelight != null; }

    public Mode getMode() { return mode; }

    /** What the camera found in the last picture, in words. */
    public String sees() { return sees; }

    /** Is the camera sending results right now? False while it starts up, or when it is unplugged. */
    public boolean answering() { return limelight != null && limelight.isConnected(); }

    /**
     * The camera's network address (for its live video), or null.
     * "Configure Robot" shows something like eth0:172.29.0.29. That is the HUB's end of the USB cable.
     * The camera is at the same address, but ending in .1 (the SDK does the same swap).
     */
    public String address() {
        if (limelight == null) return null;
        String info = limelight.getConnectionInfo();
        if (info == null || info.lastIndexOf('.') < 0) return null;
        return info.substring(info.lastIndexOf(':') + 1, info.lastIndexOf('.')) + ".1";
    }

    public void setMode(Mode m) {
        if (limelight == null || m == mode) return;
        mode = m;
        if (!color) limelight.pipelineSwitch(slot(m));
        pollen.reset();
    }

    private static int slot(Mode m) {
        return m == Mode.POLLEN ? RobotConfig.PIPELINE_POLLEN : RobotConfig.PIPELINE_APRILTAG;
    }

    /** True while the camera sends a color picture. It finds no HIVE tags and no POLLEN then. */
    public boolean inColor() { return color; }

    /**
     * Color picture (spare pipeline) on or off, for the dashboard. It stays that way until the next
     * call or the next program. Returns "" or what went wrong.
     * Slow: never call this from the robot's loop.
     */
    public synchronized String lookInColor(boolean on, int exposureMs) {
        if (limelight == null) return "No Limelight in the robot configuration.";
        color = on; // first, so the robot's loop does not switch it back
        if (limelight.pipelineSwitch(on ? RobotConfig.PIPELINE_COLOR : slot(mode))) {
            return on ? new ColorPicture(address()).setUp(exposureMs) : "";
        }
        color = !on;
        return "The Limelight did not switch pipelines. Is it plugged in and started up?";
    }

    /** The pipeline the camera says it is using, or -1 when it does not answer. */
    public int pipelineNow() { return answering() ? limelight.getLatestResult().getPipelineIndex() : -1; }

    /** Latest fresh result from the pipeline we asked for, or null. */
    private LLResult fresh() {
        if (limelight == null || mode == null || color) return null;
        LLResult r = limelight.getLatestResult();
        // isValid() only means "found something". A picture with nothing in it is also useful.
        if (r == null || r.getStaleness() > 200) return null;
        int wanted = mode == Mode.POLLEN ? RobotConfig.PIPELINE_POLLEN : RobotConfig.PIPELINE_APRILTAG;
        if (r.getPipelineIndex() != wanted) return null;
        return r;
    }

    private static double flip(double tx) {
        return RobotConfig.CAMERA_UPSIDE_DOWN ? -tx : tx;
    }

    private static String side(double tx) {
        return String.format(Locale.US, "%.0f° %s", Math.abs(tx), tx < 0 ? "left" : "right");
    }

    // ---------------------------------------------------------------- pollen
    /** Call every loop while in POLLEN mode. Returns the group of pollen to drive to, or null. */
    public PollenTracker.Target updatePollen() {
        setMode(Mode.POLLEN);
        LLResult r = fresh();
        List<PollenTracker.Ball> balls = new ArrayList<>();
        if (r != null) {
            for (LLResultTypes.DetectorResult d : r.getDetectorResults()) {
                if (!"pollen".equalsIgnoreCase(d.getClassName())) continue;
                if (d.getConfidence() < RobotConfig.POLLEN_MIN_CONFIDENCE) continue;
                balls.add(new PollenTracker.Ball(flip(d.getTargetXDegrees()), d.getTargetYDegrees(),
                        d.getTargetArea(), d.getConfidence()));
            }
        }
        PollenTracker.Target target = pollen.update(balls);
        sees = balls.size() + " POLLEN" + (target == null ? "" : ", driving to one " + side(target.tx));
        return target;
    }

    // ---------------------------------------------------------------- hive
    /**
     * Call every loop while in APRILTAG mode. Finds our alliance's CELL tags and returns the
     * CELL that is higher in the image (the upward-facing one, which is the one you launch into).
     */
    public HiveTarget updateHive(Alliance alliance) {
        HiveView view = lookAtHive(alliance);
        if (view == null) return null;
        int best = -1;
        for (int c = 0; c < 2; c++) {
            if (view.count[c] > 0 && (best < 0 || view.ty[c] > view.ty[best])) best = c;
        }
        if (best < 0) return null;
        HiveTarget hive = new HiveTarget(view.tx[best], view.ty[best], view.count[best]);
        sees = "upward CELL " + side(hive.tx) + " (" + hive.tagCount + (hive.tagCount == 1 ? " tag)" : " tags)");
        return hive;
    }

    /** All of our tags in the newest picture. Null when there is no picture (not the same as no tags!). */
    public HiveView lookAtHive(Alliance alliance) {
        setMode(Mode.APRILTAG);
        LLResult r = fresh();
        sees = "no HIVE tags";
        if (r == null) return null;
        List<LLResultTypes.FiducialResult> tags = r.getFiducialResults();
        if (tags == null) tags = Collections.emptyList();

        HiveView view = new HiveView();
        for (LLResultTypes.FiducialResult t : tags) {
            int id = t.getFiducialId();
            if (!alliance.isOurHiveTag(id)) continue;
            int cell = alliance.cellOf(id);
            view.tx[cell] += flip(t.getTargetXDegrees());
            view.ty[cell] += t.getTargetYDegrees();
            view.count[cell]++;
        }
        int total = view.count[0] + view.count[1];
        for (int c = 0; c < 2; c++) {
            if (view.count[c] == 0) continue;
            view.tx[c] /= view.count[c];
            view.ty[c] /= view.count[c];
        }
        if (total > 0) sees = total + " tags of our HIVE";
        return view;
    }

    public void stop() {
        if (limelight != null) limelight.stop();
    }
}
