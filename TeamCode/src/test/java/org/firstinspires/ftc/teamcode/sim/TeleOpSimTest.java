package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.config.FieldPoses;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.opmodes.TeleOpBlue;
import org.firstinspires.ftc.teamcode.opmodes.TeleOpRed;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Pose2d;
import org.firstinspires.ftc.teamcode.util.PoseStorage;
import org.junit.Test;

import java.util.function.Consumer;

/** Two minutes of TELEOP with a pretend driver who ONLY moves the left stick (and holds B at the end). */
public class TeleOpSimTest {
    private static final int MATCHES = 6;

    /** A not very good driver: looks 5 times a second and just pushes the stick toward the next thing. */
    private static class Driver {
        private final SimRobot r;
        private final Gamepad pad;
        private final boolean mustCount;
        private double waited = 0, pushedAtFlower = 0;
        private boolean launching = false;

        Driver(SimRobot r, Gamepad pad) { this.r = r; this.pad = pad; mustCount = !r.ballSensor; }

        void look(double dt) {
            pad.left_bumper = mustCount && r.onBoard >= 4;
            if (r.onBoard >= 4) launching = true;
            double[] ball = launching ? null : next();
            if (ball == null && r.onBoard > 0) launching = true;
            if (launching) {
                double tx = r.hiveX + (r.alliance == Alliance.RED ? -18 : 18), ty = r.up * 56;
                boolean there = Math.hypot(tx - r.x, ty - r.y) < 9;
                waited = there ? waited + dt : 0;
                if (r.onBoard == 0 || waited > 6) { launching = false; waited = 0; }
                if (there) stick(0, 0); else go(tx, ty);
            } else if (ball != null) {
                go(ball[0], ball[1]);
            } else {
                stick(0, 0);
            }
        }

        /** The nearest ball, or a FLOWER that still has some. */
        private double[] next() {
            double[] best = null;
            double nearest = 1e9;
            for (double[] b : r.balls) {
                if (Math.abs(b[0]) > 60 || Math.abs(b[1]) > 60) continue; // against a wall: too hard
                if (Math.abs(b[0]) < 40 && Math.abs(b[1]) < 35) continue; // under the HIVE
                double d = Math.hypot(b[0] - r.x, b[1] - r.y) + (b[1] * r.y < 0 ? 60 : 0);
                if (d < nearest) { nearest = d; best = b; }
            }
            for (double[] f : r.flowers) {
                if (f[3] == 0 || r.onBoard > 0) continue;
                double d = Math.hypot(f[0] - r.x, f[1] - r.y) + (f[1] * r.y < 0 ? 60 : 0) + 15;
                if (d >= nearest) continue;
                nearest = d;
                double c = Math.cos(Math.toRadians(f[2])), s = Math.sin(Math.toRadians(f[2]));
                double sideways = Math.abs(-(f[0] - r.x) * s + (f[1] - r.y) * c);
                boolean linedUp = sideways < 6 && (f[0] - r.x) * c + (f[1] - r.y) * s < 40;
                best = linedUp ? f : new double[] {f[0] - 26 * c, f[1] - 26 * s}; // first straight in front of it
            }
            return best;
        }

        /** Push the stick that way, around the HIVE. */
        private void go(double tx, double ty) {
            if (r.y * ty < 0 || (Math.abs(r.y) < 40 && Math.abs(ty - r.y) > 30)) {
                double cx = (r.x < 0 ? -1 : 1) * 48;
                if (Math.abs(r.x - cx) > 10 && Math.abs(r.y) > 34) { tx = cx; ty = Math.signum(r.y) * 44; }
                else if (r.y * ty < 0 || Math.abs(r.y) < 34) { tx = cx; ty = Math.signum(ty) * 46; }
            }
            double dx = tx - r.x, dy = ty - r.y, d = Math.max(0.01, Math.hypot(dx, dy)), push = Math.max(0.55, Math.min(1, d / 25));
            stick(dx / d * push, dy / d * push);
        }

        /** Field directions to the driver's own view: up on the stick = away from the drivers. */
        private void stick(double fx, double fy) {
            int sign = r.alliance == Alliance.RED ? 1 : -1;
            pad.left_stick_y = (float) (-fx * sign);
            pad.left_stick_x = (float) (-fy * sign);
        }
    }

    /** The position on the Driver Station. */
    private static Pose2d robotThinks(SimDriverStation ds) {
        java.util.regex.Matcher m = java.util.regex.Pattern.compile("heading\\): \\((-?[\\d.]+), (-?[\\d.]+)").matcher(ds.screen());
        assertTrue(ds.screen(), m.find());
        return new Pose2d(Double.parseDouble(m.group(1)), Double.parseDouble(m.group(2)), 0);
    }

    private double play(String what, boolean camera, Consumer<SimRobot> setUp) throws Exception {
        int tips = 0, in = 0, all = 0;
        double off = 0;
        for (int seed = 1; seed <= MATCHES; seed++) {
            PoseStorage.lastPose = null;
            Alliance alliance = seed % 2 == 0 ? Alliance.BLUE : Alliance.RED;
            SimRobot r = new SimRobot(alliance, alliance.fromRed(FieldPoses.Start.BY_OUR_CELL.redPose)).imperfect(seed);
            setUp.accept(r);
            SimDriverStation ds = new SimDriverStation(alliance == Alliance.RED ? new TeleOpRed() : new TeleOpBlue(),
                    r.hardware(true, camera, true), true, seed);
            ds.init(0.5);
            r.seconds = 0;
            ds.start();
            Driver driver = new Driver(r, ds.opMode.gamepad1);
            while (r.seconds < 113) {
                driver.look(0.2);
                ds.run(0.2);
                if (Integer.getInteger("watch", 0) == seed) System.out.printf("%.1f %s on %d  %s%n", r.seconds, r.truth(), r.onBoard, ds.screen().replace("\n", " | "));
            }
            ds.opMode.gamepad1.b = true; // PARK
            ds.run(120 - r.seconds);
            Pose2d end = r.truth(), park = alliance.fromRed(FieldPoses.PARK);
            ds.stop();
            System.out.printf("%s: %s #%d  %d TIPS, launched %d (%d in), ended %s, most on board %d, while tipping %d%n", what,
                    alliance, seed, r.tips, r.launches.size(), r.shotsIn, end, r.mostOnBoard, r.shotsWhileTipping);
            assertTrue("PARKED " + end, end.distanceTo(park) < 6);
            assertTrue("G407: never more than 4", r.mostOnBoard <= 4);
            assertTrue("G417: hardly ever launch while the HIVE is tipping", r.shotsWhileTipping <= 1);
            off += end.distanceTo(robotThinks(ds));
            tips += r.tips;
            in += r.shotsIn;
            all += r.launches.size();
        }
        System.out.printf("==== %s: %.1f TIPS on average, %d%% of the shots in, position off by %.1f in at the end%n", what, tips / (double) MATCHES, 100 * in / Math.max(1, all), off / MATCHES);
        return tips / (double) MATCHES;
    }

    @Test public void onlyTheLeftStick() throws Exception { assertTrue(play("TELEOP", true, r -> {}) >= 4); }

    /** After Test 12: the camera tilt is known, so the tags correct the position. */
    @Test public void withTagsCorrecting() throws Exception {
        double tilt = RobotConfig.CAMERA_TILT_DEG;
        RobotConfig.CAMERA_TILT_DEG = 41;
        RobotConfig.CAMERA_CORRECTS_POSITION = true;
        try { assertTrue(play("TELEOP, tags correct the position", true, r -> {}) >= 4); } finally {
            RobotConfig.CAMERA_TILT_DEG = tilt;
            RobotConfig.CAMERA_CORRECTS_POSITION = false;
        }
    }

    @Test public void withABallSensor() throws Exception { assertTrue(play("TELEOP with ball sensor", true, r -> r.ballSensor = true) >= 4); }

    @Test public void withoutCamera() throws Exception { assertTrue(play("TELEOP without camera", false, r -> r.ballSensor = true) >= 2); }
}
