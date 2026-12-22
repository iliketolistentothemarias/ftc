package org.firstinspires.ftc.teamcode.dashboard;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.config.FieldPoses;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Pose2d;
import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import java.util.ArrayDeque;
import java.util.Deque;
import java.util.function.Supplier;

/**
 * Remembers what the robot is doing, so the dashboard page can show it live.
 *
 * Robot.update() calls record() every loop, so EVERY program shows up on the dashboard. It only
 * reads the robot, never moves it. (Moving it is RemoteControls + "Test 11: Dashboard Control".)
 *
 * The robot loop writes here and the web server reads here, on different threads. That is why the
 * methods are synchronized, and why the web server never touches the motors or sensors itself.
 */
public final class Dashboard {
    private Dashboard() {}

    private static final int SAMPLE_EVERY_MS = 50, DETAILS_EVERY_MS = 100, BATTERY_EVERY_MS = 1000;
    private static final int SAMPLES_KEPT = 1200;   // one minute
    private static final int EVENTS_KEPT = 100;
    private static final int WATCHED_FOR_MS = 2000;
    /** No update for this long means the program has ended. */
    private static final int RUNNING_FOR_MS = 1000;
    /** Nothing on this robot is this fast, so the position was set by hand (inches per second). */
    private static final double JUMP_SPEED = 150;

    /** One dot on the path, and one point on each graph. */
    private static class Sample {
        long number, ms;
        double x, y, headingDeg, speed, rpm, targetRpm, loopMs;
        boolean jumped;
    }

    private static class Event { long number, ms; String text; }

    /** Different every time the robot's app starts, so the page knows to start over. */
    private static final long BOOT = System.currentTimeMillis();

    private static final Deque<Sample> samples = new ArrayDeque<>();
    private static final Deque<Event> events = new ArrayDeque<>();
    private static long lastNumber = 0;

    private static Robot robot;
    private static OpMode opMode;
    private static String program = "", kind = "";
    private static int run = 0;
    private static long startedAt, lastUpdate = 0, lastSample = 0, lastDetails = 0, lastBattery = 0;
    private static double volts = 0;
    private static Pose2d target;
    private static JSONObject details = new JSONObject();
    private static JSONObject setup = new JSONObject();
    private static Supplier<String> configurationName = () -> "";
    private static boolean broken = false;
    private static volatile long lastWatched = 0;
    private static volatile String cameraHost;
    private static volatile String videoProblem = "";

    // ------------------------------------------------------------------ called by the robot code
    /**
     * Called first thing by the Robot constructor. Checks the parts before anything can go wrong, so
     * the page can say what is missing even when the program cannot start.
     */
    public static synchronized void programStarting(OpMode newOpMode) {
        robot = null;
        opMode = newOpMode;
        TeleOp teleOp = newOpMode.getClass().getAnnotation(TeleOp.class);
        Autonomous auto = newOpMode.getClass().getAnnotation(Autonomous.class);
        program = teleOp != null ? teleOp.name() : auto != null ? auto.name() : newOpMode.getClass().getSimpleName();
        kind = auto != null ? "auto" : "teleop";
        run++;
        startedAt = lastUpdate = now();
        lastSample = lastDetails = lastBattery = 0;
        target = null;
        details = new JSONObject();
        broken = false;
        samples.clear();
        event("Program: " + program);
        try {
            setup = PartsCheck.check(newOpMode.hardwareMap).put("configuration", configurationName.get());
        } catch (JSONException | RuntimeException e) {
            setup = new JSONObject();
            RobotLog.ee("Dashboard", e, "Could not check the parts");
        }
    }

    /** Called at the end of the Robot constructor. */
    public static synchronized void robotReady(Robot newRobot) {
        robot = newRobot;
        lastUpdate = now();
        if (robot.vision.address() != null) cameraHost = robot.vision.address();
    }

    /** How to look up the name of the active robot configuration. Only works on the hub. */
    static synchronized void findConfigurationNameWith(Supplier<String> supplier) { configurationName = supplier; }

    /** Called by Robot.update(), every loop. A problem in here must never stop the robot. */
    public static synchronized void record(Robot from) {
        if (from != robot || broken) return;
        try {
            long now = now();
            lastUpdate = now;
            if (now - lastSample >= SAMPLE_EVERY_MS) addSample(now);
            boolean watched = now - lastWatched < WATCHED_FOR_MS;
            if (watched && now - lastDetails >= DETAILS_EVERY_MS) readDetails(now);
        } catch (JSONException | RuntimeException e) {
            broken = true;
            RobotLog.ee("Dashboard", e, "Dashboard switched off for this program");
        }
    }

    /** Where the robot is driving to, or null. Drawn on the map. */
    public static synchronized void setTarget(Pose2d pose) { target = pose; }

    /** Adds a line to the "What happened" list. */
    public static synchronized void event(String text) {
        Event e = new Event();
        e.number = ++lastNumber;
        e.ms = now() - startedAt;
        e.text = text;
        events.add(e);
        if (events.size() > EVENTS_KEPT) events.removeFirst();
    }

    // ------------------------------------------------------------------ recording
    private static void addSample(long now) {
        Pose2d p = robot.pose();
        Sample before = samples.peekLast();
        Sample s = new Sample();
        s.number = ++lastNumber;
        s.ms = now - startedAt;
        s.x = p.x;
        s.y = p.y;
        s.headingDeg = p.headingDeg();
        if (before != null && s.ms > before.ms) {
            s.speed = Math.hypot(s.x - before.x, s.y - before.y) / ((s.ms - before.ms) / 1000.0);
            if (s.speed > JUMP_SPEED) {
                s.speed = 0;
                s.jumped = true;
            }
        }
        s.rpm = robot.launcher.getRpm();
        s.targetRpm = robot.launcher.getTargetRpm();
        s.loopMs = robot.loopMs();
        samples.add(s);
        if (samples.size() > SAMPLES_KEPT) samples.removeFirst();
        lastSample = now;
    }

    /** The slower, bigger readings. Only done while somebody has the page open. */
    private static void readDetails(long now) throws JSONException {
        lastDetails = now;
        if (now - lastBattery >= BATTERY_EVERY_MS) {
            volts = robot.batteryVolts();
            lastBattery = now;
        }
        Pose2d p = robot.pose();
        JSONObject d = new JSONObject();
        d.put("pose", pose(p));
        d.put("battery", number(volts));
        d.put("loopMs", number(robot.loopMs()));

        JSONObject odometry = new JSONObject();
        odometry.put("source", robot.odometry.usingPinpoint() ? "Pinpoint" : "Wheel encoders");
        odometry.put("status", robot.odometry.status());
        if (robot.odometry.pinpoint != null) {
            odometry.put("forwardPod", robot.odometry.pinpoint.forwardPodTicks());
            odometry.put("sidewaysPod", robot.odometry.pinpoint.strafePodTicks());
        }
        d.put("odometry", odometry);

        if (target != null) {
            JSONObject t = pose(target);
            t.put("distance", number(p.distanceTo(target)));
            t.put("turn", number(Math.toDegrees(Pose2d.wrap(target.heading - p.heading))));
            d.put("target", t);
        }

        d.put("wheels", new JSONArray()
                .put(wheel("Front left", robot.drive.frontLeft, robot.drive.powers[0]))
                .put(wheel("Front right", robot.drive.frontRight, robot.drive.powers[1]))
                .put(wheel("Back left", robot.drive.backLeft, robot.drive.powers[2]))
                .put(wheel("Back right", robot.drive.backRight, robot.drive.powers[3])));

        d.put("intake", new JSONObject().put("present", robot.intake.present()).put("power", number(robot.intake.power())));
        d.put("launcher", new JSONObject().put("present", robot.launcher.present())
                .put("rpm", number(robot.launcher.getRpm())).put("targetRpm", number(robot.launcher.getTargetRpm()))
                .put("ready", robot.launcher.atSpeed()).put("feeding", robot.launcher.feeding()));
        d.put("camera", new JSONObject().put("present", robot.vision.present())
                .put("mode", String.valueOf(robot.vision.getMode())).put("sees", robot.vision.sees())
                .put("answering", robot.vision.answering())
                .put("color", robot.vision.inColor())
                .put("pipeline", robot.vision.pipelineNow()));

        details = d;
    }

    private static JSONObject wheel(String name, DcMotorEx motor, double power) throws JSONException {
        return new JSONObject().put("name", name).put("power", number(power))
                .put("ticks", motor.getCurrentPosition()).put("ticksPerSecond", number(motor.getVelocity()));
    }

    // ------------------------------------------------------------------ called by the web server
    /** Everything new after number `since`. The page asks for this about 10 times a second. */
    static synchronized JSONObject read(long since) throws JSONException {
        long now = now();
        lastWatched = now;
        boolean running = robot != null && now - lastUpdate < RUNNING_FOR_MS;

        JSONObject out = new JSONObject();
        out.put("boot", BOOT);
        out.put("run", run);
        out.put("program", program);
        out.put("kind", kind);
        out.put("state", !running ? "stopped" : started() ? "running" : "init");
        out.put("remote", running && RemoteControls.isOpen());
        out.put("remoteProgram", opMode instanceof RemoteControls.Program);
        out.put("setup", setup);
        out.put("videoProblem", videoProblem);
        out.put("last", lastNumber);
        out.put("now", details);

        JSONArray newSamples = new JSONArray();
        for (Sample s : samples) {
            if (s.number <= since) continue;
            newSamples.put(new JSONArray().put(s.ms).put(number(s.x)).put(number(s.y)).put(number(s.headingDeg))
                    .put(number(s.speed)).put(number(s.rpm)).put(number(s.targetRpm)).put(number(s.loopMs))
                    .put(s.jumped ? 1 : 0));
        }
        out.put("samples", newSamples);

        JSONArray newEvents = new JSONArray();
        for (Event e : events) if (e.number > since) newEvents.put(new JSONArray().put(e.ms).put(e.text));
        out.put("events", newEvents);

        if (since <= 0) out.put("spots", new JSONObject().put("RED", spots(Alliance.RED)).put("BLUE", spots(Alliance.BLUE)));
        return out;
    }

    private static boolean started() {
        return !(opMode instanceof LinearOpMode) || ((LinearOpMode) opMode).isStarted();
    }

    /** The places from FieldPoses.java, to draw on the map. */
    private static JSONArray spots(Alliance alliance) throws JSONException {
        JSONArray out = new JSONArray();
        out.put(pose(alliance.fromRed(FieldPoses.Start.HIVE_SIDE.redPose)).put("name", "Start 1"));
        out.put(pose(alliance.fromRed(FieldPoses.Start.AUDIENCE_SIDE.redPose)).put("name", "Start 2"));
        out.put(pose(alliance.fromRed(FieldPoses.LAUNCH)).put("name", "Launch"));
        out.put(pose(alliance.fromRed(FieldPoses.POLLEN_SEARCH)).put("name", "Search"));
        out.put(pose(alliance.fromRed(FieldPoses.PARK)).put("name", "Park"));
        return out;
    }

    /** The camera's network address, or null before a program has found one. */
    static String cameraHost() { return cameraHost; }

    /** Switches the camera to a color picture and back. Only in Test 11, so it can't disturb a match program. */
    static String lookInColor(boolean on, int exposureMs) {
        Robot r;
        synchronized (Dashboard.class) {
            if (!(opMode instanceof RemoteControls.Program) || robot == null || now() - lastUpdate > RUNNING_FOR_MS) {
                return "You can only switch the picture in Test 11. Start it on the Driver Hub (INIT is enough).";
            }
            r = robot;
        }
        String problem = r.vision.lookInColor(on, exposureMs); // slow, so without holding up the robot's loop
        event(!problem.isEmpty() ? problem : on ? "Camera: color picture" : "Camera: back to normal");
        return problem;
    }

    /** Why there is no video ("" when it works), so the page can show it. */
    static void videoProblem(String problem) { videoProblem = problem; }

    // ------------------------------------------------------------------ helpers
    private static JSONObject pose(Pose2d p) throws JSONException {
        return new JSONObject().put("x", number(p.x)).put("y", number(p.y)).put("h", number(p.headingDeg()));
    }

    /** JSON has no "not a number", and two decimals are enough. */
    private static Object number(double v) {
        return Double.isNaN(v) || Double.isInfinite(v) ? JSONObject.NULL : Math.round(v * 100) / 100.0;
    }

    private static long now() { return System.nanoTime() / 1_000_000; }
}
