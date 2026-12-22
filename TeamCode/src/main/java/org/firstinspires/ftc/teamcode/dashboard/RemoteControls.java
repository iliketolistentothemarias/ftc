package org.firstinspires.ftc.teamcode.dashboard;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Pose2d;

import java.util.Map;

/**
 * The buttons on the dashboard page. The page sends ALL its buttons about 10 times a second, and
 * "Test 11: Dashboard Control" does what they say. No other program listens to them.
 *
 * SAFETY:
 *   - Moving is hold-to-run. Let go, close the page or lose the Wi-Fi and the robot stops within
 *     LOST_AFTER_MS.
 *   - After a lost connection, and when the program starts, nothing moves until the page has first
 *     sent "no buttons pressed". So the robot can never start by itself.
 *   - Only one page can be in control at a time.
 */
public final class RemoteControls {
    private RemoteControls() {}

    /** Marks the program that obeys the page. */
    public interface Program {}

    static final int LOST_AFTER_MS = 400;
    private static final int OTHERS_WAIT_MS = 2000;

    public enum Move { NONE, STICKS, DRIVE_TO, AIM_AT_HIVE, CHASE_POLLEN }

    /** What the page is asking for right now. */
    public static final class Buttons {
        public Move move = Move.NONE;
        /** For STICKS: -1..1, same signs as MecanumDrive. */
        public double forward, left, turn;
        /** For DRIVE_TO. */
        public Pose2d target = new Pose2d(0, 0, 0);
        public double maxPower;
        /** -1 = out, 0 = off, 1 = in. */
        public double intake;
        public boolean launcher, feed, lookForPollen;
        public double rpm;
        public Alliance alliance = Alliance.RED;

        boolean nothingPressed() { return move == Move.NONE && intake == 0 && !launcher && !feed; }
    }

    private static boolean open = false;
    private static boolean mustLetGo = true;
    private static Buttons buttons = new Buttons();
    private static long receivedAt = 0;
    private static String controller = "";
    private static long lastNumber = -1;
    private static Pose2d newPosition;

    // ------------------------------------------------------------------ called by Test 11
    public static synchronized void open() {
        open = true;
        mustLetGo = true;
        buttons = new Buttons();
        newPosition = null;
        controller = "";
    }

    public static synchronized void close() { open = false; }

    static synchronized boolean isOpen() { return open; }

    /** The buttons to obey in this loop. Everything is off when the page has gone quiet. */
    public static synchronized Buttons read() {
        if (now() - receivedAt > LOST_AFTER_MS && !buttons.nothingPressed()) {
            Dashboard.event("Lost the dashboard: stopped");
            mustLetGo = true;
            buttons = new Buttons();
        }
        return buttons;
    }

    /** The position typed or clicked on the page ("the robot is here"), once. Usually null. */
    public static synchronized Pose2d takeNewPosition() {
        Pose2d p = newPosition;
        newPosition = null;
        return p;
    }

    // ------------------------------------------------------------------ called by the web server
    /** Returns "ok", or what the page should tell its user. */
    static synchronized String receive(Map<String, String> sent) {
        if (!open) return "closed";
        String client = text(sent, "client", "");
        long number = (long) number(sent, "n", 0, 0, 1e15);
        if (!client.equals(controller)) {
            if (now() - receivedAt < OTHERS_WAIT_MS && !controller.isEmpty()) return "busy";
            controller = client;
            mustLetGo = true;
            lastNumber = -1;
        }
        if (number <= lastNumber) return "ok"; // arrived late: a newer one is already in use
        lastNumber = number;
        read(); // notices a gap before we fill it

        Buttons b = parse(sent);
        receivedAt = now();
        if (b.nothingPressed()) mustLetGo = false;
        buttons = mustLetGo ? new Buttons() : b;
        if (sent.containsKey("setX")) {
            newPosition = new Pose2d(number(sent, "setX", 0, -72, 72), number(sent, "setY", 0, -72, 72),
                    number(sent, "setH", 0, -360, 360));
        }
        return mustLetGo ? "let go" : "ok";
    }

    private static Buttons parse(Map<String, String> sent) {
        Buttons b = new Buttons();
        for (Move m : Move.values()) if (m.name().equals(sent.get("move"))) b.move = m;
        double power = number(sent, "power", 0.3, 0, 1);
        b.maxPower = power;
        b.forward = number(sent, "forward", 0, -1, 1) * power;
        b.left = number(sent, "left", 0, -1, 1) * power;
        b.turn = number(sent, "turn", 0, -1, 1) * power;
        double edge = 72 - RobotConfig.ROBOT_LENGTH_IN / 2; // keep the robot off the walls
        b.target = new Pose2d(number(sent, "x", 0, -edge, edge), number(sent, "y", 0, -edge, edge),
                number(sent, "h", 0, -360, 360));
        b.intake = number(sent, "intake", 0, -1, 1);
        b.launcher = "1".equals(sent.get("launcher"));
        b.feed = "1".equals(sent.get("feed"));
        b.rpm = number(sent, "rpm", RobotConfig.LAUNCH_RPM, 0, RobotConfig.LAUNCH_MAX_RPM);
        b.lookForPollen = "1".equals(sent.get("pollen"));
        b.alliance = "BLUE".equals(sent.get("alliance")) ? Alliance.BLUE : Alliance.RED;
        return b;
    }

    private static String text(Map<String, String> sent, String name, String otherwise) {
        String v = sent.get(name);
        return v == null ? otherwise : v;
    }

    /** Never trust a number from the network: anything odd becomes `otherwise`, and it stays in range. */
    private static double number(Map<String, String> sent, String name, double otherwise, double min, double max) {
        double v;
        try {
            v = Double.parseDouble(text(sent, name, ""));
        } catch (NumberFormatException e) {
            return otherwise;
        }
        return Double.isNaN(v) ? otherwise : Math.max(min, Math.min(max, v));
    }

    private static long now() { return System.nanoTime() / 1_000_000; }
}
