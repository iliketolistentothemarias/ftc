package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.FieldPoses;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.opmodes.AutoBlue;
import org.firstinspires.ftc.teamcode.opmodes.AutoRed;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Pose2d;

import java.util.function.Consumer;

/** Plays one full 30-second AUTO on the pretend field, as fast as the computer can, and keeps score. */
class AutoMatch {
    final SimRobot robot;
    final SimDriverStation station;
    final String name;
    int points;
    boolean parked;
    Pose2d end;

    AutoMatch(Alliance alliance, int start, boolean pinpoint, boolean camera, long seed, Consumer<SimRobot> setUp) throws Exception {
        name = alliance + " start " + (start + 1) + " #" + seed;
        robot = new SimRobot(alliance, alliance.fromRed(FieldPoses.Start.values()[start].redPose)).imperfect(seed);
        setUp.accept(robot);
        station = new SimDriverStation(alliance == Alliance.RED ? new AutoRed() : new AutoBlue(),
                robot.hardware(pinpoint, camera, true), true, seed);
        station.clock = () -> String.format("%.1f  ", robot.seconds);
        station.init(0.5);
        for (int i = 0; i < start; i++) {
            station.opMode.gamepad1.dpad_up = true;
            station.run(0.1);
            station.opMode.gamepad1.dpad_up = false;
            station.run(0.1);
        }
        robot.seconds = 0;
    }

    /** START, 30 seconds, STOP. */
    AutoMatch play() throws ReflectiveOperationException {
        station.start();
        station.run(RobotConfig.AUTO_SECONDS);
        end = robot.truth();
        events = whatHappened();
        station.stop();
        double ourX = robot.alliance == Alliance.RED ? -end.x : end.x, ourY = robot.alliance == Alliance.RED ? end.y : -end.y;
        parked = ourX + 9 > 61 && ourY + 9 > 24 && ourY - 9 < 48;
        points = 3 + 20 * robot.tips + (parked ? 5 : 0);
        return this;
    }

    String result() {
        return String.format("%-16s %3d points, %d TIPS at %s, launched %d (%d in), parked %s, center line %.1f, most on board %d, frame %d, tipping %d",
                name, points, robot.tips, times(), robot.launches.size(), robot.shotsIn, parked ? "yes" : "NO " + end,
                robot.closestToCenterLine, robot.mostOnBoard, robot.frameHits, robot.shotsWhileTipping);
    }

    private String events = "";

    /** The dashboard's "What happened" list. */
    private static String whatHappened() throws ReflectiveOperationException {
        java.lang.reflect.Field f = Class.forName("org.firstinspires.ftc.teamcode.dashboard.Dashboard").getDeclaredField("events");
        f.setAccessible(true);
        StringBuilder all = new StringBuilder();
        for (Object e : new java.util.ArrayList<>((java.util.Collection<?>) f.get(null))) {
            java.lang.reflect.Field text = e.getClass().getDeclaredField("text");
            text.setAccessible(true);
            all.append(text.get(e)).append(" | ");
        }
        return all.substring(all.lastIndexOf("Program: ")).replaceAll("Plan:[^|]*\\| ", "");
    }

    private String times() {
        StringBuilder s = new StringBuilder("[");
        for (double t : robot.tipTimes) s.append(String.format(s.length() > 1 ? ", %.1f" : "%.1f", t));
        return s + "] s";
    }

    void details() {
        System.out.println("     " + String.join("\n     ", station.notes));
        System.out.println("     driven " + Math.round(robot.travelled) + " in, balls still in FLOWERS " + robot.flowers[0][3] + " " + robot.flowers[1][3]);
        System.out.println("     " + events);
        for (String l : robot.launches) System.out.println("     " + l);
    }

    boolean tooMany() { return robot.mostOnBoard > RobotConfig.MAX_CONTROLLED; }

    /** What must be true in every match, however unlucky. */
    void checkRules() {
        if (!parked || robot.shotsWhileTipping > 0 || robot.mostOnBoard > 4 || robot.frameHits > 0 || robot.tips < 2) details();
        boolean lateTip = !robot.tipTimes.isEmpty() && robot.tipTimes.get(robot.tipTimes.size() - 1) > 24;
        assertTrue(name + " must PARK (or get a TIP instead), ended at " + end, parked || lateTip);
        assertTrue(name + " G402: stay on our side, was " + robot.closestToCenterLine, robot.closestToCenterLine > 12.8);
        // Without a ball sensor it can't feel a stray ball: the tests count how often that happens.
        if (robot.ballSensor) assertTrue(name + " G407: never more than 4 balls", !tooMany());
        assertEquals(name + " G417: never launch while the HIVE is tipping", 0, robot.shotsWhileTipping);
        assertEquals(name + " never hit the HIVE frame", 0, robot.frameHits);
        assertFalse(name + " everything is off after STOP", robot.anythingRunning());
    }
}
