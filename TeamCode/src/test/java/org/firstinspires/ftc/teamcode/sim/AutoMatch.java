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

/** Plays one full 30-second AUTO and checks the things that must be true in every match. */
class AutoMatch {
    final SimRobot robot;
    final SimDriverStation station;
    private final Alliance alliance;

    AutoMatch(Alliance alliance, FieldPoses.Start start, boolean pinpoint, boolean camera) throws Exception {
        this.alliance = alliance;
        robot = new SimRobot(alliance, alliance.fromRed(start.redPose));
        station = new SimDriverStation(alliance == Alliance.RED ? new AutoRed() : new AutoBlue(),
                robot.hardware(pinpoint, camera, true));
        station.init(1.5);
        if (start == FieldPoses.Start.AUDIENCE_SIDE) pressDpadUp();
    }

    private void pressDpadUp() {
        station.opMode.gamepad1.dpad_up = true;
        station.run(0.1);
        station.opMode.gamepad1.dpad_up = false;
        station.run(0.1);
    }

    void play(double seconds) { station.run(seconds); }

    /** @param parkTolerance how far off (inches) the robot may REALLY be when it says it has parked */
    void finish(String name, double parkTolerance) {
        Pose2d end = robot.truth();
        station.stop();
        System.out.println("---- " + name);
        System.out.println("  " + String.join(" | ", station.notes));
        for (String l : robot.launches) System.out.println("  " + l);
        System.out.println(String.format("  parked at %s, closest to center line %.1f in, most balls on board %d, launched %d",
                end, robot.closestToCenterLine, robot.mostOnBoard, robot.launches.size()));

        Pose2d park = alliance.fromRed(FieldPoses.PARK);
        assertEquals("parked in the right place", 0, end.distanceTo(park), parkTolerance);
        assertTrue("launched the 4 pre-loads", robot.launches.size() >= 4);
        assertTrue("launched toward the HIVE: " + robot.worstLaunchErrorDeg, robot.worstLaunchErrorDeg < 6);
        assertTrue("G402: stayed on our side", robot.closestToCenterLine > 12.8);
        assertTrue("G407: never more than 4 balls", robot.mostOnBoard <= RobotConfig.MAX_CONTROLLED);
        assertFalse("everything is off after STOP", robot.anythingRunning());
    }
}
