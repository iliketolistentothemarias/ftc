package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.auto.AutoActions;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Pose2d;

/**
 * Does the robot drive itself accurately? Needs 5 ft of clear floor in front and to the left.
 * Mark the floor under the robot with tape first. Every move ends back at the tape.
 *
 *   A = 48 in forward and back      B = 48 in left and back
 *   X = turn 90 left and back       Y = 36 in square
 *   HOLD left bumper = stop
 *
 * Shakes around the target? Lower MOVE_KP / TURN_KP in RobotConfig. Stops short? Raise MOVE_MIN_POWER.
 * The screen says 0 but the robot is not on the tape? The odometry is off: go back to Test 03.
 */
@TeleOp(name = "Test 04: Auto Driving", group = "Tests")
public class Test04AutoDriving extends RobotTest {
    private static final double POWER = 0.5;
    private static final double TIMEOUT_S = 6;

    private AutoActions auto;
    private String result = "Press a button";

    @Override protected String help() {
        return "THE ROBOT DRIVES BY ITSELF. Clear 5 ft in front and to the left.";
    }

    @Override protected void testLoop() {
        if (auto == null) {
            auto = new AutoActions(this, robot, Alliance.RED);
            auto.cancelWhen(() -> gamepad1.left_bumper);
        }
        if (pad.a()) path(new Pose2d(48, 0, 0));
        else if (pad.b()) path(new Pose2d(0, 48, 0));
        else if (pad.x()) path(new Pose2d(0, 0, 90));
        else if (pad.y()) path(new Pose2d(36, 0, 0), new Pose2d(36, 36, 0), new Pose2d(0, 36, 0));

        telemetry.addLine("A = forward  B = left  X = turn  Y = square  (HOLD LB = stop)");
        telemetry.addLine(result);
        robot.addTelemetry(telemetry);
    }

    /** Visit each point (measured from where the robot is now), then come back. */
    private void path(Pose2d... points) {
        Pose2d home = new Pose2d(0, 0, 0);
        robot.odometry.setPose(home);
        auto.startClock();
        boolean ok = true;
        for (int i = 0; i < points.length && ok; i++) {
            ok = auto.driveTo("point " + (i + 1), points[i], POWER, TIMEOUT_S) == AutoActions.Result.DONE;
        }
        if (ok) ok = auto.driveTo("home", home, POWER, TIMEOUT_S) == AutoActions.Result.DONE;
        robot.drive.stop();
        result = String.format("%s in %.1f s. Ended at %s, should be (0, 0, 0)",
                ok ? "Finished" : "Did not finish (" + auto.lastResult() + ")", auto.seconds(), robot.pose());
    }
}
