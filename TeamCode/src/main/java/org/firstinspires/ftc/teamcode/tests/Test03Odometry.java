package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.config.FieldPoses;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.control.PodCalibrator;
import org.firstinspires.ftc.teamcode.util.Pose2d;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Does the robot know where it is? Robot on the floor. Do these in order:
 *
 *   1. DIRECTIONS. Push it forward: x must go UP. Push it left: y must go UP. Turn it left: heading UP.
 *      Wrong? Flip REVERSE_FORWARD_POD / REVERSE_STRAFE_POD in RobotConfig.
 *   2. POD POSITIONS. Clear space around the robot and press X. It spins slowly 5 times and shows
 *      the two numbers to copy into RobotConfig. (B stops it.)
 *   3. DISTANCE. Push it 48 in along a tape measure. It should read about 48.
 *   4. FIELD POSITIONS. In INIT, pick a start with the dpad and put the robot exactly there (RED side).
 *      Drive to the FLOWER, the GARDEN and PARK, press A and compare with FieldPoses.java.
 *
 * Drive with the sticks. Y = back to the start position. Recorded spots are also in the robot log.
 */
@TeleOp(name = "Test 03: Odometry", group = "Tests")
public class Test03Odometry extends RobotTest {
    private static final double SPIN_TURNS = 5;
    private static final double SPIN_POWER = 0.25;

    private FieldPoses.Start start = FieldPoses.Start.BY_OUR_CELL;
    private PodCalibrator spin;   // not null while spinning
    private String podResult = "";
    private final List<String> recorded = new ArrayList<>();

    @Override protected String help() {
        return "Put the robot at this start spot (RED side), then press START.";
    }

    @Override protected void initLoop() {
        FieldPoses.Start[] all = FieldPoses.Start.values();
        if (pad.up() || pad.down()) start = all[(start.ordinal() + 1) % all.length];
        robot.odometry.setPose(start.redPose);
        telemetry.addData("Start (dpad)", start.label);
    }

    @Override protected void testLoop() {
        if (spin != null) keepSpinning();
        else driveAndRecord();

        telemetry.addData("Position (x, y, heading)", robot.pose());
        telemetry.addData("Odometry", robot.odometry.status());
        if (robot.odometry.pinpoint != null) {
            telemetry.addData("Pod ticks forward / sideways", "%d / %d",
                    robot.odometry.pinpoint.forwardPodTicks(), robot.odometry.pinpoint.strafePodTicks());
        }
        telemetry.addLine("A = record   X = measure pods (spins!)   B = stop   Y = back to start");
        if (!podResult.isEmpty()) telemetry.addLine(podResult);
        for (int i = 0; i < recorded.size(); i++) telemetry.addLine("#" + (i + 1) + "  " + recorded.get(i));
    }

    private void driveAndRecord() {
        driveWithSticks(0.5);
        if (pad.a()) {
            Pose2d p = robot.pose();
            String line = String.format(Locale.US, "new Pose2d(%.1f, %.1f, %.0f)", p.x, p.y, p.headingDeg());
            recorded.add(line);
            RobotLog.ii("Waypoint", "#%d %s", recorded.size(), line);
        }
        if (pad.y()) robot.odometry.setPose(start.redPose);
        if (pad.x()) {
            if (robot.odometry.usingPinpoint()) {
                spin = new PodCalibrator(RobotConfig.FORWARD_POD_LEFT_IN, RobotConfig.STRAFE_POD_FORWARD_IN, robot.pose());
                podResult = "";
            } else {
                podResult = "The Pinpoint is not working, so there are no pods to measure.";
            }
        }
    }

    private void keepSpinning() {
        spin.add(robot.pose());
        telemetry.addData("Spinning", "%.1f of %.0f turns", spin.turns(), SPIN_TURNS);
        boolean finished = spin.turns() >= SPIN_TURNS;
        if (!finished && !pad.b()) {
            robot.drive.drive(0, 0, SPIN_POWER);
            return;
        }
        robot.drive.stop();
        if (finished) {
            podResult = String.format(Locale.US, "Copy into RobotConfig:\nFORWARD_POD_LEFT_IN = %.2f\nSTRAFE_POD_FORWARD_IN = %.2f",
                    spin.forwardPodLeft(), spin.strafePodForward());
            RobotLog.ii("Pods", podResult);
        }
        spin = null;
    }
}
