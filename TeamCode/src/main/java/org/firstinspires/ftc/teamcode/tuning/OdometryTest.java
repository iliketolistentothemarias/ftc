package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.config.FieldPoses;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.util.Buttons;
import org.firstinspires.ftc.teamcode.util.Pose2d;

import java.util.ArrayList;
import java.util.List;

/**
 * STEP 2 of setup: check the tick odometry, then record AUTO waypoints.
 *
 * Checks (do them in order, robot on the floor):
 *   1. Push the robot forward 48 in along a tape measure: x should go up ~48 (when facing +x).
 *      Off? fix wheel diameter / ticks-per-rev in RobotConfig.
 *   2. Push it sideways 48 in: the sideways number should be ~48. Off? fix STRAFE_MULTIPLIER
 *      (drive encoders) or the perp wheel settings.
 *   3. Spin it 10 full turns by hand and stop where it started: heading should read ~0°.
 *      (THREE_DEAD_WHEELS only: bigger than 0 -> raise TRACK_WIDTH_IN a little; smaller -> lower it.)
 *      Then x/y should be back near 0. Far off? fix PERP_FORWARD_OFFSET_IN.
 *
 * Waypoint recorder (for FieldPoses.java):
 *   INIT: dpad up/down picks the start position. Put the robot exactly there (RED alliance).
 *   Drive with the sticks; press A to record the current pose. Records stay on screen
 *   and go to the robot log (logcat tag "Waypoint").
 */
@TeleOp(name = "Test: Odometry + Waypoints", group = "Setup")
public class OdometryTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        Robot robot = new Robot(hardwareMap);
        Buttons pad = new Buttons(gamepad1);
        FieldPoses.Start start = FieldPoses.Start.HIVE_SIDE;

        while (opModeInInit()) {
            pad.update();
            FieldPoses.Start[] all = FieldPoses.Start.values();
            if (pad.up() || pad.down()) start = all[(start.ordinal() + 1) % all.length];
            robot.update();
            robot.odometry.setPose(start.redPose);
            telemetry.addData("Mode", RobotConfig.ODOMETRY_MODE);
            telemetry.addData("Start (dpad)", start.label + " " + start.redPose);
            telemetry.addLine("Set the robot at this start on the RED side, then press START.");
            telemetry.update();
        }

        List<String> recorded = new ArrayList<>();
        while (opModeIsActive()) {
            robot.update();
            pad.update();
            robot.drive.drive(-gamepad1.left_stick_y * 0.5, -gamepad1.left_stick_x * 0.5,
                    -gamepad1.right_stick_x * 0.4);

            Pose2d p = robot.pose();
            if (pad.a()) {
                String line = String.format("new Pose2d(%.1f, %.1f, %.0f)", p.x, p.y, p.headingDeg());
                recorded.add(line);
                RobotLog.ii("Waypoint", "#%d %s", recorded.size(), line);
            }
            if (pad.b()) robot.odometry.setPose(start.redPose);

            telemetry.addData("Pose (x, y, heading)", p);
            telemetry.addData("Dead wheel ticks L / R / Perp", "%d / %d / %d",
                    robot.odometry.leftTicks(), robot.odometry.rightTicks(), robot.odometry.perpTicks());
            telemetry.addData("Drive ticks FL FR BL BR", "%d %d %d %d",
                    robot.drive.frontLeft.getCurrentPosition(), robot.drive.frontRight.getCurrentPosition(),
                    robot.drive.backLeft.getCurrentPosition(), robot.drive.backRight.getCurrentPosition());
            telemetry.addLine("A = record waypoint   B = reset to start");
            for (int i = 0; i < recorded.size(); i++) telemetry.addLine("#" + (i + 1) + "  " + recorded.get(i));
            telemetry.update();
        }
        robot.stopAll();
    }
}
