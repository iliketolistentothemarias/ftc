package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.brain.AutoLauncher;
import org.firstinspires.ftc.teamcode.brain.Autopilot;
import org.firstinspires.ftc.teamcode.brain.ShotPlanner;
import org.firstinspires.ftc.teamcode.config.FieldPoses;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.util.Alliance;

/**
 * Teach the auto aim how hard OUR launcher throws. The most important 10 minutes of tuning there is.
 * RED side, with the CELL near the audience up. Put the robot exactly on the start spot. Safety glasses.
 *
 *   HOLD A           aim and launch by itself (sticks drive in between)
 *   dpad up / down   shots too SHORT / too LONG: changes LAUNCH_SPEED_SHARE by 0.01
 *   X                "the other CELL is up"
 *
 * Try 4 balls at about 45, 55 and 65 in. When most go in, copy the number it shows into RobotConfig.
 * Good close by but wrong far away? Then LAUNCH_ANGLE_DEG or LAUNCH_HEIGHT_IN is not right: measure them.
 * Before you drive away from the start spot, HOLD A once and copy CAMERA_TILT_DEG too. Then set
 * CAMERA_CORRECTS_POSITION to true.
 * Always off to one side? Change AIM_TX_OFFSET_DEG (with camera), or check the start position.
 */
@TeleOp(name = "Test 12: Shot Tuning", group = "Tests")
public class Test12ShotTuning extends RobotTest {
    private Autopilot pilot;

    @Override protected String help() {
        return "RED. Put the robot on: " + FieldPoses.Start.BY_OUR_CELL.label + ". It turns and LAUNCHES while you hold A.";
    }

    @Override protected void initLoop() { robot.odometry.setPose(FieldPoses.Start.BY_OUR_CELL.redPose); }

    @Override protected void testLoop() {
        if (pilot == null) pilot = new Autopilot(robot, Alliance.RED, false, false);
        if (pad.up()) RobotConfig.LAUNCH_SPEED_SHARE -= 0.01; // less push per turn, so it spins faster
        if (pad.down()) RobotConfig.LAUNCH_SPEED_SHARE += 0.01;
        if (pad.x()) pilot.hive.flip("Test 12");
        pilot.hive.set(pilot.hive.up(), 0); // never wait for a TIP here
        pilot.spin = gamepad1.a;
        pilot.update();
        AutoLauncher launcher = pilot.launcher;

        if (gamepad1.a) {
            launcher.loaded();
            robot.drive.drive(0, 0, launcher.aimTurn());
            launcher.launch();
        } else {
            launcher.hold();
            robot.launcher.stop();
            robot.intake.set(gamepad1.right_trigger - gamepad1.left_trigger);
            driveWithSticks(0.5);
        }

        ShotPlanner.Shot shot = launcher.shot();
        telemetry.addLine("HOLD A = aim + launch   dpad up = short, down = long   X = other CELL   triggers = intake");
        telemetry.addData("LAUNCH_SPEED_SHARE", "%.2f", RobotConfig.LAUNCH_SPEED_SHARE);
        telemetry.addData("Distance to the CELL", "%.0f in", shot.range);
        telemetry.addData("Launcher speed", "%.0f rpm", shot.rpm);
        telemetry.addData("Chance", "%.0f%%  %s", shot.chance * 100, shot.advice);
        telemetry.addData("Waiting for", gamepad1.a ? launcher.waitingFor() : "you");
        telemetry.addData("CAMERA_TILT_DEG should be", Double.isNaN(pilot.cameraTilt) ? "no tags in view" : String.format("%.1f", pilot.cameraTilt));
        telemetry.addData("Balls launched", robot.launcher.launched());
        robot.addTelemetry(telemetry);
    }
}
