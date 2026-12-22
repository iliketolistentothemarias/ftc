package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.control.Assist;
import org.firstinspires.ftc.teamcode.control.PoseController;
import org.firstinspires.ftc.teamcode.dashboard.Dashboard;
import org.firstinspires.ftc.teamcode.dashboard.RemoteControls;
import org.firstinspires.ftc.teamcode.util.Pose2d;
import org.firstinspires.ftc.teamcode.vision.PollenTracker;
import org.firstinspires.ftc.teamcode.vision.Vision;

/**
 * Run the robot from the dashboard page on a laptop: http://192.168.43.1:8080/dashboard
 * This is the only program that listens to the page's buttons. For practice only, never in a match.
 *
 * Somebody must hold the Driver Hub, ready to press STOP. Touching the sticks on gamepad 1 takes
 * over the driving at once.
 */
@TeleOp(name = "Test 11: Dashboard Control", group = "Tests")
public class Test11DashboardControl extends RobotTest implements RemoteControls.Program {
    private static final double STICK_DEADBAND = 0.08;

    private boolean opened = false;
    private String doing = "";

    @Override protected String help() {
        return "THE LAPTOP CAN MOVE THE ROBOT. Clear the space, keep a finger on STOP.\n"
                + "On the laptop: 192.168.43.1:8080/dashboard";
    }

    @Override protected void testLoop() {
        if (!opened) {
            RemoteControls.open();
            opened = true;
        }
        Pose2d position = RemoteControls.takeNewPosition();
        if (position != null) {
            robot.odometry.setPose(position);
            Dashboard.event("Position set to " + position);
        }

        RemoteControls.Buttons page = RemoteControls.read();
        PollenTracker.Target pollen = null;
        Vision.HiveTarget hive = null;
        boolean wantPollen = page.move == RemoteControls.Move.CHASE_POLLEN
                || (page.lookForPollen && page.move != RemoteControls.Move.AIM_AT_HIVE);
        if (wantPollen) pollen = robot.vision.updatePollen();
        else hive = robot.vision.updateHive(page.alliance);

        drive(page, pollen, hive);
        runMechanisms(page);

        telemetry.addData("Dashboard", doing);
        robot.addTelemetry(telemetry);
    }

    @Override protected void onStop() {
        RemoteControls.close();
    }

    private void drive(RemoteControls.Buttons page, PollenTracker.Target pollen, Vision.HiveTarget hive) {
        Dashboard.setTarget(page.move == RemoteControls.Move.DRIVE_TO ? page.target : null);
        if (touchingSticks()) {
            doing = "gamepad is driving";
            driveWithSticks(0.5);
            return;
        }
        doing = page.move.toString();
        switch (page.move) {
            case STICKS:
                robot.drive.drive(page.forward, page.left, page.turn);
                break;
            case DRIVE_TO:
                PoseController.driveTo(robot.drive, robot.pose(), page.target, page.maxPower);
                break;
            case AIM_AT_HIVE:
                Assist.Command aim = Assist.aimAtHive(hive);
                robot.drive.drive(0, 0, aim == null ? 0 : aim.turn);
                break;
            case CHASE_POLLEN:
                Assist.Command chase = Assist.chasePollen(pollen);
                if (chase == null) robot.drive.stop();
                else if (chase.arrived) robot.drive.drive(RobotConfig.PICKUP_POWER, 0, 0);
                else robot.drive.drive(chase.forward, 0, chase.turn);
                break;
            default:
                robot.drive.stop();
        }
    }

    private void runMechanisms(RemoteControls.Buttons page) {
        if (page.launcher) robot.launcher.setRpm(page.rpm);
        else robot.launcher.stop();

        if (page.launcher && page.feed && robot.launcher.atSpeed()) {
            robot.launcher.feedOn();
            robot.intake.transfer();
            return;
        }
        robot.launcher.feedOff();
        if (page.intake > 0 || page.move == RemoteControls.Move.CHASE_POLLEN) robot.intake.in();
        else if (page.intake < 0) robot.intake.out();
        else robot.intake.stop();
    }

    private boolean touchingSticks() {
        return Math.abs(gamepad1.left_stick_x) > STICK_DEADBAND || Math.abs(gamepad1.left_stick_y) > STICK_DEADBAND
                || Math.abs(gamepad1.right_stick_x) > STICK_DEADBAND;
    }
}
