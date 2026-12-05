package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.control.Assist;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Buttons;
import org.firstinspires.ftc.teamcode.util.Pose2d;
import org.firstinspires.ftc.teamcode.util.PoseStorage;
import org.firstinspires.ftc.teamcode.vision.PollenTracker;
import org.firstinspires.ftc.teamcode.vision.Vision;

/**
 * BIOBUZZ TELEOP (2:00).
 *
 * GAMEPAD 1 - DRIVER
 *   left stick            drive (field-centric: up = away from you)
 *   right stick x         turn
 *   left trigger          slow mode
 *   HOLD right bumper     POLLEN ASSIST: camera steers to the best pile, intake runs.
 *                         Touch a stick to take over.
 *   HOLD left bumper      HIVE AIM: camera turns the robot to the upward CELL (you still strafe)
 *   back / share          re-zero heading (point the robot straight away from you first)
 *   Y                     toggle field-centric / robot-centric
 *
 * GAMEPAD 2 - OPERATOR
 *   right trigger         intake in       left trigger   spit out
 *   A                     flywheel on/off
 *   HOLD right bumper     launch (feeds only while the flywheel is at speed)
 *   dpad up / down        launch speed +/- 100 rpm
 *
 * Rumble: 1:00 left (FLOWER scoring + NECTAR into FLOWERS opens) and 0:20 left (go PARK).
 */
public abstract class BioBuzzTeleOp extends LinearOpMode {

    protected abstract Alliance alliance();

    @Override
    public void runOpMode() {
        Alliance alliance = alliance();
        Robot robot = new Robot(hardwareMap);
        Buttons p1 = new Buttons(gamepad1);
        Buttons p2 = new Buttons(gamepad2);

        // Continue from where AUTO left us, otherwise assume the robot faces away from the drivers.
        Pose2d saved = PoseStorage.recent(alliance);
        robot.odometry.setPose(saved != null ? saved
                : Pose2d.ofRadians(0, 0, alliance.driverForwardHeading()));

        telemetry.addLine("BIOBUZZ TELEOP - " + alliance);
        telemetry.addData("Start pose", saved != null ? "from AUTO " + saved : "not from AUTO (heading = facing away from you)");
        telemetry.update();
        waitForStart();

        ElapsedTime match = new ElapsedTime();
        boolean fieldCentric = true;
        boolean flywheelOn = false;
        double launchRpm = RobotConfig.LAUNCH_RPM;
        boolean rumbled60 = false, rumbled20 = false;

        while (opModeIsActive()) {
            robot.update();
            p1.update();
            p2.update();
            Pose2d pose = robot.pose();
            double left = 120.0 - match.seconds();

            // ---------------------------------------------------- endgame cues
            if (!rumbled60 && left <= 60) { gamepad1.rumbleBlips(2); gamepad2.rumbleBlips(2); rumbled60 = true; }
            if (!rumbled20 && left <= 20) { gamepad1.rumble(800); gamepad2.rumble(800); rumbled20 = true; }

            // ---------------------------------------------------- driver
            if (p1.back()) {
                robot.odometry.setPose(pose.withHeading(alliance.driverForwardHeading()));
                pose = robot.pose();
            }
            if (p1.y()) fieldCentric = !fieldCentric;

            double scale = gamepad1.left_trigger > 0.3 ? 0.35 : 1.0;
            double stickF = -gamepad1.left_stick_y * scale;   // stick up = forward
            double stickL = -gamepad1.left_stick_x * scale;   // stick left = left
            double turn = -gamepad1.right_stick_x * scale;    // stick right = clockwise
            boolean sticks = Math.abs(gamepad1.left_stick_x) > 0.08 || Math.abs(gamepad1.left_stick_y) > 0.08
                    || Math.abs(gamepad1.right_stick_x) > 0.08;

            String driveMode;
            boolean assistIntake = false;
            if (gamepad1.right_bumper && !sticks) {
                // POLLEN ASSIST
                PollenTracker.Target target = robot.vision.updatePollen();
                Assist.Command cmd = Assist.chasePollen(target);
                assistIntake = true;
                if (cmd == null) {
                    robot.drive.stop();
                    driveMode = "POLLEN: none in view";
                } else if (cmd.arrived) {
                    robot.drive.drive(0.2, 0, 0); // roll onto it
                    driveMode = "POLLEN: grabbing";
                } else {
                    robot.drive.drive(cmd.forward, 0, cmd.turn);
                    driveMode = "POLLEN: chasing " + target.count + " ball(s)";
                }
            } else {
                if (gamepad1.left_bumper) {
                    // HIVE AIM replaces the turn stick
                    Assist.Command aim = Assist.aimAtHive(robot.vision.updateHive(alliance));
                    if (aim != null) {
                        turn = aim.turn;
                        driveMode = aim.arrived ? "AIM: LOCKED" : "AIM: turning";
                        if (aim.arrived) gamepad1.rumble(100);
                    } else {
                        driveMode = "AIM: no tags";
                    }
                } else {
                    driveMode = fieldCentric ? "field-centric" : "robot-centric";
                }
                if (fieldCentric) {
                    // Rotate stick from the driver's view into field coordinates.
                    double d = alliance.driverForwardHeading();
                    double vx = stickF * Math.cos(d) - stickL * Math.sin(d);
                    double vy = stickF * Math.sin(d) + stickL * Math.cos(d);
                    robot.drive.driveField(vx, vy, turn, pose.heading);
                } else {
                    robot.drive.drive(stickF, stickL, turn);
                }
            }

            // ---------------------------------------------------- operator
            if (p2.a()) flywheelOn = !flywheelOn;
            if (p2.up()) launchRpm += 100;
            if (p2.down()) launchRpm = Math.max(0, launchRpm - 100);
            if (flywheelOn || gamepad2.right_bumper) robot.launcher.setRpm(launchRpm);
            else robot.launcher.stop();

            boolean launching = gamepad2.right_bumper;
            if (launching && robot.launcher.atSpeed()) {
                robot.launcher.openGate();
                robot.intake.transfer();
            } else {
                robot.launcher.closeGate();
                if (gamepad2.left_trigger > 0.3) robot.intake.out();
                else if (gamepad2.right_trigger > 0.3 || assistIntake) robot.intake.in();
                else robot.intake.stop();
            }

            // ---------------------------------------------------- telemetry
            telemetry.addData("Time left", "%.0f s", left);
            telemetry.addData("Drive", driveMode);
            telemetry.addData("Launch rpm (dpad)", "%.0f", launchRpm);
            telemetry.addData("Camera", robot.vision.present() ? robot.vision.getMode() : "NOT FOUND");
            robot.addTelemetry(telemetry);
            telemetry.update();
        }

        robot.stopAll();
        robot.vision.stop();
    }
}
