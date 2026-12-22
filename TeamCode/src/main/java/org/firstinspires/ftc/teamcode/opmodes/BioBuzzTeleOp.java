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

/**
 * BIOBUZZ TELEOP (2:00).
 *
 * GAMEPAD 1 - DRIVER
 *   left stick            drive          right stick x    turn
 *   right trigger         intake in      left trigger     intake out
 *   HOLD right bumper     slow mode      (all of the above is the same as our first test program)
 *   HOLD A                POLLEN ASSIST: camera steers to the best pile, intake runs.
 *                         Touch a stick to take over.
 *   HOLD left bumper      HIVE AIM: camera turns the robot to the upward CELL (you still strafe)
 *   Y                     switch robot-centric / field-centric (up = away from you)
 *   back / share          re-zero heading (point the robot straight away from you first)
 *
 * GAMEPAD 2 - OPERATOR
 *   right trigger         intake in      left trigger     intake out
 *   A                     launcher on/off
 *   HOLD right bumper     launch (feeds only while the launcher is at speed)
 *   dpad up / down        launch speed +/- 100 rpm
 *
 * Rumble: 1:00 left (FLOWER scoring + NECTAR into FLOWERS opens) and 0:20 left (go PARK).
 */
public abstract class BioBuzzTeleOp extends LinearOpMode {

    protected abstract Alliance alliance();

    private static final double TELEOP_SECONDS = 120;
    private static final double STICK_DEADBAND = 0.08;
    private static final double SLOW_MODE = 0.4;
    /** Mecanum wheels are weaker sideways, so push a bit harder. */
    private static final double STRAFE_BOOST = 1.1;

    private Robot robot;
    private Buttons driver, operator;

    private boolean fieldCentric = false;
    private boolean launcherOn = false;
    private double launchRpm = RobotConfig.LAUNCH_RPM;
    private boolean pollenAssist = false;   // the driver is holding the pollen assist button
    private boolean wasLinedUp = false;
    private boolean rumbledAt60 = false, rumbledAt20 = false;
    private String driveMode = "";

    @Override
    public void runOpMode() {
        robot = new Robot(hardwareMap);
        driver = new Buttons(gamepad1);
        operator = new Buttons(gamepad2);
        setStartingPosition();
        waitForStart();

        ElapsedTime match = new ElapsedTime();
        while (opModeIsActive()) {
            robot.update();
            driver.update();
            operator.update();
            double secondsLeft = TELEOP_SECONDS - match.seconds();

            rumbleReminders(secondsLeft);
            driverControls();
            operatorControls();
            showTelemetry(secondsLeft);
        }
        robot.stopAll();
        robot.vision.stop();
    }

    /** Continue from where AUTO left us, otherwise assume the robot faces away from the drivers. */
    private void setStartingPosition() {
        Pose2d fromAuto = PoseStorage.recent(alliance());
        robot.odometry.setPose(fromAuto != null ? fromAuto
                : Pose2d.ofRadians(0, 0, alliance().driverForwardHeading()));
        telemetry.addLine("BIOBUZZ TELEOP - " + alliance());
        telemetry.addData("Position", fromAuto != null ? "from AUTO " + fromAuto
                : "not from AUTO: point the robot straight away from you");
        robot.addTelemetry(telemetry);
        telemetry.update();
    }

    // ------------------------------------------------------------------ driver (gamepad 1)
    private void driverControls() {
        if (driver.back()) {
            robot.odometry.setPose(robot.pose().withHeading(alliance().driverForwardHeading()));
        }
        if (driver.y()) fieldCentric = !fieldCentric;

        double scale = gamepad1.right_bumper ? SLOW_MODE : 1.0;
        double forward = -gamepad1.left_stick_y * scale;  // stick up = forward
        double left = -gamepad1.left_stick_x * STRAFE_BOOST * scale; // stick left = left
        double turn = -gamepad1.right_stick_x * scale;    // stick right = clockwise

        pollenAssist = gamepad1.a && !touchingSticks();
        if (pollenAssist) {
            chasePollen();
            return;
        }
        driveMode = fieldCentric ? "field-centric" : "robot-centric";
        if (gamepad1.left_bumper) turn = turnTowardHive(turn);
        else wasLinedUp = false;

        if (fieldCentric) driveFromDriversView(forward, left, turn);
        else robot.drive.drive(forward, left, turn);
    }

    private boolean touchingSticks() {
        return Math.abs(gamepad1.left_stick_x) > STICK_DEADBAND
                || Math.abs(gamepad1.left_stick_y) > STICK_DEADBAND
                || Math.abs(gamepad1.right_stick_x) > STICK_DEADBAND;
    }

    private void chasePollen() {
        PollenTracker.Target target = robot.vision.updatePollen();
        Assist.Command chase = Assist.chasePollen(target);
        if (chase == null) {
            robot.drive.stop();
            driveMode = "POLLEN: none in view";
        } else if (chase.arrived) {
            robot.drive.drive(RobotConfig.PICKUP_POWER, 0, 0); // roll onto it
            driveMode = "POLLEN: grabbing";
        } else {
            robot.drive.drive(chase.forward, 0, chase.turn);
            driveMode = "POLLEN: chasing " + target.count + " ball(s)";
        }
    }

    /** Returns the turn power that points us at the upward CELL, or the driver's own if no tags are in view. */
    private double turnTowardHive(double driversTurn) {
        Assist.Command aim = Assist.aimAtHive(robot.vision.updateHive(alliance()));
        if (aim == null) {
            driveMode = "AIM: no tags in view";
            wasLinedUp = false;
            return driversTurn;
        }
        if (aim.arrived && !wasLinedUp) gamepad1.rumble(100); // one short buzz
        wasLinedUp = aim.arrived;
        driveMode = aim.arrived ? "AIM: LINED UP" : "AIM: turning";
        return aim.turn;
    }

    /** "Up" on the stick is away from the drivers, whichever way the robot faces. */
    private void driveFromDriversView(double forward, double left, double turn) {
        double away = alliance().driverForwardHeading();
        double fieldX = forward * Math.cos(away) - left * Math.sin(away);
        double fieldY = forward * Math.sin(away) + left * Math.cos(away);
        robot.drive.driveField(fieldX, fieldY, turn, robot.pose().heading);
    }

    // ------------------------------------------------------------------ intake and launcher
    private void operatorControls() {
        if (operator.a()) launcherOn = !launcherOn;
        if (operator.up()) launchRpm += 100;
        if (operator.down()) launchRpm = Math.max(0, launchRpm - 100);

        boolean launching = gamepad2.right_bumper;
        if (launcherOn || launching) robot.launcher.setRpm(launchRpm);
        else robot.launcher.stop();

        if (launching && robot.launcher.atSpeed()) {
            robot.launcher.feedOn();
            robot.intake.transfer();
            return;
        }
        robot.launcher.feedOff();
        // Either gamepad can run the intake. The harder you squeeze, the faster it goes.
        double in = Math.max(gamepad1.right_trigger, gamepad2.right_trigger);
        double out = Math.max(gamepad1.left_trigger, gamepad2.left_trigger);
        if (pollenAssist) robot.intake.in();
        else robot.intake.set(in - out);
    }

    // ------------------------------------------------------------------ driver feedback
    private void rumbleReminders(double secondsLeft) {
        if (!rumbledAt60 && secondsLeft <= 60) {
            gamepad1.rumbleBlips(2);
            gamepad2.rumbleBlips(2);
            rumbledAt60 = true;
        }
        if (!rumbledAt20 && secondsLeft <= 20) {
            gamepad1.rumble(800);
            gamepad2.rumble(800);
            rumbledAt20 = true;
        }
    }

    private void showTelemetry(double secondsLeft) {
        telemetry.addData("Time left", "%.0f s", secondsLeft);
        telemetry.addData("Drive", driveMode);
        telemetry.addData("Launch rpm (dpad)", "%.0f", launchRpm);
        telemetry.addData("Camera", robot.vision.present() ? robot.vision.getMode() : "NOT FOUND");
        robot.addTelemetry(telemetry);
        telemetry.update();
    }
}
