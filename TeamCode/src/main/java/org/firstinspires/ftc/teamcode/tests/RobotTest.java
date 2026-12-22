package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.util.Buttons;

/**
 * Shared start and end for the tests that use the whole robot. A test only writes:
 *   help()      the instructions shown before START
 *   testLoop()  what to do, over and over, after START
 * When STOP is pressed, everything is switched off.
 */
abstract class RobotTest extends LinearOpMode {
    protected Robot robot;
    protected Buttons pad;

    protected abstract String help();
    protected abstract void testLoop();
    /** Optional: runs during INIT (to pick options). */
    protected void initLoop() {}
    /** Optional: runs once at the very end. */
    protected void onStop() {}

    @Override
    public final void runOpMode() {
        robot = new Robot(this);
        pad = new Buttons(gamepad1);
        while (opModeInInit()) {
            robot.update();
            pad.update();
            telemetry.addLine(help());
            initLoop();
            robot.addTelemetry(telemetry);
            telemetry.update();
        }
        while (opModeIsActive()) {
            robot.update();
            pad.update();
            testLoop();
            telemetry.update();
        }
        robot.stopAll();
        onStop();
        robot.vision.stop();
    }

    /** Drive with the sticks at reduced power (robot-centric). */
    protected void driveWithSticks(double power) {
        robot.drive.drive(-gamepad1.left_stick_y * power, -gamepad1.left_stick_x * power,
                -gamepad1.right_stick_x * power);
    }
}
