package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.RobotConfig;

/**
 * Find the launcher speed that lands POLLEN in the CELL. Aim away from people. Wear safety glasses.
 *
 *   A = launcher on / off              dpad up / down = +/- 50 rpm
 *   HOLD right bumper = launch         HOLD X = run only the windmill feeder
 *
 * When shots land, copy the target rpm into LAUNCH_RPM in RobotConfig.
 * "Lowest while launching" shows how much each ball slows it down.
 * Never READY? Check the launcher's encoder cable. Always a bit too slow? Raise FLY_F a little.
 */
@TeleOp(name = "Test 06: Launcher", group = "Tests")
public class Test06Launcher extends RobotTest {
    private double rpm = RobotConfig.LAUNCH_RPM;
    private boolean on = false;
    private boolean timing = false;
    private double spinUpSeconds = 0;
    private double lowest = 0;
    private final ElapsedTime sinceOn = new ElapsedTime();

    @Override protected String help() { return "Aim away from people. Safety glasses on."; }

    @Override protected void testLoop() {
        if (pad.up()) rpm += 50;
        if (pad.down()) rpm = Math.max(0, rpm - 50);
        if (pad.a()) {
            on = !on;
            timing = on;
            sinceOn.reset();
        }
        if (on) robot.launcher.setRpm(rpm);
        else robot.launcher.stop();

        if (timing && robot.launcher.atSpeed()) {
            spinUpSeconds = sinceOn.seconds();
            timing = false;
        }

        boolean launching = on && gamepad1.right_bumper;
        if (!launching) lowest = robot.launcher.getRpm();
        lowest = Math.min(lowest, robot.launcher.getRpm());

        if (launching && robot.launcher.atSpeed()) {
            robot.launcher.feedOn();
            robot.intake.transfer();
        } else {
            if (gamepad1.x) robot.launcher.feedOn();
            else robot.launcher.feedOff();
            robot.intake.stop();
        }

        telemetry.addLine("A = on/off  dpad = speed  HOLD RB = launch  HOLD X = windmill only");
        telemetry.addData("Target rpm", "%.0f %s", rpm, on ? "" : "(off)");
        telemetry.addData("Real rpm", "%.0f %s", robot.launcher.getRpm(), robot.launcher.atSpeed() ? "READY" : "");
        telemetry.addData("Time to get up to speed", "%.1f s", spinUpSeconds);
        telemetry.addData("Lowest while launching", "%.0f", lowest);
        robot.addTelemetry(telemetry);
    }
}
