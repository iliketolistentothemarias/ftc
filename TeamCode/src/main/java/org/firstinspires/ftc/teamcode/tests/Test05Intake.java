package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.RobotConfig;

/**
 * Runs the intake. All parts must pull a ball INTO the robot when you hold A.
 * One part spins the wrong way? Flip its REVERSE_INTAKE... setting in RobotConfig.
 *
 *   HOLD A = in     HOLD B = out     HOLD X = slow feed to the launcher
 *   HOLD dpad up / left / right = only the motor / left servo / right servo
 */
@TeleOp(name = "Test 05: Intake", group = "Tests")
public class Test05Intake extends RobotTest {
    @Override protected String help() { return "Keep fingers, hair and sleeves away from the intake."; }

    @Override protected void testLoop() {
        double in = RobotConfig.INTAKE_POWER;
        String doing;
        if (gamepad1.a) { robot.intake.in(); doing = "IN"; }
        else if (gamepad1.b) { robot.intake.out(); doing = "OUT"; }
        else if (gamepad1.x) { robot.intake.transfer(); doing = "FEED TO LAUNCHER"; }
        else if (gamepad1.dpad_up) { robot.intake.setEach(in, 0, 0); doing = "only the motor"; }
        else if (gamepad1.dpad_left) { robot.intake.setEach(0, in, 0); doing = "only the left servo"; }
        else if (gamepad1.dpad_right) { robot.intake.setEach(0, 0, in); doing = "only the right servo"; }
        else { robot.intake.stop(); doing = "stopped"; }

        telemetry.addLine("HOLD: A = in  B = out  X = feed");
        telemetry.addLine("HOLD dpad: up = motor  left = left servo  right = right servo");
        telemetry.addData("Intake", doing);
        robot.addTelemetry(telemetry);
    }
}
