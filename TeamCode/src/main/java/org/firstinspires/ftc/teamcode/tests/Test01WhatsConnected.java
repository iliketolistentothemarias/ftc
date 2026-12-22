package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareDevice;

import org.firstinspires.ftc.teamcode.util.Buttons;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * Lists everything in the active robot configuration and spins one motor at a time.
 * Works with ANY configuration, so run this first on a new robot.
 *
 * Put the robot on a box with the wheels off the ground.
 *   dpad up/down = pick a motor     HOLD A = spin it at 20%     HOLD B = spin it backward
 * Turn a wheel by hand and watch which tick count changes to see which motor it is.
 */
@TeleOp(name = "Test 01: What's Connected", group = "Tests")
public class Test01WhatsConnected extends LinearOpMode {
    @Override
    public void runOpMode() {
        List<String> motors = new ArrayList<>(hardwareMap.getAllNames(DcMotor.class));
        Collections.sort(motors);
        List<String> others = new ArrayList<>();
        for (String name : hardwareMap.getAllNames(HardwareDevice.class)) {
            if (motors.contains(name)) continue;
            HardwareDevice d = hardwareMap.tryGet(HardwareDevice.class, name);
            others.add(name + "  (" + (d == null ? "?" : d.getDeviceName()) + ")");
        }
        Collections.sort(others);

        Buttons pad = new Buttons(gamepad1);
        int pick = 0;
        while (opModeInInit() || opModeIsActive()) {
            pad.update();
            if (!motors.isEmpty()) {
                if (pad.down()) pick = (pick + 1) % motors.size();
                if (pad.up()) pick = (pick + motors.size() - 1) % motors.size();
            }
            // Motors only ever move after START, and only while a button is held.
            double power = !opModeIsActive() ? 0 : gamepad1.a ? 0.2 : gamepad1.b ? -0.2 : 0;

            telemetry.addLine(opModeIsActive() ? "dpad = pick   HOLD A = spin   HOLD B = reverse"
                    : "Wheels off the ground, then press START to spin motors.");
            telemetry.addLine("MOTORS (" + motors.size() + ")");
            for (int i = 0; i < motors.size(); i++) {
                DcMotor m = hardwareMap.get(DcMotor.class, motors.get(i));
                m.setPower(i == pick ? power : 0);
                telemetry.addLine((i == pick ? "> " : "  ") + motors.get(i) + "   port " + m.getPortNumber()
                        + "   ticks " + m.getCurrentPosition());
            }
            telemetry.addLine("EVERYTHING ELSE (" + others.size() + ")");
            for (String o : others) telemetry.addLine("  " + o);
            telemetry.update();
        }
        for (String name : motors) hardwareMap.get(DcMotor.class, name).setPower(0);
    }
}
