package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.config.FieldPoses;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.util.Hw;

/** Nothing moves. Shows OK or a problem for every part, so run it before every match. */
@TeleOp(name = "Test 00: Robot Check", group = "Tests")
public class Test00RobotCheck extends LinearOpMode {
    private static final double GOOD_BATTERY_VOLTS = 12.5;
    private int problems;

    @Override
    public void runOpMode() {
        Limelight3A camera = hardwareMap.tryGet(Limelight3A.class, RobotConfig.LIMELIGHT);
        if (camera != null) camera.start();

        while (opModeInInit() || opModeIsActive()) {
            problems = 0;
            telemetry.addLine("--- Must have ---");
            wheel(RobotConfig.FRONT_LEFT, true, true);
            wheel(RobotConfig.FRONT_RIGHT, true, false);
            wheel(RobotConfig.BACK_LEFT, false, true);
            wheel(RobotConfig.BACK_RIGHT, false, false);
            device(IMU.class, RobotConfig.IMU_NAME);
            battery();

            telemetry.addLine("--- Works without, but does less ---");
            pinpoint();
            device(DcMotorEx.class, RobotConfig.INTAKE);
            device(CRServo.class, RobotConfig.INTAKE_SERVO_LEFT);
            device(CRServo.class, RobotConfig.INTAKE_SERVO_RIGHT);
            device(DcMotorEx.class, RobotConfig.FLYWHEEL);
            device(CRServo.class, RobotConfig.FEEDER_SERVO);
            report(RobotConfig.LIMELIGHT, camera == null ? "not in the configuration"
                    : camera.isConnected() ? null : "found, but not answering (still starting up, or unplugged?)");

            telemetry.addLine("--- Settings ---");
            report("Pod positions", RobotConfig.FORWARD_POD_LEFT_IN == 0 && RobotConfig.STRAFE_POD_FORWARD_IN == 0
                    ? "not measured yet (Test 03)" : null);
            report("Field positions", FieldPoses.MEASURED ? null : "still placeholders (FieldPoses.java)");

            telemetry.addLine(problems == 0 ? "ALL GOOD" : problems + " thing(s) to look at");
            telemetry.update();
            sleep(200);
        }
        if (camera != null) camera.stop();
    }

    private void report(String name, String problem) {
        if (problem != null) problems++;
        telemetry.addLine((problem == null ? "OK   " : "!!   ") + name + (problem == null ? "" : ": " + problem));
    }

    private <T extends HardwareDevice> void device(Class<T> type, String name) {
        report(name, hardwareMap.tryGet(type, name) == null ? "not in the configuration" : null);
    }

    private void wheel(String name, boolean front, boolean left) {
        String problem = null;
        try {
            Hw.driveMotor(hardwareMap, name, front, left);
        } catch (IllegalArgumentException e) {
            problem = "not in the configuration";
        }
        report(name, problem);
    }

    private void battery() {
        double volts = 0;
        for (VoltageSensor sensor : hardwareMap.getAll(VoltageSensor.class)) volts = Math.max(volts, sensor.getVoltage());
        String shown = String.format("Battery %.1f V", volts);
        report(shown, volts < GOOD_BATTERY_VOLTS ? "charge or swap it" : null);
    }

    private void pinpoint() {
        GoBildaPinpointDriver device = hardwareMap.tryGet(GoBildaPinpointDriver.class, RobotConfig.PINPOINT);
        if (device == null) {
            report(RobotConfig.PINPOINT, "not in the configuration");
            return;
        }
        device.update();
        GoBildaPinpointDriver.DeviceStatus status = device.getDeviceStatus();
        report(RobotConfig.PINPOINT, status == GoBildaPinpointDriver.DeviceStatus.READY ? null : status.toString());
    }
}
