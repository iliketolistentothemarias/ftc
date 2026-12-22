package org.firstinspires.ftc.teamcode.dashboard;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.util.Hw;
import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import java.util.Locale;
import java.util.Map;
import java.util.TreeMap;

/**
 * Compares the active robot configuration (made on the Driver Hub in "Configure Robot") with what
 * our code looks for, and says in plain words what to change. Shown as "Parts" on the dashboard.
 */
final class PartsCheck {
    private PartsCheck() {}

    /** The kinds of device we use, called what "Configure Robot" calls them. */
    private static final String MOTOR = "Motor", SPINNING_SERVO = "Continuous Rotation Servo", SERVO = "Servo",
            CAMERA = "Limelight3A", PINPOINT = "goBILDA Pinpoint Odometry Computer", GYRO = "IMU", OTHER = "something else";

    static JSONObject check(HardwareMap map) throws JSONException {
        Map<String, String> inConfig = new TreeMap<>();
        for (String name : map.getAllNames(HardwareDevice.class)) inConfig.put(name, kindOf(map, name));
        for (String name : map.getAllNames(VoltageSensor.class)) if (OTHER.equals(inConfig.get(name))) inConfig.remove(name);
        for (String name : map.getAllNames(LynxModule.class)) inConfig.remove(name);

        JSONArray parts = new JSONArray();
        parts.put(wheel(map, "Front left wheel", RobotConfig.FRONT_LEFT, true, true));
        parts.put(wheel(map, "Front right wheel", RobotConfig.FRONT_RIGHT, true, false));
        parts.put(wheel(map, "Back left wheel", RobotConfig.BACK_LEFT, false, true));
        parts.put(wheel(map, "Back right wheel", RobotConfig.BACK_RIGHT, false, false));
        parts.put(part(inConfig, "Gyro", RobotConfig.IMU_NAME, GYRO));
        parts.put(part(inConfig, "Intake motor", RobotConfig.INTAKE, MOTOR));
        parts.put(part(inConfig, "Left intake servo", RobotConfig.INTAKE_SERVO_LEFT, SPINNING_SERVO));
        parts.put(part(inConfig, "Right intake servo", RobotConfig.INTAKE_SERVO_RIGHT, SPINNING_SERVO));
        parts.put(part(inConfig, "Launcher motor", RobotConfig.FLYWHEEL, MOTOR));
        parts.put(part(inConfig, "Launcher feeder", RobotConfig.FEEDER_SERVO, SPINNING_SERVO));
        parts.put(part(inConfig, "Odometry computer", RobotConfig.PINPOINT, PINPOINT));
        parts.put(part(inConfig, "Camera", RobotConfig.LIMELIGHT, CAMERA));

        JSONArray devices = new JSONArray();
        for (Map.Entry<String, String> e : inConfig.entrySet()) {
            devices.put(new JSONObject().put("name", e.getKey()).put("kind", e.getValue()));
        }
        JSONArray hubs = new JSONArray();
        for (String name : map.getAllNames(LynxModule.class)) hubs.put(name);
        return new JSONObject().put("parts", parts).put("devices", devices).put("hubs", hubs);
    }

    private static String kindOf(HardwareMap map, String name) {
        if (map.getAllNames(DcMotor.class).contains(name)) return MOTOR;
        if (map.getAllNames(CRServo.class).contains(name)) return SPINNING_SERVO;
        if (map.getAllNames(Servo.class).contains(name)) return SERVO;
        if (map.getAllNames(Limelight3A.class).contains(name)) return CAMERA;
        if (map.getAllNames(GoBildaPinpointDriver.class).contains(name)) return PINPOINT;
        if (map.getAllNames(IMU.class).contains(name)) return GYRO;
        return OTHER;
    }

    private static JSONObject part(Map<String, String> inConfig, String part, String name, String kind) throws JSONException {
        String problem = null;
        if (!kind.equals(inConfig.get(name))) {
            String similar = similarName(inConfig, name);
            if (inConfig.containsKey(name)) problem = "Set up as " + inConfig.get(name) + ". Change it to " + kind + ".";
            else if (similar != null) problem = "Rename \"" + similar + "\" to \"" + name + "\" (capital letters matter).";
            else problem = "Not in the configuration. Add it as " + kind + ", named \"" + name + "\".";
        }
        return row(part, name, problem);
    }

    private static JSONObject wheel(HardwareMap map, String part, String name, boolean front, boolean left) throws JSONException {
        try {
            Hw.driveMotor(map, name, front, left);
            return row(part, name, null);
        } catch (IllegalArgumentException e) {
            return row(part, name, e.getMessage());
        }
    }

    private static JSONObject row(String part, String name, String problem) throws JSONException {
        return new JSONObject().put("part", part).put("name", name).put("ok", problem == null)
                .put("problem", problem == null ? "" : problem);
    }

    /** "left_intake" or "LeftIntake" when we wanted "leftIntake". */
    private static String similarName(Map<String, String> inConfig, String wanted) {
        for (String name : inConfig.keySet()) if (simple(name).equals(simple(wanted))) return name;
        return null;
    }

    private static String simple(String name) { return name.toLowerCase(Locale.US).replaceAll("[^a-z0-9]", ""); }
}
