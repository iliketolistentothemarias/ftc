package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.CopyOnWriteArrayList;

/** Looks up devices without crashing when one is missing, and remembers what was missing. */
public final class Hw {
    public static final List<String> missing = new CopyOnWriteArrayList<>();

    private Hw() {}

    public static <T> T tryGet(HardwareMap map, Class<T> type, String name) {
        T device = map.tryGet(type, name);
        if (device == null && !missing.contains(name)) missing.add(name);
        return device;
    }

    public static String missingSummary() {
        return missing.isEmpty() ? "none" : String.join(", ", missing);
    }

    /**
     * Finds a drive motor. Uses the exact name from RobotConfig first, then common spellings of
     * the same corner (frontLeft, leftFront, front_left_motor, FL, ...), so an existing robot
     * configuration usually works as it is.
     */
    public static DcMotorEx driveMotor(HardwareMap map, String configName, boolean front, boolean left) {
        DcMotorEx exact = map.tryGet(DcMotorEx.class, configName);
        if (exact != null) return exact;

        List<String> motors = new ArrayList<>(map.getAllNames(DcMotor.class));
        String match = null;
        for (String name : motors) {
            if (!isCorner(name, front, left)) continue;
            if (match != null) {
                throw new IllegalArgumentException("Two motors look like the " + corner(front, left)
                        + " wheel: \"" + match + "\" and \"" + name + "\". Rename one, or set the name in RobotConfig.java.");
            }
            match = name;
        }
        if (match == null) {
            throw new IllegalArgumentException("No " + corner(front, left) + " drive motor. Name it \"" + configName
                    + "\" in Configure Robot. Motors in this configuration: "
                    + (motors.isEmpty() ? "none" : String.join(", ", motors)));
        }
        return map.get(DcMotorEx.class, match);
    }

    private static String corner(boolean front, boolean left) {
        return (front ? "front" : "back") + " " + (left ? "left" : "right");
    }

    /** True when a motor name means this corner of the robot and nothing else. */
    static boolean isCorner(String name, boolean front, boolean left) {
        String n = name.toLowerCase(Locale.US).replaceAll("[^a-z]", "")
                .replace("motor", "").replace("drive", "").replace("wheel", "").replace("rear", "back");
        String fb = front ? "front" : "back", lr = left ? "left" : "right";
        String f = fb.substring(0, 1), l = lr.substring(0, 1);
        return n.equals(fb + lr) || n.equals(lr + fb) || n.equals(f + l) || n.equals(l + f)
                || (!front && (n.equals("r" + l) || (left && n.equals("lr"))));
    }
}
