package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.ArrayList;
import java.util.List;

/** Looks up devices without crashing when one is missing, and remembers what was missing. */
public final class Hw {
    public static final List<String> missing = new ArrayList<>();

    private Hw() {}

    public static <T> T tryGet(HardwareMap map, Class<T> type, String name) {
        T device = map.tryGet(type, name);
        if (device == null && !missing.contains(name)) missing.add(name);
        return device;
    }

    public static String missingSummary() {
        return missing.isEmpty() ? "none" : String.join(", ", missing);
    }
}
