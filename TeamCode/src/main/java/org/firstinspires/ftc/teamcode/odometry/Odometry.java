package org.firstinspires.ftc.teamcode.odometry;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;
import org.firstinspires.ftc.teamcode.util.Hw;
import org.firstinspires.ftc.teamcode.util.Pose2d;

/**
 * The robot's position. Uses the Pinpoint when it is in the configuration and working, otherwise
 * the drive motor encoders.
 *
 * If a Pinpoint reading is bad (a loose cable, static), the drive encoders take over in that same
 * loop, from the last good position. If the Pinpoint comes back right away we return to it. If it
 * does not, we stay on the drive encoders until the end of the OpMode.
 */
public class Odometry {
    /** null when the Pinpoint is not in the configuration. */
    public final PinpointOdometry pinpoint;
    private final WheelOdometry wheels;
    private boolean usingWheels;
    private boolean pinpointFailed = false;

    public Odometry(HardwareMap map, MecanumDrive drive) {
        wheels = new WheelOdometry(map, drive);
        GoBildaPinpointDriver device = RobotConfig.USE_PINPOINT
                ? Hw.tryGet(map, GoBildaPinpointDriver.class, RobotConfig.PINPOINT) : null;
        pinpoint = device == null ? null : new PinpointOdometry(device);
        usingWheels = pinpoint == null;
    }

    /** Call once per loop. */
    public void update() {
        if (pinpoint == null || pinpointFailed) {
            wheels.update();
            return;
        }
        pinpoint.update();
        if (pinpoint.lastReadingGood()) {
            usingWheels = false;
        } else if (!usingWheels) {
            wheels.setPose(pinpoint.getPose()); // first bad reading: carry on from the last good position
            usingWheels = true;
        } else {
            wheels.update();
            if (pinpoint.looksBroken()) {
                pinpointFailed = true;
                RobotLog.ee("Odometry", "%s: using the drive encoders from now on", pinpoint.status());
            }
        }
    }

    public Pose2d getPose() { return usingWheels ? wheels.getPose() : pinpoint.getPose(); }

    public void setPose(Pose2d pose) {
        if (usingWheels) wheels.setPose(pose);
        if (pinpoint != null) pinpoint.setPose(pose);
    }

    public boolean usingPinpoint() { return !usingWheels; }

    public String status() {
        if (pinpointFailed) return pinpoint.status() + " - FAILED, using " + wheels.status();
        return usingWheels ? wheels.status() : pinpoint.status();
    }
}
