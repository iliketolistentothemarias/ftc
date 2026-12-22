package org.firstinspires.ftc.teamcode.odometry;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.DeviceStatus;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.EncoderDirection;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.GoBildaOdometryPods;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.util.Pose2d;

/**
 * goBILDA Pinpoint odometry computer with two pods. The Pinpoint counts the pod ticks and mixes
 * in its own gyro many hundreds of times a second, so we only have to read the answer.
 *
 * The Pinpoint starts every OpMode at (0, 0, 0). We remember where that zero is on the field and
 * convert, which means setPose() works instantly, even while the Pinpoint is calibrating.
 */
public class PinpointOdometry implements PoseSource {
    /** One bad reading is normal (static, a busy wire). This many in a row is a real problem. */
    private static final int BAD_READS_ALLOWED = 10;

    private final GoBildaPinpointDriver device;
    private DeviceStatus status = DeviceStatus.NOT_READY;
    private int badReads = 0;

    /** What the Pinpoint itself says. */
    private Pose2d raw = new Pose2d(0, 0, 0);
    /** Where the Pinpoint's (0, 0, 0) is on the field. */
    private Pose2d zero = new Pose2d(0, 0, 0);

    /** The robot must be standing still: the gyro calibrates here (about 1/4 second). */
    public PinpointOdometry(GoBildaPinpointDriver device) {
        this.device = device;
        device.setOffsets(RobotConfig.FORWARD_POD_LEFT_IN, RobotConfig.STRAFE_POD_FORWARD_IN, DistanceUnit.INCH);
        device.setEncoderResolution(RobotConfig.SWINGARM_PODS
                ? GoBildaOdometryPods.goBILDA_SWINGARM_POD : GoBildaOdometryPods.goBILDA_4_BAR_POD);
        device.setEncoderDirections(direction(RobotConfig.REVERSE_FORWARD_POD), direction(RobotConfig.REVERSE_STRAFE_POD));
        device.resetPosAndIMU();
        waitUntilReady();
        badReads = 0;
    }

    private static EncoderDirection direction(boolean reversed) {
        return reversed ? EncoderDirection.REVERSED : EncoderDirection.FORWARD;
    }

    private void waitUntilReady() {
        try {
            Thread.sleep(300);
            for (int i = 0; i < 20; i++) {
                update();
                if (status == DeviceStatus.READY) return;
                Thread.sleep(50);
            }
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt(); // STOP was pressed: let the OpMode end
        }
    }

    @Override
    public void update() {
        device.update();
        status = device.getDeviceStatus();
        double x = device.getPosX(DistanceUnit.INCH);
        double y = device.getPosY(DistanceUnit.INCH);
        double heading = device.getHeading(AngleUnit.RADIANS);
        boolean good = status == DeviceStatus.READY
                && !Double.isNaN(x) && !Double.isNaN(y) && !Double.isNaN(heading);
        if (good) {
            raw = Pose2d.ofRadians(x, y, heading);
            badReads = 0;
        } else {
            badReads++; // keep the last good position
        }
    }

    @Override
    public Pose2d getPose() {
        double cos = Math.cos(zero.heading), sin = Math.sin(zero.heading);
        return Pose2d.ofRadians(
                zero.x + raw.x * cos - raw.y * sin,
                zero.y + raw.x * sin + raw.y * cos,
                zero.heading + raw.heading);
    }

    @Override
    public void setPose(Pose2d pose) {
        double h = pose.heading - raw.heading;
        double cos = Math.cos(h), sin = Math.sin(h);
        zero = Pose2d.ofRadians(
                pose.x - (raw.x * cos - raw.y * sin),
                pose.y - (raw.x * sin + raw.y * cos),
                h);
    }

    public boolean lastReadingGood() { return badReads == 0; }

    public boolean looksBroken() { return badReads >= BAD_READS_ALLOWED; }

    @Override
    public String status() { return "Pinpoint " + status; }

    /** Raw pod ticks, to check that both pods are counting. */
    public int forwardPodTicks() { return device.getEncoderX(); }
    public int strafePodTicks() { return device.getEncoderY(); }
}
