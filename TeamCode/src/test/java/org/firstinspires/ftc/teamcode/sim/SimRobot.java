package org.firstinspires.ftc.teamcode.sim;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.I2cDeviceSynchSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Pose2d;
import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import java.lang.reflect.Method;
import java.lang.reflect.Proxy;
import java.net.InetAddress;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.SortedSet;
import java.util.TreeMap;
import java.util.TreeSet;

/**
 * A pretend robot on a pretend field. The real robot code talks to it through a normal HardwareMap
 * and cannot tell the difference. It knows where the robot REALLY is, so the tests can check that
 * the code's idea of the position is right.
 *
 * It is a simple model (made-up wheel slip, motor lag and ball sizes). It proves the logic works.
 * It does not replace tuning on the real robot.
 */
public class SimRobot {
    static final double TOP_SPEED = 312 / 60.0 * Math.PI * RobotConfig.DRIVE_WHEEL_DIAMETER_IN; // in/s
    static final double SIDEWAYS_GRIP = 0.85;     // real sideways distance / what the wheels say
    static final double TURN_RADIUS = 13.0;       // in
    static final double MOTOR_LAG_S = 0.12, LAUNCHER_LAG_S = 0.4;
    static final double TICKS_PER_IN = RobotConfig.DRIVE_TICKS_PER_REV / (Math.PI * RobotConfig.DRIVE_WHEEL_DIAMETER_IN);
    /** The Limelight pipeline slot in use. */
    volatile int cameraSlot = 0, cameraSwitches = 0;
    static final double CAMERA_FORWARD = 6, INTAKE_REACH = 14, BALL_SIZE = 4;

    /** Where the pods are really mounted. The code uses the numbers in RobotConfig. */
    double realForwardPodLeft = 0, realStrafePodForward = 0;

    // --- the truth
    double x, y, heading;
    private double vf, vl, vt;                       // robot speeds: forward, left, turn
    final SimMotor fl = new SimMotor(), fr = new SimMotor(), bl = new SimMotor(), br = new SimMotor();
    final SimMotor intake = new SimMotor(), launcher = new SimMotor();
    final SimServo leftIntake = new SimServo(), rightIntake = new SimServo(), windmill = new SimServo();
    final Alliance alliance;
    final Pose2d hive;
    final List<double[]> balls = new ArrayList<>();
    int onBoard = 4;
    private double fed = 0;

    // --- what the Pinpoint has added up
    private double px, py, ph;
    boolean pinpointBroken = false;

    // --- things the tests look at afterwards
    final List<String> launches = new ArrayList<>();
    double worstLaunchErrorDeg = 0;
    int mostOnBoard = 4;
    double closestToCenterLine = 999;
    double travelled = 0;

    private long last = System.nanoTime();

    SimRobot(Alliance alliance, Pose2d start) {
        this.alliance = alliance;
        place(start);
        hive = alliance.fromRed(new Pose2d(-12, 42, 0)); // 45 degrees from the placeholder launch spot
        for (double[] b : new double[][] {{-50, -60}, {-44, -62}, {-54, -64}, {-38, -58}, {-47, -66}}) {
            Pose2d p = alliance.fromRed(new Pose2d(b[0], b[1], 0));
            balls.add(new double[] {p.x, p.y});
        }
    }

    synchronized void place(Pose2d p) { x = p.x; y = p.y; heading = p.heading; }
    synchronized Pose2d truth() { return Pose2d.ofRadians(x, y, heading); }
    synchronized boolean anythingRunning() {
        return fl.command != 0 || fr.command != 0 || bl.command != 0 || br.command != 0
                || intake.command != 0 || launcher.command != 0
                || leftIntake.power != 0 || rightIntake.power != 0 || windmill.power != 0;
    }

    // ------------------------------------------------------------------ physics
    /** Catch up with the real clock. Called whenever the robot code touches a device. */
    synchronized void step() {
        long now = System.nanoTime();
        double t = (now - last) / 1e9;
        last = now;
        while (t > 0) {
            double dt = Math.min(t, 0.004);
            tick(dt);
            t -= dt;
        }
    }

    private void tick(double dt) {
        for (SimMotor m : new SimMotor[] {fl, fr, bl, br, intake}) m.speed += (m.command - m.speed) * dt / MOTOR_LAG_S;
        launcher.speed += (launcher.command - launcher.speed) * dt / LAUNCHER_LAG_S;

        vf = (fl.speed + fr.speed + bl.speed + br.speed) / 4 * TOP_SPEED;
        double wheelLeft = (-fl.speed + fr.speed + bl.speed - br.speed) / 4 * TOP_SPEED;
        vl = wheelLeft * SIDEWAYS_GRIP;
        vt = (-fl.speed + fr.speed - bl.speed + br.speed) / 4 * TOP_SPEED / TURN_RADIUS;
        for (SimMotor m : new SimMotor[] {fl, fr, bl, br}) m.ticks += m.speed * TOP_SPEED * dt * TICKS_PER_IN;

        double mid = heading + vt * dt / 2;
        x += (vf * Math.cos(mid) - vl * Math.sin(mid)) * dt;
        y += (vf * Math.sin(mid) + vl * Math.cos(mid)) * dt;
        heading += vt * dt;
        travelled += Math.hypot(vf, vl) * dt;
        closestToCenterLine = Math.min(closestToCenterLine, alliance == Alliance.RED ? -x : x);

        // The Pinpoint corrects with the pod positions it was TOLD, not where they really are.
        double seenF = (vf + (RobotConfig.FORWARD_POD_LEFT_IN - realForwardPodLeft) * vt) * dt;
        double seenL = (vl + (realStrafePodForward - RobotConfig.STRAFE_POD_FORWARD_IN) * vt) * dt;
        double pm = ph + vt * dt / 2;
        px += seenF * Math.cos(pm) - seenL * Math.sin(pm);
        py += seenF * Math.sin(pm) + seenL * Math.cos(pm);
        ph += vt * dt;

        pickUpBalls();
        launchBalls(dt);
    }

    private void pickUpBalls() {
        if (intake.command <= 0.5) return;
        for (int i = balls.size() - 1; i >= 0; i--) {
            double[] rel = fromRobot(balls.get(i)[0], balls.get(i)[1]);
            if (rel[0] > 0 && rel[0] < INTAKE_REACH && Math.abs(rel[1]) < 6) {
                balls.remove(i);
                onBoard++;
                mostOnBoard = Math.max(mostOnBoard, onBoard);
            }
        }
    }

    private void launchBalls(double dt) {
        if (windmill.power <= 0 || onBoard == 0) return;
        fed += dt;
        if (fed < 0.38) return;
        fed = 0;
        onBoard--;
        double error = Math.toDegrees(Pose2d.wrap(Math.atan2(hive.y - y, hive.x - x) - heading));
        worstLaunchErrorDeg = Math.max(worstLaunchErrorDeg, Math.abs(error));
        launches.add(String.format("ball launched at %s, %.1f deg off", truth(), error));
    }

    /** A field point as (forward, left) from the robot. */
    private double[] fromRobot(double fx, double fy) {
        double dx = fx - x, dy = fy - y;
        return new double[] {dx * Math.cos(heading) + dy * Math.sin(heading), -dx * Math.sin(heading) + dy * Math.cos(heading)};
    }

    // ------------------------------------------------------------------ devices
    static class SimMotor { double command, speed, ticks; }
    static class SimServo { double power; }

    /** What the robot has plugged in. */
    HardwareMap hardware(boolean withPinpoint, boolean withCamera, boolean withMechanisms) throws Exception {
        HardwareMap map = new SimHardwareMap();
        map.put(RobotConfig.FRONT_LEFT, motor(fl));
        map.put(RobotConfig.FRONT_RIGHT, motor(fr));
        map.put(RobotConfig.BACK_LEFT, motor(bl));
        map.put(RobotConfig.BACK_RIGHT, motor(br));
        map.put(RobotConfig.IMU_NAME, imu());
        map.put("battery", fake(VoltageSensor.class, (name, a) -> name.equals("getVoltage") ? 13.0 : null));
        if (withMechanisms) {
            map.put(RobotConfig.INTAKE, motor(intake));
            map.put(RobotConfig.FLYWHEEL, motor(launcher));
            map.put(RobotConfig.INTAKE_SERVO_LEFT, servo(leftIntake));
            map.put(RobotConfig.INTAKE_SERVO_RIGHT, servo(rightIntake));
            map.put(RobotConfig.FEEDER_SERVO, servo(windmill));
        }
        if (withPinpoint) map.put(RobotConfig.PINPOINT, new SimPinpoint());
        if (withCamera) map.put(RobotConfig.LIMELIGHT, new SimLimelight());
        return map;
    }

    /** Finds devices by name and type, like the real one, but without needing Android. */
    static class SimHardwareMap extends HardwareMap {
        private final Map<String, HardwareDevice> devices = new TreeMap<>();

        SimHardwareMap() { super(null, null); }

        @Override public void put(String name, HardwareDevice device) { devices.put(name, device); }

        @Override public <T> T tryGet(Class<? extends T> type, String name) {
            HardwareDevice d = devices.get(name);
            return type.isInstance(d) ? type.cast(d) : null;
        }

        @Override public <T> T get(Class<? extends T> type, String name) {
            T d = tryGet(type, name);
            if (d == null) throw new IllegalArgumentException("Unable to find a hardware device with name \"" + name + "\"");
            return d;
        }

        @Override public <T> List<T> getAll(Class<? extends T> type) {
            List<T> out = new ArrayList<>();
            for (HardwareDevice d : devices.values()) if (type.isInstance(d)) out.add(type.cast(d));
            return out;
        }

        @Override public SortedSet<String> getAllNames(Class<? extends HardwareDevice> type) {
            SortedSet<String> out = new TreeSet<>();
            for (Map.Entry<String, HardwareDevice> e : devices.entrySet()) if (type.isInstance(e.getValue())) out.add(e.getKey());
            return out;
        }
    }

    interface Answer { Object to(String method, Object[] args); }

    /** Stands in for any device interface. Methods we did not model return 0 / false / null. */
    @SuppressWarnings("unchecked")
    static <T> T fake(Class<T> type, Answer answer) {
        return (T) Proxy.newProxyInstance(type.getClassLoader(), new Class<?>[] {type}, (proxy, method, args) -> {
            if (method.getName().equals("hashCode")) return System.identityHashCode(proxy);
            if (method.getName().equals("equals")) return proxy == args[0];
            if (method.getName().equals("toString")) return "Sim " + type.getSimpleName();
            Object value = answer.to(method.getName(), args);
            return value != null ? value : nothing(method);
        });
    }

    private static Object nothing(Method m) {
        Class<?> r = m.getReturnType();
        if (r == boolean.class) return false;
        if (r == int.class) return 0;
        if (r == double.class) return 0.0;
        if (r == long.class) return 0L;
        if (r == float.class) return 0f;
        if (r == byte.class) return (byte) 0;
        if (r == short.class) return (short) 0;
        if (r == String.class) return "sim";
        return null;
    }

    private DcMotorEx motor(SimMotor m) {
        double maxTicksPerSecond = 28 * 6000 / 60.0; // launcher motor
        return fake(DcMotorEx.class, (name, a) -> {
            step();
            synchronized (this) {
                switch (name) {
                    case "setPower": m.command = Math.max(-1, Math.min(1, (double) a[0])); return null;
                    case "setVelocity": m.command = (double) a[0] / maxTicksPerSecond; return null;
                    case "getVelocity": return m.speed * maxTicksPerSecond;
                    case "getPower": return m.command;
                    case "getCurrentPosition": return (int) m.ticks;
                    default: return null;
                }
            }
        });
    }

    CRServo servo(SimServo s) {
        return fake(CRServo.class, (name, a) -> {
            step();
            synchronized (this) {
                if (name.equals("setPower")) s.power = (double) a[0];
                return name.equals("getPower") ? s.power : null;
            }
        });
    }

    private IMU imu() {
        double[] zero = {0};
        return fake(IMU.class, (name, a) -> {
            step();
            synchronized (this) {
                switch (name) {
                    case "initialize": return true;
                    case "resetYaw": zero[0] = heading; return null;
                    case "getRobotYawPitchRollAngles":
                        return new YawPitchRollAngles(AngleUnit.RADIANS, Pose2d.wrap(heading - zero[0]), 0, 0, 0);
                    default: return null;
                }
            }
        });
    }

    private class SimPinpoint extends GoBildaPinpointDriver {
        private double rx, ry, rh;
        private long calibratedAt = 0;

        SimPinpoint() { super(fake(I2cDeviceSynchSimple.class, (name, a) -> null), true); }

        @Override public void setOffsets(double xOffset, double yOffset, DistanceUnit unit) {}
        @Override public void setEncoderResolution(GoBildaOdometryPods pods) {}
        @Override public void setEncoderDirections(EncoderDirection a, EncoderDirection b) {}
        @Override public void resetPosAndIMU() {
            synchronized (SimRobot.this) { step(); px = py = ph = 0; }
            calibratedAt = System.currentTimeMillis() + 250;
        }
        @Override public void update() {
            step();
            synchronized (SimRobot.this) { rx = px; ry = py; rh = ph; }
        }
        @Override public DeviceStatus getDeviceStatus() {
            if (pinpointBroken) return DeviceStatus.FAULT_NO_PODS_DETECTED;
            return System.currentTimeMillis() < calibratedAt ? DeviceStatus.CALIBRATING : DeviceStatus.READY;
        }
        @Override public double getPosX(DistanceUnit unit) { return unit.fromInches(rx); }
        @Override public double getPosY(DistanceUnit unit) { return unit.fromInches(ry); }
        @Override public double getHeading(AngleUnit unit) { return unit.fromRadians(rh); }
        @Override public int getEncoderX() { return 0; }
        @Override public int getEncoderY() { return 0; }
    }

    /** json("a", 1, "b", 2) = {"a": 1, "b": 2} */
    private static JSONObject json(Object... namesAndValues) {
        try {
            JSONObject out = new JSONObject();
            for (int i = 0; i < namesAndValues.length; i += 2) out.put((String) namesAndValues[i], namesAndValues[i + 1]);
            return out;
        } catch (JSONException e) {
            throw new AssertionError(e);
        }
    }

    private class SimLimelight extends Limelight3A {

        SimLimelight() { super(null, "limelight", InetAddress.getLoopbackAddress()); }

        @Override public synchronized void start() {}
        @Override public synchronized void stop() {}
        @Override public boolean isConnected() { return true; }
        /** Like the real one ("...eth0:172.29.0.29"): the HUB's end of the cable. The camera itself ends in .1 */
        @Override public String getConnectionInfo() { return "EthernetOverUsb:eth0:127.0.0.29"; }
        @Override public synchronized void setPollRateHz(int hz) {}
        @Override public boolean pipelineSwitch(int index) { cameraSlot = index; cameraSwitches++; return true; }

        @Override public LLResult getLatestResult() {
            step();
            JSONObject json;
            synchronized (SimRobot.this) {
                int pipeline = cameraSlot;
                boolean aprilTags = pipeline == RobotConfig.PIPELINE_APRILTAG;
                json = json("pID", pipeline, "v", 1, aprilTags ? "Fiducial" : "Detector", aprilTags ? tags() : pollen());
            }
            try {
                Method parse = LLResult.class.getDeclaredMethod("parse", JSONObject.class);
                parse.setAccessible(true);
                return (LLResult) parse.invoke(null, json);
            } catch (ReflectiveOperationException e) {
                throw new AssertionError(e);
            }
        }

        /** Degrees right of the camera's center (like the Limelight's tx), or null when out of view. */
        private Double tx(double fx, double fy) {
            double[] rel = fromRobot(fx, fy);
            double tx = -Math.toDegrees(Math.atan2(rel[1], rel[0] - CAMERA_FORWARD));
            return Math.abs(tx) < 27 ? tx : null;
        }

        private JSONArray tags() {
            JSONArray out = new JSONArray();
            Double tx = tx(hive.x, hive.y);
            if (tx != null) {
                out.put(json("fID", alliance.firstTagId, "tx", tx, "ty", 12.0));
                out.put(json("fID", alliance.firstTagId + 4, "tx", tx + 6, "ty", 3.0));
                out.put(json("fID", alliance == Alliance.RED ? 38 : 30, "tx", tx - 9, "ty", 20.0));
            }
            return out;
        }

        private JSONArray pollen() {
            JSONArray out = new JSONArray();
            for (double[] b : balls) {
                Double tx = tx(b[0], b[1]);
                double distance = Math.hypot(b[0] - x, b[1] - y) - CAMERA_FORWARD;
                if (tx == null || distance < 3 || distance > 60) continue;
                double wide = Math.toDegrees(Math.atan(BALL_SIZE / distance)) / 48;
                out.put(json("class", "pollen", "conf", 0.9, "tx", tx, "ty", -10.0, "ta", wide * wide));
            }
            return out;
        }
    }
}
