package org.firstinspires.ftc.teamcode.sim;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DistanceSensor;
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
import java.util.Random;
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
    static final double MOTOR_LAG_S = 0.12, LAUNCHER_LAG_S = 0.4, LAUNCHER_TOP_RPM = 6000;
    static final double TICKS_PER_IN = RobotConfig.DRIVE_TICKS_PER_REV / (Math.PI * RobotConfig.DRIVE_WHEEL_DIAMETER_IN);
    /** The Limelight pipeline slot in use. */
    volatile int cameraSlot = 0, cameraSwitches = 0;
    static final double INTAKE_REACH = 14, BALL_SIZE = 4, HALF = 9;

    // The REAL launcher and camera. The code only knows the numbers in RobotConfig, which are a bit off.
    double realLaunchAngle = 60, realSpeedShare = 0.50, realLaunchHeight = 13.5;
    boolean cameraInBack = true;
    double realCameraTilt = 41, realCameraHeight = 14;

    // The HIVE: which CELL is up (-1 = the one near the audience), and how heavy it is.
    static final double NECTAR = 1.67, TIPS_AT = 7.5, TIP_SECONDS = 1.0;
    final double hiveX;
    int up;
    double cellWeight = 3 * NECTAR;
    int cellPollen = 0, tips = 0;
    double tippingFor = 0;
    final List<Double> tipTimes = new ArrayList<>();
    /** Balls in the air: {seconds until it arrives, 1 = goes in, which CELL}. */
    private final List<double[]> flying = new ArrayList<>();
    int shotsIn = 0, shotsMissed = 0, shotsWhileTipping = 0, frameHits = 0, wallHits = 0;
    /** The 4 FLOWERS: x, y, direction to face, POLLEN left. */
    final double[][] flowers = {{-70, -24, 180, 4}, {-24, 70, 90, 4}, {24, -70, -90, 4}, {70, 24, 0, 4}};
    private double pulling = 0;
    double seconds = 0;
    /** The partner TIPS our HIVE at this time (tests that we notice). */
    double partnerTipsAt = Double.POSITIVE_INFINITY;
    Random random = new Random(1);

    /** Where the pods are really mounted. The code uses the numbers in RobotConfig. */
    double realForwardPodLeft = 0, realStrafePodForward = 0;

    // --- the truth
    double x, y, heading;
    private double vf, vl, vt;                       // robot speeds: forward, left, turn
    final SimMotor fl = new SimMotor(), fr = new SimMotor(), bl = new SimMotor(), br = new SimMotor();
    final SimMotor intake = new SimMotor(), launcher = new SimMotor();
    final SimServo leftIntake = new SimServo(), rightIntake = new SimServo(), windmill = new SimServo();
    final Alliance alliance;
    final List<double[]> balls = new ArrayList<>();
    int onBoard = 4;
    private double fed = 0;

    // --- what the Pinpoint has added up
    private double px, py, ph;
    boolean pinpointBroken = false;
    double pinpointFailsAt = Double.POSITIVE_INFINITY;

    // --- things the tests look at afterwards
    final List<String> launches = new ArrayList<>();
    int mostOnBoard = 4;
    double closestToCenterLine = 999;
    double travelled = 0;

    private long last = SimClock.nanos();

    SimRobot(Alliance alliance, Pose2d start) {
        this.alliance = alliance;
        place(start);
        hiveX = alliance == Alliance.RED ? -12.75 : 12.75;
        up = alliance == Alliance.RED ? -1 : 1;
        for (double gx : new double[] {-70.6, -67.8, -65, -62.2}) { // both GARDENS
            balls.add(new double[] {gx, -70.6});
            balls.add(new double[] {-gx, 70.6});
        }
    }

    /** A slightly different robot and a slightly crooked start, like in real life. */
    SimRobot imperfect(long seed) {
        random = new Random(seed);
        realLaunchAngle += random.nextGaussian() * 0.7;
        realSpeedShare *= 1 + random.nextGaussian() * 0.01;
        realCameraTilt += random.nextGaussian();
        x += random.nextGaussian() * 0.6;
        y += random.nextGaussian() * 0.6;
        heading += Math.toRadians(random.nextGaussian() * 0.7);
        return this;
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
        long now = SimClock.nanos();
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

        double mid = heading + vt * dt / 2, oldX = x, oldY = y;
        x += (vf * Math.cos(mid) - vl * Math.sin(mid)) * dt;
        y += (vf * Math.sin(mid) + vl * Math.cos(mid)) * dt;
        heading += vt * dt;
        bump(oldX, oldY);
        double movedF = (x - oldX) * Math.cos(mid) + (y - oldY) * Math.sin(mid);
        double movedL = -(x - oldX) * Math.sin(mid) + (y - oldY) * Math.cos(mid);
        travelled += Math.hypot(movedF, movedL);
        closestToCenterLine = Math.min(closestToCenterLine, alliance == Alliance.RED ? -x : x);

        // The Pinpoint corrects with the pod positions it was TOLD, not where they really are.
        double seenF = movedF * podScale + (RobotConfig.FORWARD_POD_LEFT_IN - realForwardPodLeft) * vt * dt;
        double seenL = movedL * podScale + (realStrafePodForward - RobotConfig.STRAFE_POD_FORWARD_IN) * vt * dt;
        double pm = ph + vt * dt / 2;
        px += seenF * Math.cos(pm) - seenL * Math.sin(pm);
        py += seenF * Math.sin(pm) + seenL * Math.cos(pm);
        ph += vt * dt;

        seconds += dt;
        sinceBall += dt;
        pickUpBalls();
        pullFromFlowers(dt);
        launchBalls(dt);
        moveHive(dt);
    }

    /** The pods measure this much too much. */
    double podScale = 1.003;

    /** Walls and the HIVE frame are solid. */
    private void bump(double oldX, double oldY) {
        double half = HALF * (Math.abs(Math.cos(heading)) + Math.abs(Math.sin(heading))), max = 72 - half;
        if (Math.abs(x) > max + 0.5 || Math.abs(y) > max + 0.5) wallHits++;
        x = Math.max(-max, Math.min(max, x));
        y = Math.max(-max, Math.min(max, y));
        if (!openFloor && Math.abs(x) < 24.73 + half && Math.abs(y) < 19.5 + half) {
            frameHits++;
            if (Math.abs(oldX) < 24.73 + half && Math.abs(oldY) < 19.5 + half) return; // a test put it there
            x = oldX;
            y = oldY;
        }
    }

    /** Test on an empty floor, without the HIVE in the way. */
    boolean openFloor = false;
    /** With RobotConfig.BALL_SENSOR in the intake. */
    boolean ballSensor = false;
    /** One ball at a time: seconds since the last one came in. */
    private double sinceBall = 9;

    private void tookBall() {
        onBoard++;
        mostOnBoard = Math.max(mostOnBoard, onBoard);
        sinceBall = 0;
    }

    private void pickUpBalls() {
        if (intake.command <= 0.5 || sinceBall < 0.25) return;
        for (int i = balls.size() - 1; i >= 0; i--) {
            double[] rel = fromRobot(balls.get(i)[0], balls.get(i)[1]);
            if (rel[0] > 0 && rel[0] < INTAKE_REACH && Math.abs(rel[1]) < 6) {
                balls.remove(i);
                tookBall();
                return;
            }
        }
    }

    /** POLLEN falls into the intake one at a time while it is right in front of a FLOWER. */
    private void pullFromFlowers(double dt) {
        boolean there = false;
        for (double[] f : flowers) {
            double[] rel = fromRobot(f[0], f[1]);
            double crooked = Math.toDegrees(Math.abs(Pose2d.wrap(heading - Math.toRadians(f[2]))));
            if (f[3] == 0 || intake.command <= 0.5 || rel[0] > HALF + 4.5 || Math.abs(rel[1]) > 3 || crooked > 12) continue;
            there = true;
            pulling += dt;
            if (pulling < 0.38) continue;
            pulling = 0;
            f[3]--;
            tookBall();
        }
        if (!there) pulling = 0;
    }

    /** The StarterBot throws over its back. */
    private void launchBalls(double dt) {
        if (windmill.power <= 0 || onBoard == 0) return;
        fed += dt;
        if (fed < 0.21) return;
        fed = 0;
        onBoard--;
        double rim = launcher.speed * LAUNCHER_TOP_RPM / 60 * Math.PI * 0.096;
        double speed = rim * realSpeedShare * (1 + random.nextGaussian() * 0.015);
        double direction = heading + Math.PI + Math.toRadians(random.nextGaussian());
        launcher.speed *= 0.93; // every ball slows the wheel down
        double flat = speed * Math.cos(Math.toRadians(realLaunchAngle)), in = 0.0254;
        double bx = (x - 6 * Math.cos(heading)) * in, by = (y - 6 * Math.sin(heading)) * in, bz = realLaunchHeight * in;
        double bvx = flat * Math.cos(direction) + (vf * Math.cos(heading) - vl * Math.sin(heading)) * in;
        double bvy = flat * Math.sin(direction) + (vf * Math.sin(heading) + vl * Math.cos(heading)) * in;
        double bvz = speed * Math.sin(Math.toRadians(realLaunchAngle)), t = 0, h = 0.004;
        boolean scores = false;
        double front = front(by / in, bz / in);
        while (bz > 0) {
            double v = Math.sqrt(bvx * bvx + bvy * bvy + bvz * bvz), drag = 0.045;
            bvx -= drag * v * bvx * h;
            bvy -= drag * v * bvy * h;
            bvz -= (9.81 + drag * v * bvz) * h;
            bx += bvx * h;
            by += bvy * h;
            bz += bvz * h;
            t += h;
            double now = front(by / in, bz / in);
            if (front > 0 && now <= 0) {
                double upward = (bz / in - 53.5) * Math.cos(Math.PI / 6) - (up * by / in - 19.26) * 0.5;
                double half = upward > 8.5 ? 10 * (14 - upward) / 5.5 : 10;
                scores = upward > 1.4 && upward < 12.6 && Math.abs(bx / in - hiveX) < half - 1.4;
                break;
            }
            front = now;
        }
        if (tippingFor > 0) shotsWhileTipping++;
        flying.add(new double[] {t, scores ? 1 : 0, up});
        launches.add(String.format("%.1f s from %s rpm %.0f: %s", seconds, truth(), launcher.speed / 0.93 * LAUNCHER_TOP_RPM, scores ? "IN" : "missed"));
    }

    /** How far in front of the raised CELL's opening this is. */
    private double front(double by, double bz) {
        return (up * by - 19.26) * Math.cos(Math.PI / 6) + (bz - 53.5) * 0.5;
    }

    private void moveHive(double dt) {
        for (int i = flying.size() - 1; i >= 0; i--) {
            double[] ball = flying.get(i);
            ball[0] -= dt;
            if (ball[0] > 0) continue;
            flying.remove(i);
            if (ball[1] == 1 && ball[2] == up && tippingFor <= 0) {
                shotsIn++;
                cellPollen++;
                cellWeight++;
            } else {
                shotsMissed++;
                drop(up);
            }
        }
        if (tippingFor <= 0 && (cellWeight >= TIPS_AT || seconds >= partnerTipsAt)) {
            if (seconds >= partnerTipsAt) partnerTipsAt = Double.POSITIVE_INFINITY;
            tippingFor = TIP_SECONDS;
            tips++;
            tipTimes.add(seconds);
        }
        if (tippingFor <= 0) return;
        tippingFor -= dt;
        if (tippingFor > 0) return;
        for (; cellPollen > 0; cellPollen--) drop(up);
        up = -up;
        cellWeight = 0;
    }

    /** A ball rolls out on the floor on that side of the HIVE. */
    private void drop(int side) {
        balls.add(new double[] {hiveX + (random.nextDouble() - 0.5) * 40, side * (36 + random.nextDouble() * 24)});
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
        if (ballSensor) {
            map.put(RobotConfig.BALL_SENSOR, fake(DistanceSensor.class, (name, a) -> {
                step();
                return name.equals("getDistance") ? ((DistanceUnit) a[0]).fromInches(sinceBall < 0.12 ? 0.8 : 5) : null;
            }));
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
        double maxTicksPerSecond = 28 * LAUNCHER_TOP_RPM / 60.0;
        return fake(DcMotorEx.class, (name, a) -> {
            step();
            synchronized (this) {
                switch (name) {
                    case "setPower": m.command = Math.max(-1, Math.min(1, (double) a[0])); return null;
                    case "setVelocity": m.command = (double) a[0] / maxTicksPerSecond; return null;
                    case "getVelocity": return Math.round(m.speed * maxTicksPerSecond / 20) * 20.0; // the hub measures in steps of 20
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
            if (pinpointBroken || seconds > pinpointFailsAt) return DeviceStatus.FAULT_NO_PODS_DETECTED;
            return !SimClock.isFast() && System.currentTimeMillis() < calibratedAt ? DeviceStatus.CALIBRATING : DeviceStatus.READY;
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
                json = json("pID", pipeline, "v", 0, aprilTags ? "Fiducial" : "Detector", aprilTags ? tags() : pollen());
            }
            try {
                Method parse = LLResult.class.getDeclaredMethod("parse", JSONObject.class);
                parse.setAccessible(true);
                return (LLResult) parse.invoke(null, json);
            } catch (ReflectiveOperationException e) {
                throw new AssertionError(e);
            }
        }

        /** {tx, ty} in degrees (right and up are +, like the Limelight), or null when out of view. */
        private double[] see(double fx, double fy, double height) {
            double cx = x + (cameraInBack ? -4 : 6) * Math.cos(heading), cy = y + (cameraInBack ? -4 : 6) * Math.sin(heading);
            double looks = heading + (cameraInBack ? Math.PI : 0);
            double tx = -Math.toDegrees(Pose2d.wrap(Math.atan2(fy - cy, fx - cx) - looks)) + random.nextGaussian() * 0.2;
            double ty = Math.toDegrees(Math.atan2(height - realCameraHeight, Math.hypot(fx - cx, fy - cy)))
                    - (cameraInBack ? realCameraTilt : 0) + random.nextGaussian() * 0.2;
            return Math.abs(tx) < 27 && Math.abs(ty) < 21 ? new double[] {tx, ty} : null;
        }

        /** Only the raised CELL shows its 4 tags, and only to a camera on its side of the field. */
        private JSONArray tags() {
            JSONArray out = new JSONArray();
            boolean red = alliance == Alliance.RED;
            if (tippingFor <= 0) addTags(out, hiveX, up, red ? (up > 0 ? 30 : 34) : (up < 0 ? 38 : 42));
            addTags(out, -hiveX, 1, red ? 42 : 30); // the other alliance's HIVE
            return out;
        }

        private void addTags(JSONArray out, double cx, int side, int firstId) {
            if (y * side < 22) return;
            double[] offsets = {-6.5, -2.75, 2.75, 6.5};
            for (int i = 0; i < 4; i++) {
                double[] at = see(cx + offsets[i], side * 13.04, 49.9);
                if (at != null) out.put(json("fID", firstId + i, "tx", at[0], "ty", at[1]));
            }
        }

        private JSONArray pollen() {
            JSONArray out = new JSONArray();
            for (double[] b : balls) {
                double[] at = see(b[0], b[1], 1.4);
                double distance = Math.hypot(b[0] - x, b[1] - y) - 6;
                if (at == null || distance < 3 || distance > 60) continue;
                double wide = Math.toDegrees(Math.atan(BALL_SIZE / distance)) / 48;
                out.put(json("class", "pollen", "conf", 0.9, "tx", at[0], "ty", at[1], "ta", wide * wide));
            }
            return out;
        }
    }
}
