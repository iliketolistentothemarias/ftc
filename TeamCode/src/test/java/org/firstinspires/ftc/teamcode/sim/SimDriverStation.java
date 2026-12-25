package org.firstinspires.ftc.teamcode.sim;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.lang.reflect.Field;
import java.util.ArrayList;
import java.util.List;

/** Presses INIT, START and STOP on an OpMode, like the Driver Station does. */
class SimDriverStation {
    final LinearOpMode opMode;
    private final Thread thread;
    private volatile Throwable crash;
    private final List<String> building = new ArrayList<>();
    private volatile List<String> screen = new ArrayList<>();
    /** Everything AutoActions reported, in order. */
    final List<String> notes = new ArrayList<>();
    /** Put in front of every note, for example the match time. */
    java.util.function.Supplier<String> clock = () -> "";

    /** In real time. */
    SimDriverStation(LinearOpMode opMode, HardwareMap hardware) { this(opMode, hardware, false, 1); }

    /** @param fast see SimClock. Only one fast match at a time. */
    SimDriverStation(LinearOpMode opMode, HardwareMap hardware, boolean fast, long seed) {
        SimClock.use(fast, seed);
        this.opMode = opMode;
        opMode.hardwareMap = hardware;
        opMode.gamepad1 = new Gamepad();
        opMode.gamepad2 = new Gamepad();
        opMode.telemetry = SimRobot.fake(Telemetry.class, (name, a) -> {
            if (name.equals("addLine") && a != null) building.add(String.valueOf(a[0]));
            if (name.equals("addData")) {
                if (a[0].equals("Before") && (notes.isEmpty() || !notes.get(notes.size() - 1).endsWith((String) a[1]))) notes.add(clock.get() + a[1]);
                building.add(a[0] + ": " + (a.length > 2 ? String.format((String) a[1], (Object[]) a[2]) : a[1]));
            }
            if (name.equals("update")) {
                screen = new ArrayList<>(building);
                building.clear();
                try { if (SimClock.isFast()) SimClock.loopDone(); else Thread.sleep(15); } catch (InterruptedException e) { Thread.currentThread().interrupt(); } // loop time
                return true;
            }
            return null;
        });
        thread = new Thread(() -> {
            try { opMode.runOpMode(); } catch (Throwable t) { crash = t; }
        });
    }

    void init(double seconds) { thread.start(); run(seconds); }
    void start() { set("isStarted"); }

    /** Let it run, failing the test at once if the OpMode crashes. */
    void run(double seconds) {
        if (SimClock.isFast()) {
            try { SimClock.run(seconds, thread); } catch (InterruptedException e) { throw new AssertionError(e); }
            check();
            return;
        }
        long end = System.nanoTime() + (long) (seconds * 1e9);
        while (System.nanoTime() < end && thread.isAlive()) sleep(5);
        check();
    }

    void stop() {
        set("stopRequested");
        SimClock.letGo();
        try { thread.join(1000); } catch (InterruptedException e) { throw new AssertionError(e); }
        check();
        if (thread.isAlive()) throw new AssertionError("Did not stop within 1 s. The real Driver Station would crash the app.");
    }

    String screen() { return String.join("\n", screen); }

    private void check() {
        if (crash != null) throw new AssertionError(opMode.getClass().getSimpleName() + " crashed\n" + screen(), crash);
    }

    private void set(String flag) {
        try {
            Field f = Class.forName("com.qualcomm.robotcore.eventloop.opmode.OpModeInternal").getDeclaredField(flag);
            f.setAccessible(true);
            f.setBoolean(opMode, true);
        } catch (ReflectiveOperationException e) { throw new AssertionError(e); }
        // waitForStart() sleeps on this lock; wake it the way the SDK does.
        try {
            Field f = LinearOpMode.class.getDeclaredField("runningNotifier");
            f.setAccessible(true);
            Object lock = f.get(opMode);
            synchronized (lock) { lock.notifyAll(); }
        } catch (ReflectiveOperationException e) { throw new AssertionError(e); }
    }

    static void sleep(long ms) {
        try { Thread.sleep(ms); } catch (InterruptedException e) { throw new AssertionError(e); }
    }
}
