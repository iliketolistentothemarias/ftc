package org.firstinspires.ftc.teamcode.sim;

import java.util.Random;

/**
 * The time in the pretend world. Normally the real time. In fast mode a match takes as long as the
 * computer needs to calculate it (about a second): every telemetry.update() is one robot loop of
 * around 20 ms, and the robot code waits there until the test lets it go on.
 */
public final class SimClock {
    private SimClock() {}

    private static final Object lock = new Object();
    private static volatile boolean fast = false;
    private static volatile long now = 1_000_000_000L;
    private static long allowed = 0;
    private static boolean free = true;
    private static Random random = new Random(1);

    public static long nanos() { return fast ? now : System.nanoTime(); }

    static void use(boolean fastMode, long seed) {
        synchronized (lock) {
            fast = fastMode;
            random = new Random(seed);
            allowed = now;
            free = false;
        }
    }

    static boolean isFast() { return fast; }

    /** Called by the robot code's thread: one loop is over. */
    static void loopDone() throws InterruptedException {
        synchronized (lock) {
            now += (long) ((16 + Math.abs(random.nextGaussian()) * 8) * 1e6);
            lock.notifyAll();
            while (now >= allowed && !free) lock.wait();
        }
    }

    /** Called by the test: let the robot code run for this long. */
    static void run(double seconds, Thread robotCode) throws InterruptedException {
        synchronized (lock) {
            allowed += (long) (seconds * 1e9);
            lock.notifyAll();
            long seen = now, seenAt = System.nanoTime();
            while (now < allowed && robotCode.isAlive()) {
                lock.wait(5);
                if (now != seen) { seen = now; seenAt = System.nanoTime(); }
                // The program waits for something else (waitForStart) or is finished: skip ahead.
                if (System.nanoTime() - seenAt > 600_000_000L) break;
            }
            now = Math.max(now, allowed);
            allowed = Math.max(now, allowed);
        }
    }

    static void letGo() {
        synchronized (lock) {
            free = true;
            lock.notifyAll();
        }
    }
}
