package com.qualcomm.robotcore.util;

import org.firstinspires.ftc.teamcode.sim.SimClock;

import java.util.concurrent.TimeUnit;

/** Stands in for the SDK's timer while testing, so a pretend match can run faster than real time. */
public class ElapsedTime {
    public enum Resolution { SECONDS, MILLISECONDS }
    public static final long SECOND_IN_NANO = 1000000000;
    public static final long MILLIS_IN_NANO = 1000000;

    protected volatile long nsStartTime;
    protected final double resolution;

    public ElapsedTime() { this(Resolution.SECONDS); }
    public ElapsedTime(long startTime) { this(Resolution.SECONDS); nsStartTime = startTime; }
    public ElapsedTime(Resolution resolution) {
        this.resolution = resolution == Resolution.SECONDS ? SECOND_IN_NANO : MILLIS_IN_NANO;
        reset();
    }

    protected long nsNow() { return SimClock.nanos(); }
    public long now(TimeUnit unit) { return unit.convert(nsNow(), TimeUnit.NANOSECONDS); }
    public void reset() { nsStartTime = nsNow(); }
    public double startTime() { return nsStartTime / resolution; }
    public long startTimeNanoseconds() { return nsStartTime; }
    public double time() { return (nsNow() - nsStartTime) / resolution; }
    public long time(TimeUnit unit) { return unit.convert(nanoseconds(), TimeUnit.NANOSECONDS); }
    public double seconds() { return nanoseconds() / (double) SECOND_IN_NANO; }
    public double milliseconds() { return seconds() * 1000; }
    public long nanoseconds() { return nsNow() - nsStartTime; }
    public Resolution getResolution() { return resolution == SECOND_IN_NANO ? Resolution.SECONDS : Resolution.MILLISECONDS; }
    public void log(String label) {}
    @Override public String toString() { return String.format("%1.4f", time()); }
}
