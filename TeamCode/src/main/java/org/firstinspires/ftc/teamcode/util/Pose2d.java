package org.firstinspires.ftc.teamcode.util;

import java.util.Locale;

/**
 * A robot position on the field. x and y in inches, heading in RADIANS internally.
 * The constructor takes heading in DEGREES so field poses are easy to type.
 */
public final class Pose2d {
    public final double x, y, heading;

    /** @param headingDeg heading in degrees */
    public Pose2d(double x, double y, double headingDeg) {
        this(x, y, Math.toRadians(headingDeg), true);
    }

    private Pose2d(double x, double y, double headingRad, boolean radians) {
        this.x = x;
        this.y = y;
        this.heading = wrap(headingRad);
    }

    public static Pose2d ofRadians(double x, double y, double headingRad) {
        return new Pose2d(x, y, headingRad, true);
    }

    public double headingDeg() { return Math.toDegrees(heading); }

    public double distanceTo(Pose2d o) { return Math.hypot(o.x - x, o.y - y); }

    public Pose2d withHeading(double headingRad) { return ofRadians(x, y, headingRad); }

    /** Wrap an angle to (-pi, pi]. */
    public static double wrap(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a <= -Math.PI) a += 2 * Math.PI;
        return a;
    }

    @Override
    public String toString() {
        return String.format(Locale.US, "(%.1f, %.1f, %.1f°)", x, y, headingDeg());
    }
}
