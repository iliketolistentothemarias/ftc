package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.control.Assist;
import org.firstinspires.ftc.teamcode.control.PoseController;
import org.firstinspires.ftc.teamcode.dashboard.Dashboard;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Pose2d;
import org.firstinspires.ftc.teamcode.vision.PollenTracker;
import org.firstinspires.ftc.teamcode.vision.Vision;

import java.util.function.BooleanSupplier;

/**
 * The building blocks of AUTO. Each method does ONE thing, waits until it is finished, and stops
 * the wheels. A whole AUTO is just a list of these calls (see BioBuzzAuto), and
 * "Test 10: Auto Steps" runs them one at a time.
 *
 * Every action has a time limit, and every action ends right away when:
 *   - STOP is pressed,
 *   - the stopAt() time is reached (so there is always time left to PARK), or
 *   - the cancelWhen() button is pressed (used by the tests).
 */
public class AutoActions {
    public enum Result {
        /** Finished what it was asked to do. */
        DONE,
        /** Took too long and gave up. */
        TIMED_OUT,
        /** Interrupted by STOP, the stopAt() time or the cancel button. */
        STOPPED
    }

    private static final double AIM_TIMEOUT_S = 1.5;
    private static final double LAUNCH_TIMEOUT_S = 5.0;

    private final LinearOpMode opMode;
    private final Robot robot;
    private final Alliance alliance;

    private final ElapsedTime clock = new ElapsedTime();
    private double stopAtSeconds = Double.POSITIVE_INFINITY;
    private BooleanSupplier cancel = () -> false;
    private String lastResult = "";

    public AutoActions(LinearOpMode opMode, Robot robot, Alliance alliance) {
        this.opMode = opMode;
        this.robot = robot;
        this.alliance = alliance;
    }

    // ------------------------------------------------------------------ time
    /** Call once when the match starts. */
    public void startClock() { clock.reset(); }

    /** Seconds since startClock(). */
    public double seconds() { return clock.seconds(); }

    /** From this time on, every action ends right away. */
    public void stopAt(double seconds) { stopAtSeconds = seconds; }

    /** Lets actions run again after the stopAt() time (used for PARK). */
    public void clearStopAt() { stopAtSeconds = Double.POSITIVE_INFINITY; }

    public void cancelWhen(BooleanSupplier cancel) { this.cancel = cancel; }

    // ------------------------------------------------------------------ actions
    public Result waitSeconds(double seconds) {
        ElapsedTime timer = new ElapsedTime();
        while (running("Waiting")) {
            if (timer.seconds() >= seconds) return finish("Wait", Result.DONE);
        }
        return finish("Wait", Result.STOPPED);
    }

    /** Drive in a straight line to a spot on the field, turning on the way. */
    public Result driveTo(String name, Pose2d target, double maxPower, double timeoutS) {
        return driveTo(name, target, maxPower, timeoutS, () -> false);
    }

    /** Same, but also finishes as soon as `stopEarly` is true (for example: POLLEN in view). */
    public Result driveTo(String name, Pose2d target, double maxPower, double timeoutS, BooleanSupplier stopEarly) {
        String action = "Drive to " + name;
        ElapsedTime timer = new ElapsedTime();
        ElapsedTime onTarget = new ElapsedTime();
        Dashboard.setTarget(target);
        while (running(action)) {
            if (stopEarly.getAsBoolean()) return finish(action, Result.DONE);
            if (!PoseController.driveTo(robot.drive, robot.pose(), target, maxPower)) onTarget.reset();
            if (onTarget.seconds() >= RobotConfig.SETTLE_SECONDS) return finish(action, Result.DONE);
            if (timer.seconds() > timeoutS) return finish(action, Result.TIMED_OUT);
        }
        return finish(action, Result.STOPPED);
    }

    /**
     * Point at our upward CELL. Uses the AprilTags when the camera sees them, otherwise holds the
     * launch spot using odometry. DONE means it is safe to launch.
     */
    public Result aimAtHive(Pose2d launchSpot) {
        ElapsedTime timer = new ElapsedTime();
        ElapsedTime linedUp = new ElapsedTime();
        boolean sawTags = false;
        while (running("Aim at HIVE")) {
            Vision.HiveTarget hive = robot.vision.updateHive(alliance);
            Assist.Command aim = Assist.aimAtHive(hive);
            boolean ready;
            if (aim != null) {
                sawTags = true;
                robot.drive.drive(0, 0, aim.turn);
                ready = aim.arrived && closeTo(launchSpot);
            } else {
                boolean there = PoseController.driveTo(robot.drive, robot.pose(), launchSpot, 0.4);
                // With a camera, give it a moment to find the tags before trusting odometry alone.
                ready = there && (!robot.vision.present() || (!sawTags && timer.seconds() > 0.6));
            }
            if (!ready) linedUp.reset();
            if (linedUp.seconds() >= RobotConfig.SETTLE_SECONDS) return finish("Aim", Result.DONE);
            if (timer.seconds() > AIM_TIMEOUT_S) {
                // Not perfect, but launch anyway if we are about right.
                boolean closeEnough = closeTo(launchSpot) && facing(launchSpot);
                return finish("Aim", closeEnough ? Result.DONE : Result.TIMED_OUT);
            }
        }
        return finish("Aim", Result.STOPPED);
    }

    /** Launch this many balls. Balls are only fed while the launcher is up to speed. */
    public Result launch(int balls) {
        ElapsedTime timer = new ElapsedTime();
        robot.drive.stop();
        robot.launcher.startBurst(balls);
        while (running("Launch " + balls)) {
            if (robot.launcher.updateBurst(robot.intake)) return finish("Launch", Result.DONE);
            if (timer.seconds() > LAUNCH_TIMEOUT_S) return finish("Launch", Result.TIMED_OUT);
        }
        return finish("Launch", Result.STOPPED);
    }

    /**
     * Find POLLEN with the camera and drive over it with the intake running, up to `max` balls or
     * until the match clock reaches `untilSeconds`. Never goes near the center line (G402).
     *
     * G407: we may never hold more than 4. There is no ball sensor, so this counts on the safe side:
     * the intake only runs during a pickup, every ball within reach counts as picked up, and it
     * skips a pickup that could go over `max`. Returns the most balls it could be holding.
     */
    public int collectPollen(int max, double untilSeconds) {
        int collected = 0;
        boolean pickingUp = false;
        ElapsedTime pickup = new ElapsedTime();
        ElapsedTime sinceSeen = new ElapsedTime();
        robot.vision.pollen.reset();

        // A pickup that has started is always finished, even if it is the last one.
        while ((pickingUp || (collected < max && seconds() < untilSeconds))
                && running("Collect POLLEN " + collected + "/" + max)) {
            if (!alliance.safelyOnOurSide(robot.pose())) {
                note("Too close to the center line: stopped collecting");
                break;
            }

            if (pickingUp) { // roll over the ball so the intake grabs it
                robot.intake.in();
                robot.drive.drive(RobotConfig.PICKUP_POWER, 0, 0);
                if (pickup.seconds() > RobotConfig.PICKUP_SECONDS) {
                    robot.intake.stop();
                    pickingUp = false;
                    robot.vision.pollen.reset();
                    sinceSeen.reset();
                }
                continue;
            }

            PollenTracker.Target target = robot.vision.updatePollen();
            Assist.Command chase = Assist.chasePollen(target);
            if (chase == null) {
                if (sinceSeen.seconds() > RobotConfig.LOOK_AROUND_SECONDS) {
                    note("No POLLEN in view: gave up");
                    break;
                }
                robot.drive.drive(0, 0, RobotConfig.LOOK_AROUND_POWER);
            } else if (chase.arrived) {
                if (collected + target.inReach > max) {
                    note("Skipped a pile of " + target.inReach + ": it could put us over " + max);
                    break;
                }
                collected += target.inReach;
                pickingUp = true;
                pickup.reset();
            } else {
                sinceSeen.reset();
                robot.drive.drive(chase.forward, 0, chase.turn);
            }
        }
        robot.drive.stop();
        robot.intake.stop();
        note("Collected up to " + collected);
        return collected;
    }

    // ------------------------------------------------------------------ helpers
    private boolean closeTo(Pose2d spot) {
        return robot.pose().distanceTo(spot) <= RobotConfig.LAUNCH_SPOT_TOLERANCE_IN;
    }

    private boolean facing(Pose2d spot) {
        return Math.abs(Pose2d.wrap(robot.pose().heading - spot.heading))
                <= Math.toRadians(RobotConfig.LAUNCH_HEADING_TOLERANCE_DEG);
    }

    /** The top of every action's loop: false when it must end, otherwise reads all sensors. */
    private boolean running(String action) {
        if (!opMode.opModeIsActive() || cancel.getAsBoolean() || seconds() >= stopAtSeconds) return false;
        robot.update();
        opMode.telemetry.addData("Now", "%s  (%.1f s)", action, seconds());
        opMode.telemetry.addData("Before", lastResult);
        robot.addTelemetry(opMode.telemetry);
        opMode.telemetry.update();
        return true;
    }

    private Result finish(String action, Result result) {
        robot.drive.stop();
        Dashboard.setTarget(null);
        if (action.equals("Launch")) { // never leave the feeder running
            robot.launcher.feedOff();
            robot.intake.stop();
        }
        note(action + ": " + result);
        return result;
    }

    /** Shown on the Driver Station and saved in the robot log (tag "Auto"). */
    public void note(String text) {
        lastResult = text;
        Dashboard.event(text);
        RobotLog.ii("Auto", "%.1f s  %s  at %s", seconds(), text, robot.pose());
    }

    public String lastResult() { return lastResult; }
}
