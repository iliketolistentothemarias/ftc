package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.brain.Autopilot;
import org.firstinspires.ftc.teamcode.brain.Brain;
import org.firstinspires.ftc.teamcode.brain.Navigator;
import org.firstinspires.ftc.teamcode.config.Field;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.control.Assist;
import org.firstinspires.ftc.teamcode.control.PoseController;
import org.firstinspires.ftc.teamcode.dashboard.Dashboard;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Pose2d;
import org.firstinspires.ftc.teamcode.vision.PollenTracker;

import java.util.function.BooleanSupplier;

/**
 * The building blocks of AUTO. Each method does ONE thing, waits until it is finished, and stops
 * the wheels. In BioBuzzAuto the Brain decides which one comes next, and "Test 10: Auto Steps"
 * runs them one at a time.
 *
 * Every action has a time limit, and every action ends right away when:
 *   - STOP is pressed,
 *   - stopWhen() says so (used to always leave time to PARK), or
 *   - the cancelWhen() button is pressed (used by the tests).
 */
public class AutoActions {
    public enum Result {
        /** Finished what it was asked to do. */
        DONE,
        /** Took too long and gave up. */
        TIMED_OUT,
        /** Interrupted by STOP, stopWhen() or the cancel button. */
        STOPPED
    }

    private static final double LAUNCH_TIMEOUT_S = 8.0, DRIVE_TIMEOUT_S = 6.0;
    /** Gentle push that keeps the intake in the FLOWER. */
    private static final double PUSH_SPEED = 7;
    /** This close to a FLOWER the intake starts. */
    private static final double INTAKE_ON_IN = 2.5;
    /** Did the intake run during the last collectFrom()? Then we may hold balls, even if it did not finish. */
    public boolean collecting = false;

    private final LinearOpMode opMode;
    private final Robot robot;
    private final Alliance alliance;

    private final ElapsedTime clock = new ElapsedTime();
    private BooleanSupplier stopWhen = () -> false;
    private Autopilot pilot;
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

    /** As soon as this is true, every action ends right away. */
    public void stopWhen(BooleanSupplier when) { stopWhen = when; }

    public boolean mustStop() { return stopWhen.getAsBoolean() || cancel.getAsBoolean(); }

    /** Needed for the fast actions: fastDrive, launchFrom, collectFrom and waitForTip. */
    public void use(Autopilot pilot) { this.pilot = pilot; }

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

    // ------------------------------------------------------------------ fast actions (with the Autopilot)
    /** Drive there at full speed, around the HIVE. */
    public Result fastDrive(String name, Pose2d target, double timeoutS) {
        String action = "Drive to " + name;
        ElapsedTime timer = new ElapsedTime();
        Dashboard.setTarget(target);
        while (running(action)) {
            if (pilot.driver.driveTo(target, 1.0)) return finish(action, Result.DONE);
            if (timer.seconds() > timeoutS) return finish(action, Result.TIMED_OUT);
        }
        return finish(action, Result.STOPPED);
    }

    /**
     * Drive toward this spot while aiming, and launch as soon as every shot is good, even before we are
     * all the way there. Ends when the balls are gone, or when the HIVE should TIP.
     */
    public Result launchFrom(Pose2d spot, int balls) {
        String action = "Launch " + balls;
        ElapsedTime timer = new ElapsedTime();
        int goal = robot.launcher.launched() + balls;
        pilot.spin = true;
        pilot.launcher.loaded();
        robot.intake.stop();
        Dashboard.setTarget(spot);
        boolean started = false;
        Pose2d holdAt = null;
        Field.Side cell = pilot.hive.up();
        while (running(action)) {
            if (robot.launcher.launched() >= goal || pilot.launcher.empty()) return finish(action, Result.DONE);
            if (pilot.hive.up() != cell) return finish(action + ": the HIVE turned", Result.STOPPED);
            if (timer.seconds() > LAUNCH_TIMEOUT_S) return finish(action, Result.TIMED_OUT);
            // Picky while there is time, then take what we get.
            pilot.launcher.minChance = timer.seconds() < 3 ? 0.85 : RobotConfig.LAUNCH_MIN_CHANCE;
            started |= pilot.launcher.launch();
            Pose2d drivingTo = spot;
            if (started) { // stay where the shots are good
                if (holdAt == null) holdAt = robot.pose();
                drivingTo = holdAt;
            }
            pilot.driver.driveTo(drivingTo.withHeading(pilot.launcher.aimHeading()), 1.5);
            if (robot.pose().distanceTo(drivingTo) < 1.5) robot.drive.drive(0, 0, pilot.launcher.aimTurn());
        }
        return finish(action, Result.STOPPED);
    }

    /** Stay aimed until the HIVE TIPS, or until it is clear that it did not. */
    public Result waitForTip() {
        ElapsedTime timer = new ElapsedTime();
        while (running("Watching the HIVE")) {
            if (pilot.hive.ballsToTip() > 0) return finish("TIP check", Result.DONE);
            if (timer.seconds() > 2.0) return finish("TIP check", Result.TIMED_OUT);
            robot.drive.drive(0, 0, pilot.launcher.aimTurn());
        }
        return finish("TIP check", Result.STOPPED);
    }

    /** Line up with a FLOWER or the GARDEN, drive in with the intake running, and wait for the POLLEN. */
    public Result collectFrom(Brain.Source source, int room) {
        String action = "Collect from " + source.name;
        ElapsedTime timer = new ElapsedTime();
        ElapsedTime sinceLinedUp = new ElapsedTime(), moving = new ElapsedTime(), inside = new ElapsedTime();
        pilot.spin = false; // save battery. It speeds up again on the way to the launch spot
        robot.launcher.stop();
        boolean linedUp = false, docked = false;
        collecting = false;
        int before = robot.intake.taken();
        Dashboard.setTarget(source.dock);
        while (running(action)) {
            if (!linedUp) {
                linedUp = pilot.driver.driveTo(source.approach, 2.5, true);
                sinceLinedUp.reset();
            } else if (!docked) {
                docked = pilot.driver.driveTo(source.dock, 1.2);
                inside.reset();
            } else {
                double h = source.dock.heading;
                pilot.driver.push(PUSH_SPEED * Math.cos(h), PUSH_SPEED * Math.sin(h),
                        Navigator.turnPower(Pose2d.wrap(h - robot.pose().heading), robot.turnRate()));
                if (inside.seconds() >= source.seconds) {
                    robot.intake.stop();
                    return finish(action, Result.DONE);
                }
            }
            // G407: a ball that missed may lie in front of a FLOWER. Start the intake late so we don't sweep it up too.
            boolean full = robot.intake.counts() && robot.intake.taken() - before >= room;
            boolean near = source.onFloor || docked || robot.pose().distanceTo(source.dock) < INTAKE_ON_IN;
            if (linedUp && near && !full) {
                robot.intake.in();
                collecting = true;
            } else {
                robot.intake.stop();
            }
            if (full) return finish(action, Result.DONE);
            // Pushing but not moving: we touch the wall or another robot, or our position is a bit off. Go on from here.
            if (Math.hypot(robot.vx(), robot.vy()) > 3) moving.reset();
            boolean stuck = moving.seconds() > 0.5;
            if (!linedUp) {
                if (stuck && robot.pose().distanceTo(source.approach) < 6) linedUp = true;
            } else if (!docked && robot.pose().distanceTo(source.dock) < 7
                    && (stuck || sinceLinedUp.seconds() > 1.5)) {
                docked = true;
            }
            if (timer.seconds() > DRIVE_TIMEOUT_S + source.seconds) {
                robot.intake.stop();
                return finish(action, Result.TIMED_OUT);
            }
        }
        robot.intake.stop();
        return finish(action, Result.STOPPED);
    }

    // ------------------------------------------------------------------ with the camera on the floor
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
    /** The top of every action's loop: false when it must end, otherwise reads all sensors. */
    private boolean running(String action) {
        if (!opMode.opModeIsActive() || mustStop()) return false;
        robot.update();
        if (pilot != null) pilot.update();
        opMode.telemetry.addData("Now", "%s  (%.1f s)", action, seconds());
        opMode.telemetry.addData("Before", lastResult);
        if (pilot != null) {
            opMode.telemetry.addData("Plan", pilot.brain.planText());
            opMode.telemetry.addData("Raised CELL", pilot.hive.up() + ", TIPS after " + pilot.hive.ballsToTip() + " more");
        }
        robot.addTelemetry(opMode.telemetry);
        opMode.telemetry.update();
        return true;
    }

    private Result finish(String action, Result result) {
        robot.drive.stop();
        Dashboard.setTarget(null);
        if (action.startsWith("Launch")) { // never leave the feeder running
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
