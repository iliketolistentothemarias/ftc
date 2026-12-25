package org.firstinspires.ftc.teamcode.brain;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.util.Pose2d;

/**
 * Aims and launches by itself, in AUTO and in TELEOP. Every loop:
 *   1. aim()    works out the shot from where the robot is and how it moves, and sets the launcher speed.
 *               It returns the turn power that points the launcher at the CELL.
 *   2. launch() feeds a ball only when EVERYTHING is right: the CELL is up, the chance is good, the
 *               robot points the right way, is steady, and the wheel is at speed.
 */
public class AutoLauncher {
    private static final double LOOK_AHEAD_S = 0.10; // the ball leaves a moment after we decide

    private final Robot robot;
    private final HiveTracker hive;
    private final ShotPlanner planner;

    private ShotPlanner.Shot shot;
    private String waitingFor = "";
    private double headingError = 0;
    private int counted = 0;
    private boolean empty = false;
    /** Percent faster (+) or slower (-) than calculated. The operator can change it during a match. */
    public double trimPercent = 0;
    /** Only launch when the chance of scoring is at least this. */
    public double minChance = RobotConfig.LAUNCH_MIN_CHANCE;

    private double fedWithoutBall = 0;
    private final ElapsedTime loop = new ElapsedTime();

    public AutoLauncher(Robot robot, HiveTracker hive, ShotPlanner planner) {
        this.robot = robot;
        this.hive = hive;
        this.planner = planner;
        counted = robot.launcher.launched();
    }

    public ShotPlanner.Shot shot() { return shot; }
    /** Why it is not launching right now. "" = it is. */
    public String waitingFor() { return waitingFor; }
    /** It fed for a while and no ball came out. */
    public boolean empty() { return empty; }

    /** New balls on board (or at least we think so). */
    public void loaded() {
        empty = false;
        fedWithoutBall = 0;
    }

    /** Work out the shot. Call this every loop, also while driving, so the wheel is ready on arrival. */
    public ShotPlanner.Shot update(boolean spin) {
        Pose2d p = robot.pose();
        Pose2d soon = Pose2d.ofRadians(p.x + robot.vx() * LOOK_AHEAD_S, p.y + robot.vy() * LOOK_AHEAD_S, p.heading);
        shot = planner.solve(soon, robot.vx(), robot.vy(), hive.up());
        headingError = Pose2d.wrap(shot.heading + hive.aimCorrection() - p.heading);
        if (spin) robot.launcher.setRpm(Math.min(RobotConfig.LAUNCH_MAX_RPM, shot.rpm * (1 + trimPercent / 100)));

        int now = robot.launcher.launched();
        for (; counted < now; counted++) {
            hive.shot();
            fedWithoutBall = 0;
        }
        double dt = Math.min(0.1, loop.seconds());
        loop.reset();
        if (robot.launcher.feeding()) fedWithoutBall += dt;
        if (fedWithoutBall > RobotConfig.EMPTY_AFTER_SECONDS) empty = true;
        return shot;
    }

    /** Turn power that points the launcher at the raised CELL. */
    public double aimTurn() { return Navigator.turnPower(headingError, robot.turnRate()); }

    /** Heading to drive with so that we arrive already aimed. */
    public double aimHeading() { return shot.heading + hive.aimCorrection(); }

    /** Feed a ball if everything is right, otherwise hold it. Returns true while feeding. */
    public boolean launch() {
        waitingFor = whatIsMissing();
        if (!waitingFor.isEmpty()) {
            hold();
            return false;
        }
        robot.launcher.feedOn();
        robot.intake.transfer();
        return true;
    }

    /** Stop feeding. */
    public void hold() {
        if (robot.launcher.feeding()) robot.intake.stop();
        robot.launcher.feedOff();
    }

    private String whatIsMissing() {
        if (!hive.sure()) return "the HIVE is TIPPING";
        if (shot.chance < minChance) return shot.advice.isEmpty() ? "a better spot" : shot.advice;
        if (Math.abs(headingError) > shot.tolerance) return "aiming";
        if (Math.hypot(robot.vx(), robot.vy()) > RobotConfig.LAUNCH_MAX_DRIVE_SPEED) return "slow down";
        if (Math.abs(Math.toDegrees(robot.turnRate())) > RobotConfig.LAUNCH_MAX_TURN_SPEED) return "aiming";
        if (!robot.launcher.atSpeed()) return "launcher speeding up";
        return "";
    }
}
