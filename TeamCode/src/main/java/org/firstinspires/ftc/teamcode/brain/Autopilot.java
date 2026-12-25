package org.firstinspires.ftc.teamcode.brain;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.vision.Vision;

/**
 * All the smart parts together. AUTO and TELEOP both make one and call update() every loop.
 *
 *   hive      which CELL is up, how many balls until it TIPS        (HiveTracker)
 *   shots     distance -> heading, launcher speed, chance to score  (ShotPlanner)
 *   launcher  aims, and launches when everything is right           (AutoLauncher)
 *   driver    drives somewhere fast, around the HIVE                (Navigator)
 *   brain     decides what to do next                               (Brain)
 */
public class Autopilot {
    public final HiveTracker hive;
    public final ShotPlanner shots;
    public final AutoLauncher launcher;
    public final Navigator driver;
    public final Brain brain;
    /** Keep the launcher at the right speed for a shot from here. */
    public boolean spin = false;

    /** What CAMERA_TILT_DEG should be, if the position is right. NaN without tags. For Test 12. */
    public double cameraTilt = Double.NaN;
    private static final double CORRECT_EACH_LOOP = 0.08;

    private final Robot robot;
    private final Alliance alliance;
    private final boolean inAuto;

    /** @param inAuto stay on our own half (G402) */
    public Autopilot(Robot robot, Alliance alliance, boolean inAuto, boolean mayPark) {
        this.robot = robot;
        this.alliance = alliance;
        this.inAuto = inAuto;
        hive = new HiveTracker(alliance);
        shots = new ShotPlanner(alliance);
        launcher = new AutoLauncher(robot, hive, shots);
        driver = new Navigator(robot);
        if (inAuto) driver.stayOnSide(alliance == Alliance.RED ? -1 : 1);
        brain = new Brain(alliance, shots, inAuto, mayPark);
    }

    /** Call once per loop, after robot.update(). */
    public void update() {
        boolean lookingForPollen = robot.vision.getMode() == Vision.Mode.POLLEN;
        Vision.HiveView view = lookingForPollen ? null : robot.vision.lookAtHive(alliance);
        hive.update(robot.pose(), view);
        cameraTilt = hive.measuredTilt(robot.pose(), view);
        // Only in TELEOP: in 30 seconds odometry hardly drifts, and AUTO scored less with it.
        boolean steady = Math.hypot(robot.vx(), robot.vy()) < 20 && Math.abs(robot.turnRate()) < 0.5;
        double[] off = !inAuto && RobotConfig.CAMERA_CORRECTS_POSITION && steady ? hive.positionError(robot.pose(), view) : null;
        if (off != null) robot.correctPosition(off[0] * CORRECT_EACH_LOOP, off[1] * CORRECT_EACH_LOOP);
        launcher.update(spin);
    }
}
