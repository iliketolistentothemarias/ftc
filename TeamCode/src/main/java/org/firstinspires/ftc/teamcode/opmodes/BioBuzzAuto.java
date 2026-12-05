package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.config.FieldPoses;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.control.Assist;
import org.firstinspires.ftc.teamcode.control.PoseController;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Buttons;
import org.firstinspires.ftc.teamcode.util.Pose2d;
import org.firstinspires.ftc.teamcode.util.PoseStorage;
import org.firstinspires.ftc.teamcode.vision.PollenTracker;
import org.firstinspires.ftc.teamcode.vision.Vision;

/**
 * BIOBUZZ 30-second AUTO.
 *
 *  1. Drive off the wall to the launch spot (LEAVE, 3 pts) while the flywheel spins up.
 *  2. Aim at our upward CELL with the AprilTags under it and launch the 4 pre-loaded POLLEN
 *     (2 pts each while in the CELL; enough weight TIPS the HIVE = 20 pts).
 *  3. If there is time: drive to the search spot, find POLLEN with the neural detector,
 *     chase and intake up to 4 (G407), never crossing the center line (G402).
 *  4. Come back, aim, launch again.
 *  5. At AUTO_PARK_DEADLINE_S, drop everything and PARK in our LOADING ZONE (5 pts).
 *
 * During INIT, gamepad 1 picks the options (shown on the Driver Station):
 *   dpad up/down = start position, dpad left/right = start delay, X = pollen hunt on/off,
 *   Y = park on/off.
 */
public abstract class BioBuzzAuto extends LinearOpMode {

    protected abstract Alliance alliance();

    /** Latest time we still start a pollen hunt (it needs ~10 s to hunt, return and launch). */
    static final double HUNT_LATEST_START_S = 14.0;
    /** Head back to launch by this time no matter how many we have. */
    static final double HUNT_RETURN_BY_S = RobotConfig.AUTO_PARK_DEADLINE_S - 8.0;

    enum State { DELAY, DRIVE_TO_LAUNCH, AIM, FIRE, GO_SEARCH, HUNT, PUSH_IN, RETURN_TO_LAUNCH, PARK, DONE }

    private State state;
    private boolean stateStarted;
    private final ElapsedTime stateTimer = new ElapsedTime();

    private void go(State next) {
        RobotLog.ii("BioBuzzAuto", "%s -> %s", state, next);
        state = next;
        stateStarted = false;
        stateTimer.reset();
    }

    @Override
    public void runOpMode() {
        Alliance alliance = alliance();
        Robot robot = new Robot(hardwareMap);
        Buttons pad = new Buttons(gamepad1);

        // ------------------------------------------------------------ INIT: pick options
        FieldPoses.Start start = FieldPoses.Start.HIVE_SIDE;
        int delaySeconds = 0;
        boolean hunt = true, park = true;

        while (opModeInInit()) {
            pad.update();
            FieldPoses.Start[] starts = FieldPoses.Start.values();
            if (pad.up()) start = starts[(start.ordinal() + 1) % starts.length];
            if (pad.down()) start = starts[(start.ordinal() + starts.length - 1) % starts.length];
            if (pad.right()) delaySeconds = Math.min(15, delaySeconds + 1);
            if (pad.left()) delaySeconds = Math.max(0, delaySeconds - 1);
            if (pad.x()) hunt = !hunt;
            if (pad.y()) park = !park;

            robot.update();
            robot.odometry.setPose(alliance.fromRed(start.redPose));
            Vision.HiveTarget hive = robot.vision.updateHive(alliance);

            telemetry.addLine("=== BIOBUZZ AUTO - " + alliance + " ===");
            telemetry.addData("Start (dpad up/down)", start.label);
            telemetry.addData("Delay (dpad left/right)", "%d s", delaySeconds);
            telemetry.addData("Pollen hunt (X)", !robot.vision.present() ? "off (no Limelight)" : hunt ? "ON" : "off");
            telemetry.addData("Park (Y)", park ? "ON" : "off");
            telemetry.addData("Hive tags seen", hive == null ? "none" : hive.tagCount + " (tx " + String.format("%.1f", hive.tx) + ")");
            telemetry.addLine("Robot must touch the wall and hold exactly 4 POLLEN.");
            robot.addTelemetry(telemetry);
            telemetry.update();
        }
        if (isStopRequested()) {
            robot.stopAll();
            robot.vision.stop();
            return;
        }

        // ------------------------------------------------------------ RUN
        ElapsedTime match = new ElapsedTime();
        Pose2d launch = alliance.fromRed(FieldPoses.LAUNCH);
        Pose2d search = alliance.fromRed(FieldPoses.POLLEN_SEARCH);
        Pose2d parkPose = alliance.fromRed(FieldPoses.PARK);

        int ballsOnBoard = RobotConfig.MAX_CONTROLLED; // the 4 pre-loads
        int volleys = 0;
        robot.launcher.spinUp();
        state = null;
        go(delaySeconds > 0 ? State.DELAY : State.DRIVE_TO_LAUNCH);

        while (opModeIsActive()) {
            robot.update();
            Pose2d pose = robot.pose();
            double t = match.seconds();

            // Hard deadline: always get the PARK points.
            if (park && t >= RobotConfig.AUTO_PARK_DEADLINE_S && state != State.PARK && state != State.DONE) {
                go(State.PARK);
            }

            switch (state) {
                case DELAY:
                    robot.drive.stop();
                    if (stateTimer.seconds() >= delaySeconds) go(State.DRIVE_TO_LAUNCH);
                    break;

                case DRIVE_TO_LAUNCH:
                    robot.launcher.spinUp();
                    robot.vision.setMode(Vision.Mode.APRILTAG);
                    if (PoseController.driveTo(robot.drive, pose, launch, RobotConfig.MOVE_MAX_POWER)
                            || stateTimer.seconds() > 4.0) {
                        go(State.AIM);
                    }
                    break;

                case AIM: {
                    Assist.Command aim = Assist.aimAtHive(robot.vision.updateHive(alliance));
                    if (aim == null) {
                        // No tags: hold the planned launch pose from odometry.
                        boolean there = PoseController.driveTo(robot.drive, pose, launch, 0.4);
                        if (there && stateTimer.seconds() > 0.6) go(State.FIRE);
                    } else {
                        robot.drive.drive(0, 0, aim.turn);
                        if (aim.arrived && stateTimer.seconds() > 0.15) go(State.FIRE);
                    }
                    if (stateTimer.seconds() > 1.5) go(State.FIRE); // never burn AUTO time aiming
                    break;
                }

                case FIRE:
                    robot.drive.stop();
                    if (!stateStarted) {
                        robot.launcher.startBurst(ballsOnBoard);
                        stateStarted = true;
                    }
                    if (robot.launcher.updateBurst(robot.intake) || stateTimer.seconds() > 5.0) {
                        volleys++;
                        ballsOnBoard = 0;
                        // No Limelight = no pollen hunt (the robot would just spin looking for balls).
                        if (hunt && robot.vision.present() && t < HUNT_LATEST_START_S) {
                            go(State.GO_SEARCH);
                        } else {
                            go(park ? State.PARK : State.DONE);
                        }
                    }
                    break;

                case GO_SEARCH: {
                    robot.launcher.stop(); // save battery while hunting
                    robot.intake.in();
                    PollenTracker.Target seen = robot.vision.updatePollen();
                    boolean there = PoseController.driveTo(robot.drive, pose, search, RobotConfig.MOVE_MAX_POWER);
                    if ((seen != null && stateTimer.seconds() > 0.5) || there || stateTimer.seconds() > 3.5) {
                        go(State.HUNT);
                    }
                    break;
                }

                case HUNT: {
                    robot.intake.in();
                    boolean full = ballsOnBoard >= RobotConfig.MAX_CONTROLLED;
                    boolean outOfTime = t >= HUNT_RETURN_BY_S;
                    boolean unsafe = !alliance.safelyOnOurSide(pose);
                    if (full || outOfTime || unsafe) {
                        go(ballsOnBoard > 0 ? State.RETURN_TO_LAUNCH : (park ? State.PARK : State.DONE));
                        break;
                    }
                    Assist.Command cmd = Assist.chasePollen(robot.vision.updatePollen());
                    if (cmd == null) {
                        robot.drive.drive(0, 0, 0.25);     // nothing seen: slowly turn to look around
                    } else if (cmd.arrived) {
                        go(State.PUSH_IN);
                    } else {
                        robot.drive.drive(cmd.forward, 0, cmd.turn);
                    }
                    break;
                }

                case PUSH_IN:
                    // Ball is at the intake: roll over it so the intake grabs it.
                    robot.intake.in();
                    robot.drive.drive(0.25, 0, 0);
                    if (stateTimer.seconds() > 0.5) {
                        ballsOnBoard++;
                        robot.vision.pollen.reset();
                        go(State.HUNT);
                    }
                    break;

                case RETURN_TO_LAUNCH:
                    robot.intake.set(0.2);          // keep balls from rolling out
                    robot.launcher.spinUp();
                    robot.vision.setMode(Vision.Mode.APRILTAG);
                    if (PoseController.driveTo(robot.drive, pose, launch, RobotConfig.MOVE_MAX_POWER)
                            || stateTimer.seconds() > 4.0) {
                        robot.intake.stop();
                        go(State.AIM);
                    }
                    break;

                case PARK:
                    robot.launcher.stop();
                    robot.intake.stop();
                    if (!park || PoseController.driveTo(robot.drive, pose, parkPose, RobotConfig.MOVE_MAX_POWER)) {
                        go(State.DONE);
                    }
                    break;

                case DONE:
                default:
                    robot.stopAll();
                    break;
            }

            telemetry.addData("State", "%s  (%.1f s)", state, t);
            telemetry.addData("Balls on board", ballsOnBoard);
            telemetry.addData("Volleys", volleys);
            robot.addTelemetry(telemetry);
            telemetry.update();
        }

        // G403: motionless between AUTO and TELEOP. Hand our position to TELEOP.
        PoseStorage.save(robot.pose(), alliance);
        robot.stopAll();
        robot.vision.stop();
    }
}
