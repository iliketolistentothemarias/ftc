package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.auto.AutoActions;
import org.firstinspires.ftc.teamcode.auto.AutoActions.Result;
import org.firstinspires.ftc.teamcode.auto.AutoMenu;
import org.firstinspires.ftc.teamcode.config.FieldPoses;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Buttons;
import org.firstinspires.ftc.teamcode.util.Pose2d;
import org.firstinspires.ftc.teamcode.util.PoseStorage;
import org.firstinspires.ftc.teamcode.vision.Vision;

/**
 * BIOBUZZ 30-second AUTO. Read runAuto() from top to bottom: that is what the robot does.
 *
 *   1. Drive off the wall to the launch spot (LEAVE).
 *   2. Launch the 4 pre-loaded POLLEN into our upward CELL.
 *   3. If there is a camera: collect up to 4 more POLLEN, come back and launch them. Repeat while there is time.
 *   4. PARK in our LOADING ZONE. At AUTO_PARK_DEADLINE_S it always drops everything and does this.
 *
 * The INIT choices are in AutoMenu. The individual moves are in AutoActions.
 */
public abstract class BioBuzzAuto extends LinearOpMode {

    protected abstract Alliance alliance();

    private static final int PRELOADED_BALLS = 4;
    /** Do not start collecting after this time: collect + return + launch needs about 10 s. */
    private static final double LAST_COLLECT_START_S = 14.0;
    /** Head back to the launch spot by this time, however many balls we have. */
    private static final double COLLECT_UNTIL_S = RobotConfig.AUTO_PARK_DEADLINE_S - 8.0;
    private static final double DRIVE_TIMEOUT_S = 4.0;

    private Robot robot;
    private AutoActions auto;
    private final AutoMenu menu = new AutoMenu();
    private int ballsOnBoard = PRELOADED_BALLS;

    @Override
    public void runOpMode() {
        robot = new Robot(hardwareMap);
        auto = new AutoActions(this, robot, alliance());

        chooseOptions();
        if (opModeIsActive()) runAuto();

        // G403: hold still between AUTO and TELEOP, and tell TELEOP where we ended up.
        robot.stopAll();
        robot.vision.stop();
        PoseStorage.save(robot.pose(), alliance());
    }

    private void runAuto() {
        Pose2d launchSpot = alliance().fromRed(FieldPoses.LAUNCH);
        Pose2d searchSpot = alliance().fromRed(FieldPoses.POLLEN_SEARCH);
        Pose2d parkSpot = alliance().fromRed(FieldPoses.PARK);

        auto.startClock();
        if (menu.park) auto.stopAt(RobotConfig.AUTO_PARK_DEADLINE_S);
        auto.waitSeconds(menu.delaySeconds);

        driveAndLaunch(launchSpot);

        while (menu.collectMore && robot.vision.present() && ballsOnBoard == 0
                && auto.seconds() < LAST_COLLECT_START_S) {
            robot.launcher.stop(); // save battery
            auto.driveTo("search spot", searchSpot, RobotConfig.MOVE_MAX_POWER, DRIVE_TIMEOUT_S);
            ballsOnBoard = auto.collectPollen(RobotConfig.MAX_CONTROLLED, COLLECT_UNTIL_S);
            if (ballsOnBoard == 0) break; // nothing there: go park
            driveAndLaunch(launchSpot);
        }

        robot.launcher.stop();
        robot.intake.stop();
        if (menu.park) {
            auto.clearStopAt();
            auto.driveTo("PARK", parkSpot, RobotConfig.MOVE_MAX_POWER, 30);
        }
    }

    /** Drive to the launch spot, aim, and launch everything on board. Keeps the balls if it can't line up. */
    private void driveAndLaunch(Pose2d launchSpot) {
        robot.launcher.spinUp(); // gets up to speed while we drive
        robot.vision.setMode(Vision.Mode.APRILTAG);
        auto.driveTo("launch spot", launchSpot, RobotConfig.MOVE_MAX_POWER, DRIVE_TIMEOUT_S);
        if (auto.aimAtHive(launchSpot) == Result.DONE) {
            auto.launch(ballsOnBoard);
            ballsOnBoard = 0;
        }
    }

    /** Runs during INIT, until START is pressed. */
    private void chooseOptions() {
        Buttons pad = new Buttons(gamepad1);
        while (opModeInInit()) {
            pad.update();
            menu.update(pad);
            robot.update();
            robot.odometry.setPose(alliance().fromRed(menu.start.redPose));
            Vision.HiveTarget hive = robot.vision.updateHive(alliance());

            telemetry.addLine("=== BIOBUZZ AUTO - " + alliance() + " ===");
            menu.show(telemetry, robot.vision.present());
            telemetry.addData("Hive tags seen", hive == null ? "none" : hive.tagCount);
            telemetry.addLine("Robot must touch the wall and hold exactly 4 POLLEN.");
            robot.addTelemetry(telemetry);
            telemetry.update();
        }
    }
}
