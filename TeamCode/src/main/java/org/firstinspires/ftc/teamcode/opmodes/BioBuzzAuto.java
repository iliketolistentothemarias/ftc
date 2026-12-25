package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.auto.AutoActions;
import org.firstinspires.ftc.teamcode.auto.AutoMenu;
import org.firstinspires.ftc.teamcode.brain.Autopilot;
import org.firstinspires.ftc.teamcode.brain.Brain;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Buttons;
import org.firstinspires.ftc.teamcode.util.PoseStorage;

/**
 * BIOBUZZ 30-second AUTO. There is no fixed list of moves: the robot DECIDES.
 *
 *   think  -> Brain picks the plan worth the most points in the time that is left
 *   do     -> run only its first step (launch, collect or PARK)
 *   repeat -> think again with what really happened
 *
 * It always leaves in time to PARK, measured from where it is. The INIT choices are in AutoMenu, the
 * moves in AutoActions, the thinking in the brain folder.
 */
public abstract class BioBuzzAuto extends LinearOpMode {

    protected abstract Alliance alliance();

    private static final int PRELOADED_BALLS = 4;

    private Robot robot;
    private AutoActions auto;
    private Autopilot pilot;
    private final AutoMenu menu = new AutoMenu();
    private int onBoard = PRELOADED_BALLS;
    /** A TIP (20 points) that may cost us PARK (5 points). */
    private boolean goForTheTip = false;

    @Override
    public void runOpMode() {
        robot = new Robot(this);
        pilot = new Autopilot(robot, alliance(), true, true); // does the slow math before START
        chooseOptions();
        if (opModeIsActive()) runAuto();

        // G403: hold still between AUTO and TELEOP, and tell TELEOP what we know.
        robot.stopAll();
        robot.vision.stop();
        PoseStorage.save(robot.pose(), alliance(), pilot.hive.up(), pilot.hive.weight(), onBoard);
    }

    private void runAuto() {
        pilot.brain.mayPark = menu.park;
        menu.applyTo(pilot.brain);
        auto = new AutoActions(this, robot, alliance());
        auto.use(pilot);
        auto.startClock();
        auto.waitSeconds(menu.delaySeconds);

        if (menu.park) auto.stopWhen(() -> !goForTheTip && lateForPark());
        while (opModeIsActive()) {
            if (robot.odometry.pinpoint != null && !robot.odometry.usingPinpoint()) {
                // The pods failed. The wheels slip, so don't go near walls or FLOWERS: launch what we have and PARK.
                for (Brain.Source s : pilot.brain.sources) s.balls = 0;
            }
            Brain.Step step = pilot.brain.decide(situation());
            auto.note("Plan: " + pilot.brain.planText());
            if (step.kind == Brain.Kind.PARK) break;
            goForTheTip = !pilot.brain.leavesTimeToPark() || lateForPark();
            if (step.kind == Brain.Kind.LAUNCH) launch(step);
            else collect(step);
        }

        pilot.spin = false;
        robot.launcher.stop();
        robot.intake.stop();
        auto.stopWhen(() -> false);
        if (menu.park) auto.fastDrive("PARK", pilot.brain.park(), 30);
    }

    private boolean lateForPark() { return secondsLeft() < pilot.brain.secondsToPark(robot.pose()); }

    private void launch(Brain.Step step) {
        int before = robot.launcher.launched();
        auto.launchFrom(step.where, step.balls);
        onBoard = Math.max(0, onBoard - (robot.launcher.launched() - before));
        if (pilot.launcher.empty()) onBoard = 0; // it ran dry
        // It should TIP now. Look if it really does before we leave: going to the wrong CELL costs much more.
        if (pilot.hive.ballsToTip() == 0 && (onBoard > 0 || robot.vision.present())) auto.waitForTip();
    }

    private void collect(Brain.Step step) {
        step.source.balls = 0; // whatever happens, don't come back for it
        int before = robot.intake.taken(), room = RobotConfig.MAX_CONTROLLED - onBoard;
        auto.collectFrom(step.source, room);
        if (robot.intake.counts()) onBoard += robot.intake.taken() - before; // really counted
        else if (auto.collecting) onBoard += step.balls; // the safe side (G407), also when it was interrupted
    }

    private Brain.Situation situation() {
        Brain.Situation now = new Brain.Situation();
        now.pose = robot.pose();
        now.secondsLeft = secondsLeft();
        now.onBoard = onBoard;
        now.up = pilot.hive.up();
        now.cellWeight = pilot.hive.weight();
        if (pilot.hive.ballsToTip() == 0) { // the TIP we just caused
            now.up = now.up.other();
            now.cellWeight = 0;
            now.tipping = 1.5;
        }
        return now;
    }

    private double secondsLeft() { return RobotConfig.AUTO_SECONDS - auto.seconds(); }

    /** Runs during INIT, until START is pressed. */
    private void chooseOptions() {
        Buttons pad = new Buttons(gamepad1);
        while (opModeInInit()) {
            pad.update();
            menu.update(pad);
            robot.update();
            robot.odometry.setPose(alliance().fromRed(menu.start.redPose));

            telemetry.addLine("=== BIOBUZZ AUTO - " + alliance() + " ===");
            menu.show(telemetry);
            telemetry.addData("Camera", robot.vision.present() ? "found" : "NOT FOUND (it will count balls instead)");
            telemetry.addLine("Robot must touch the wall and hold exactly 4 POLLEN.");
            robot.addTelemetry(telemetry);
            telemetry.update();
        }
    }
}
