package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.auto.AutoActions;
import org.firstinspires.ftc.teamcode.brain.Autopilot;
import org.firstinspires.ftc.teamcode.brain.Brain;
import org.firstinspires.ftc.teamcode.config.FieldPoses;
import org.firstinspires.ftc.teamcode.util.Alliance;

/**
 * Runs the real AUTO moves one at a time, at full speed. Do this on the field before the full AUTO.
 * INIT: X = BLUE, B = RED, dpad = start spot. Put the robot exactly there.
 * Then: dpad up / down = pick a step, A = run it, HOLD B = stop.
 *
 * Overshoots? Lower TOP_SPEED or SLOW_DOWN. Misses the FLOWER? Change FLOWER_DOCK_IN (FieldPoses).
 * Balls stay in the FLOWER? Raise FLOWER_SECONDS.
 */
@TeleOp(name = "Test 10: Auto Steps", group = "Tests")
public class Test10AutoSteps extends RobotTest {
    enum Step { LAUNCH_3, SIDE_FLOWER, LAUNCH_ALL, FAR_FLOWER, GARDEN, PARK, OTHER_CELL_IS_UP }

    private Alliance alliance = Alliance.RED;
    private FieldPoses.Start start = FieldPoses.Start.BY_OUR_CELL;
    private Step step = Step.LAUNCH_3;
    private AutoActions auto;
    private Autopilot pilot;
    private String result = "";

    @Override protected String help() { return "THE ROBOT DRIVES FAST BY ITSELF after you press A."; }

    @Override protected void initLoop() {
        if (pad.x()) alliance = Alliance.BLUE;
        if (pad.b()) alliance = Alliance.RED;
        FieldPoses.Start[] all = FieldPoses.Start.values();
        if (pad.up() || pad.down()) start = all[(start.ordinal() + 1) % all.length];
        robot.odometry.setPose(alliance.fromRed(start.redPose));
        telemetry.addData("Alliance (X = BLUE, B = RED)", alliance);
        telemetry.addData("Start (dpad)", start.label);
    }

    @Override protected void testLoop() {
        if (auto == null) {
            pilot = new Autopilot(robot, alliance, true, true);
            auto = new AutoActions(this, robot, alliance);
            auto.use(pilot);
            auto.cancelWhen(() -> gamepad1.b);
        }
        pilot.update();
        Step[] steps = Step.values();
        if (pad.down()) step = steps[(step.ordinal() + 1) % steps.length];
        if (pad.up()) step = steps[(step.ordinal() + steps.length - 1) % steps.length];
        if (pad.a()) {
            auto.startClock();
            run(step);
            pilot.spin = false;
            robot.stopAll();
            result = auto.lastResult() + String.format("  (%.1f s)", auto.seconds());
            step = steps[Math.min(step.ordinal() + 1, steps.length - 1)]; // ready for the next one
        }

        telemetry.addLine("dpad = pick   A = run   HOLD B = stop      " + alliance);
        for (Step s : steps) telemetry.addLine((s == step ? "> " : "   ") + s);
        telemetry.addData("Raised CELL", pilot.hive.up());
        telemetry.addLine(result);
        robot.addTelemetry(telemetry);
    }

    private void run(Step step) {
        switch (step) {
            case LAUNCH_3: launch(3); break;
            case LAUNCH_ALL: launch(4); break;
            case SIDE_FLOWER: auto.collectFrom(source("side"), 4); break;
            case FAR_FLOWER: auto.collectFrom(source("far"), 4); break;
            case GARDEN: auto.collectFrom(source("GARDEN"), 4); break;
            case PARK: auto.fastDrive("PARK", pilot.brain.park(), 10); break;
            case OTHER_CELL_IS_UP: pilot.hive.flip("Test 10"); break;
        }
    }

    private void launch(int balls) {
        auto.launchFrom(pilot.brain.nearestSpot(robot.pose(), pilot.hive.up()), balls);
    }

    private Brain.Source source(String name) {
        for (Brain.Source s : pilot.brain.sources) if (s.name.startsWith(name)) return s;
        throw new IllegalArgumentException(name);
    }
}
