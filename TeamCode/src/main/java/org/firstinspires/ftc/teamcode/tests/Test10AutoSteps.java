package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.auto.AutoActions;
import org.firstinspires.ftc.teamcode.config.FieldPoses;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Pose2d;

/**
 * Runs the real AUTO one step at a time, slowly. Use this before the full AUTO.
 * INIT: X = BLUE, B = RED, dpad = start spot. Put the robot exactly there.
 * Then: dpad up / down = pick a step, A = run it, HOLD B = stop.
 */
@TeleOp(name = "Test 10: Auto Steps", group = "Tests")
public class Test10AutoSteps extends RobotTest {
    private static final double POWER = 0.4;
    private static final double TIMEOUT_S = 8;

    enum Step { DRIVE_TO_LAUNCH_SPOT, AIM_AT_HIVE, LAUNCH_ONE, DRIVE_TO_SEARCH_SPOT, COLLECT_ONE_POLLEN, PARK }

    private Alliance alliance = Alliance.RED;
    private FieldPoses.Start start = FieldPoses.Start.HIVE_SIDE;
    private Step step = Step.DRIVE_TO_LAUNCH_SPOT;
    private AutoActions auto;
    private String result = "";

    @Override protected String help() { return "THE ROBOT DRIVES BY ITSELF after you press A."; }

    @Override protected void initLoop() {
        if (pad.x()) alliance = Alliance.BLUE;
        if (pad.b()) alliance = Alliance.RED;
        FieldPoses.Start[] all = FieldPoses.Start.values();
        if (pad.up() || pad.down()) start = all[(start.ordinal() + 1) % all.length];
        robot.odometry.setPose(alliance.fromRed(start.redPose));
        telemetry.addData("Alliance (X = BLUE, B = RED)", alliance);
        telemetry.addData("Start (dpad)", start.label);
        if (!FieldPoses.MEASURED) telemetry.addLine("!! FieldPoses.java still has PLACEHOLDER positions.");
    }

    @Override protected void testLoop() {
        if (auto == null) {
            auto = new AutoActions(this, robot, alliance);
            auto.cancelWhen(() -> gamepad1.b);
        }
        Step[] steps = Step.values();
        if (pad.down()) step = steps[(step.ordinal() + 1) % steps.length];
        if (pad.up()) step = steps[(step.ordinal() + steps.length - 1) % steps.length];
        if (pad.a()) {
            auto.startClock();
            run(step);
            robot.stopAll();
            result = auto.lastResult() + String.format("  (%.1f s)", auto.seconds());
            step = steps[Math.min(step.ordinal() + 1, steps.length - 1)]; // ready for the next one
        }

        telemetry.addLine("dpad = pick   A = run   HOLD B = stop      " + alliance);
        for (Step s : steps) telemetry.addLine((s == step ? "> " : "   ") + s);
        telemetry.addLine(result);
        robot.addTelemetry(telemetry);
    }

    private void run(Step step) {
        Pose2d launchSpot = alliance.fromRed(FieldPoses.LAUNCH);
        switch (step) {
            case DRIVE_TO_LAUNCH_SPOT:
                auto.driveTo("launch spot", launchSpot, POWER, TIMEOUT_S);
                break;
            case AIM_AT_HIVE:
                auto.aimAtHive(launchSpot);
                break;
            case LAUNCH_ONE:
                auto.launch(1);
                break;
            case DRIVE_TO_SEARCH_SPOT:
                auto.driveTo("search spot", alliance.fromRed(FieldPoses.POLLEN_SEARCH), POWER, TIMEOUT_S);
                break;
            case COLLECT_ONE_POLLEN:
                auto.collectPollen(1, TIMEOUT_S);
                break;
            case PARK:
                auto.driveTo("PARK", alliance.fromRed(FieldPoses.PARK), POWER, TIMEOUT_S);
                break;
        }
    }
}
