package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.auto.AutoActions;
import org.firstinspires.ftc.teamcode.config.FieldPoses;
import org.firstinspires.ftc.teamcode.util.Alliance;

/**
 * Put some POLLEN on the floor in front of the robot and press A. It finds a ball with the camera,
 * drives to it and picks it up, just like in AUTO. HOLD B = stop. Sticks drive in between.
 *
 * Stops before it reaches the ball? Raise CHASE_STOP_AREA. Pushes the ball away? Lower it.
 * Does not roll far enough over the ball? Raise PICKUP_SECONDS.
 * COUNT THE BALLS IT REALLY PICKED UP. More than the screen says? Raise REACH_SIDE_BALLS / REACH_DEEP_BALLS (G407: never over 4).
 */
@TeleOp(name = "Test 09: Collect Pollen", group = "Tests")
public class Test09CollectPollen extends RobotTest {
    private static final double TIME_LIMIT_S = 10;
    private AutoActions auto;
    private int count = 1;
    private String result = "";

    @Override protected String help() { return "THE ROBOT DRIVES BY ITSELF after you press A. HOLD B = stop."; }

    @Override protected void testLoop() {
        if (auto == null) {
            auto = new AutoActions(this, robot, Alliance.RED);
            auto.cancelWhen(() -> gamepad1.b);
        }
        driveWithSticks(0.5);
        if (pad.up()) count = Math.min(4, count + 1);
        if (pad.down()) count = Math.max(1, count - 1);
        if (pad.a()) {
            // Pretend we are at the search spot, so the center line check has a position to work with.
            robot.odometry.setPose(FieldPoses.POLLEN_SEARCH);
            auto.startClock();
            int got = auto.collectPollen(count, TIME_LIMIT_S);
            result = "Picked up at most " + got + ". " + auto.lastResult();
        }
        telemetry.addLine("A = collect   dpad = how many   HOLD B = stop   sticks = drive");
        telemetry.addData("Balls to collect", count);
        telemetry.addData("Camera", robot.vision.present() ? "found" : "NOT FOUND");
        telemetry.addLine(result);
        robot.addTelemetry(telemetry);
    }
}
