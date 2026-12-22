package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.control.Assist;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.vision.Vision;

/**
 * Turn the robot toward the HIVE with the camera. X = BLUE HIVE, B = RED HIVE.
 * HOLD A = turn to the upward CELL. Sticks drive when A is not held.
 *
 * Turns the wrong way? Check CAMERA_UPSIDE_DOWN. Swings back and forth? Lower AIM_TURN_KP.
 * LINED UP but shots miss to one side? Aim by hand until shots land, then copy tx into AIM_TX_OFFSET_DEG.
 */
@TeleOp(name = "Test 08: Hive Aim", group = "Tests")
public class Test08HiveAim extends RobotTest {
    private Alliance alliance = Alliance.RED;

    @Override protected String help() { return "THE ROBOT TURNS BY ITSELF while you hold A."; }

    @Override protected void testLoop() {
        if (pad.x()) alliance = Alliance.BLUE;
        if (pad.b()) alliance = Alliance.RED;

        Vision.HiveTarget hive = robot.vision.updateHive(alliance);
        Assist.Command aim = Assist.aimAtHive(hive);
        if (!gamepad1.a) driveWithSticks(0.5);
        else if (aim == null) robot.drive.stop();
        else robot.drive.drive(0, 0, aim.turn);

        telemetry.addLine("HOLD A = aim   B = RED HIVE   X = BLUE HIVE   sticks = drive");
        telemetry.addData("HIVE", alliance);
        if (hive == null) telemetry.addLine("No " + alliance + " tags in view");
        else {
            telemetry.addData("tx / ty (degrees)", "%.1f / %.1f", hive.tx, hive.ty);
            telemetry.addData("Tags in view", hive.tagCount);
            telemetry.addLine(aim.arrived ? "LINED UP" : "not lined up yet");
        }
        robot.addTelemetry(telemetry);
    }
}
