package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Buttons;
import org.firstinspires.ftc.teamcode.vision.PollenTracker;
import org.firstinspires.ftc.teamcode.vision.Vision;

/**
 * Checks what the Limelight sees. Motors never move.
 *   A = POLLEN detector (put balls in front: a clear ball should score above 0.5)
 *   B = HIVE AprilTags for RED,  X = HIVE AprilTags for BLUE
 * Note the tx shown when the launcher is lined up with the CELL and put it in AIM_TX_OFFSET_DEG.
 * Note the pollen "area" when a ball is right at the intake and put it in CHASE_STOP_AREA.
 */
@TeleOp(name = "Test 07: Camera", group = "Tests")
public class Test07Camera extends LinearOpMode {
    @Override
    public void runOpMode() {
        Vision vision = new Vision(hardwareMap);
        Buttons pad = new Buttons(gamepad1);
        int show = 0; // 0 pollen, 1 red hive, 2 blue hive

        telemetry.addLine(vision.present() ? "Limelight found." : "Limelight NOT FOUND - check the config name.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            pad.update();
            if (pad.a()) show = 0;
            if (pad.b()) show = 1;
            if (pad.x()) show = 2;

            if (show == 0) {
                PollenTracker.Target t = vision.updatePollen();
                telemetry.addLine("POLLEN detector (A)");
                if (t == null) telemetry.addLine("No pollen in view");
                else {
                    telemetry.addData("Seen", "%d ball(s) in %d group(s)", t.ballsSeen, t.groupsSeen);
                    telemetry.addData("Target group", "%d ball(s), score %.1f", t.count, t.score);
                    telemetry.addData("tx (deg)", "%.1f", t.tx);
                    telemetry.addData("Nearest area", "%.3f", t.area);
                    telemetry.addData("Confidence", "%.2f", t.confidence);
                }
            } else {
                Alliance a = show == 1 ? Alliance.RED : Alliance.BLUE;
                Vision.HiveTarget h = vision.updateHive(a);
                telemetry.addLine(a + " HIVE tags (B = red, X = blue)");
                if (h == null) telemetry.addLine("No " + a + " CELL tags in view");
                else {
                    telemetry.addData("Upward CELL tx / ty", "%.1f / %.1f", h.tx, h.ty);
                    telemetry.addData("Tags", h.tagCount);
                }
            }
            telemetry.update();
        }
        vision.stop();
    }
}
