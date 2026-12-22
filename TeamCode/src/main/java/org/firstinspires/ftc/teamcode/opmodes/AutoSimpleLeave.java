package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.auto.AutoActions;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Pose2d;

/**
 * The backup AUTO: drive 24 in straight forward and stop. Works for RED and BLUE, and needs no
 * measured field positions, camera or launcher. Point the robot away from the wall, with a clear path.
 */
@Autonomous(name = "Simple Auto - LEAVE only", group = "BIOBUZZ")
public class AutoSimpleLeave extends LinearOpMode {
    private static final double DISTANCE_IN = 24;

    @Override
    public void runOpMode() {
        Robot robot = new Robot(hardwareMap);
        AutoActions auto = new AutoActions(this, robot, Alliance.RED); // the alliance does not matter here
        telemetry.addLine("Drives " + (int) DISTANCE_IN + " in straight forward, then stops.");
        robot.addTelemetry(telemetry);
        telemetry.update();
        waitForStart();

        robot.update();
        robot.odometry.setPose(new Pose2d(0, 0, 0));
        auto.startClock();
        auto.driveTo("LEAVE", new Pose2d(DISTANCE_IN, 0, 0), 0.4, 5);

        robot.stopAll();
        robot.vision.stop();
    }
}
