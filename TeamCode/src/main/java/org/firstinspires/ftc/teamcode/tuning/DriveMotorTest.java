package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;

/**
 * STEP 1 of setup. Put the robot on a box so the wheels are off the ground.
 * Hold X / Y / A / B: front-left / front-right / back-left / back-right spins at 30%.
 * Every wheel must roll FORWARD. If one rolls backward, flip its REVERSE_* flag in RobotConfig.
 * Then left stick up should drive forward, left stick left strafe left, right stick right turn clockwise.
 */
@TeleOp(name = "Test: Drive Motors", group = "Setup")
public class DriveMotorTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        MecanumDrive drive = new MecanumDrive(hardwareMap);
        telemetry.addLine("X=FL  Y=FR  A=BL  B=BR. Sticks drive at half power.");
        telemetry.update();
        waitForStart();
        while (opModeIsActive()) {
            if (gamepad1.x || gamepad1.y || gamepad1.a || gamepad1.b) {
                drive.frontLeft.setPower(gamepad1.x ? 0.3 : 0);
                drive.frontRight.setPower(gamepad1.y ? 0.3 : 0);
                drive.backLeft.setPower(gamepad1.a ? 0.3 : 0);
                drive.backRight.setPower(gamepad1.b ? 0.3 : 0);
            } else {
                drive.drive(-gamepad1.left_stick_y * 0.5, -gamepad1.left_stick_x * 0.5, -gamepad1.right_stick_x * 0.5);
            }
            telemetry.addData("Ticks FL / FR", "%d / %d",
                    drive.frontLeft.getCurrentPosition(), drive.frontRight.getCurrentPosition());
            telemetry.addData("Ticks BL / BR", "%d / %d",
                    drive.backLeft.getCurrentPosition(), drive.backRight.getCurrentPosition());
            telemetry.addLine("Driving forward: all four tick counts must go UP.");
            telemetry.update();
        }
        drive.stop();
    }
}
