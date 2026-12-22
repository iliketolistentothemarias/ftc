package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.util.Hw;

/**
 * StarterBot intake: one motor plus two continuous-rotation servos on the Gecko wheels, all
 * spinning together. It also pushes balls up to the launcher. Missing parts are skipped.
 */
public class Intake {
    private final DcMotor motor;
    private final CRServo leftServo, rightServo;
    private double lastPower = Double.NaN;
    private double motorPower = 0;

    public Intake(HardwareMap map) {
        motor = Hw.tryGet(map, DcMotor.class, RobotConfig.INTAKE);
        leftServo = Hw.tryGet(map, CRServo.class, RobotConfig.INTAKE_SERVO_LEFT);
        rightServo = Hw.tryGet(map, CRServo.class, RobotConfig.INTAKE_SERVO_RIGHT);
        if (motor != null) {
            motor.setDirection(dir(RobotConfig.REVERSE_INTAKE));
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        if (leftServo != null) leftServo.setDirection(dir(RobotConfig.REVERSE_INTAKE_SERVO_LEFT));
        if (rightServo != null) rightServo.setDirection(dir(RobotConfig.REVERSE_INTAKE_SERVO_RIGHT));
        stop();
    }

    private static DcMotorSimple.Direction dir(boolean reverse) {
        return reverse ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD;
    }

    public boolean present() { return motor != null || leftServo != null || rightServo != null; }

    /** The last power sent to the intake motor. */
    public double power() { return motorPower; }

    public void in() { set(RobotConfig.INTAKE_POWER); }
    public void out() { set(RobotConfig.OUTTAKE_POWER); }
    public void transfer() { set(RobotConfig.TRANSFER_POWER); }
    public void stop() { set(0); }

    /** Same power for the motor and both servos. */
    public void set(double power) {
        if (power == lastPower) return; // skip repeat commands: faster loops
        setEach(power, power, power);
        lastPower = power;
    }

    /** Separate powers, for testing one part at a time. */
    public void setEach(double motorPower, double leftPower, double rightPower) {
        lastPower = Double.NaN;
        this.motorPower = motorPower;
        if (motor != null) motor.setPower(motorPower);
        if (leftServo != null) leftServo.setPower(leftPower);
        if (rightServo != null) rightServo.setPower(rightPower);
    }
}
