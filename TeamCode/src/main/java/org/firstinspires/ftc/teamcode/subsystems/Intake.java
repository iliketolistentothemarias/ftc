package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.util.Hw;

/** Roller intake that also pushes balls up to the launcher. Does nothing if the motor is missing. */
public class Intake {
    private final DcMotor motor;

    public Intake(HardwareMap map) {
        motor = Hw.tryGet(map, DcMotor.class, RobotConfig.INTAKE);
        if (motor != null) {
            motor.setDirection(RobotConfig.REVERSE_INTAKE
                    ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
    }

    public boolean present() { return motor != null; }

    public void in() { set(RobotConfig.INTAKE_POWER); }
    public void out() { set(RobotConfig.OUTTAKE_POWER); }
    public void transfer() { set(RobotConfig.TRANSFER_POWER); }
    public void stop() { set(0); }

    public void set(double power) {
        if (motor != null) motor.setPower(power);
    }
}
