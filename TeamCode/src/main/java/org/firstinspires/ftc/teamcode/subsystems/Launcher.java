package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.util.Hw;

/**
 * StarterBot launcher: a flywheel motor plus the "windmill" continuous-rotation servo that
 * feeds balls into it. Balls are only fed while the flywheel is at speed, so every shot
 * leaves at the same speed (consistent shots = more HIVE TIPS).
 */
public class Launcher {
    private final DcMotorEx fly, fly2;
    private final CRServo feeder;

    private double targetRpm = 0;
    private boolean motorsCommanded = false;

    // Counting balls
    private int launched = 0;
    private boolean fullSpeed = false;
    private final ElapsedTime sinceFed = new ElapsedTime();

    public Launcher(HardwareMap map) {
        fly = Hw.tryGet(map, DcMotorEx.class, RobotConfig.FLYWHEEL);
        DcMotorEx second = map.tryGet(DcMotorEx.class, RobotConfig.FLYWHEEL_2); // optional, not reported
        fly2 = second;
        feeder = Hw.tryGet(map, CRServo.class, RobotConfig.FEEDER_SERVO);
        if (feeder != null) {
            feeder.setDirection(RobotConfig.REVERSE_FEEDER
                    ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        }

        setup(fly, RobotConfig.REVERSE_FLYWHEEL);
        setup(fly2, RobotConfig.REVERSE_FLYWHEEL_2);
        feedOff();
    }

    private static void setup(DcMotorEx m, boolean reverse) {
        if (m == null) return;
        m.setDirection(reverse ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT); // coast down, don't stress the gearbox
        m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        m.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(
                RobotConfig.FLY_P, RobotConfig.FLY_I, RobotConfig.FLY_D, RobotConfig.FLY_F));
    }

    public boolean present() { return fly != null; }

    // ---------------------------------------------------------------- flywheel
    public void spinUp() { setRpm(RobotConfig.LAUNCH_RPM); }

    public void setRpm(double rpm) {
        if (rpm == targetRpm && motorsCommanded) return; // skip repeat commands: faster loops
        motorsCommanded = true;
        if (rpm > targetRpm * 1.02) fullSpeed = false; // asked for more: being slower now is not a ball
        targetRpm = rpm;
        double ticksPerSec = rpm / 60.0 * RobotConfig.FLYWHEEL_TICKS_PER_REV;
        if (fly != null) fly.setVelocity(ticksPerSec);
        if (fly2 != null) fly2.setVelocity(ticksPerSec);
    }

    public void stop() {
        feedOff();
        if (targetRpm == 0 && motorsCommanded) return;
        motorsCommanded = true;
        targetRpm = 0;
        if (fly != null) fly.setPower(0);
        if (fly2 != null) fly2.setPower(0);
    }

    public double getTargetRpm() { return targetRpm; }

    public double getRpm() {
        if (fly == null) return 0;
        return fly.getVelocity() / RobotConfig.FLYWHEEL_TICKS_PER_REV * 60.0;
    }

    /** True when the flywheel is spinning at the target speed. Always true without a flywheel (so code never hangs). */
    public boolean atSpeed() {
        if (fly == null) return targetRpm > 0;
        return targetRpm > 0 && Math.abs(getRpm() - targetRpm) < RobotConfig.LAUNCH_RPM_TOLERANCE;
    }

    // ---------------------------------------------------------------- windmill feeder
    private double feederPower = Double.NaN;

    public void feedOn() { setFeeder(RobotConfig.FEEDER_POWER); }
    public void feedOff() { setFeeder(0); }

    public boolean feeding() { return feederPower > 0; }

    private void setFeeder(double power) {
        if (feeder == null || power == feederPower) return;
        feederPower = power;
        feeder.setPower(power);
    }

    // ---------------------------------------------------------------- counting balls
    /** How many balls have gone through since the program started. Each one slows the wheel down for a moment. */
    public int launched() { return launched; }

    /** Called by Robot.update(), every loop. */
    public void countBalls() {
        if (fly == null || targetRpm <= 0) {
            fullSpeed = false;
            return;
        }
        if (feeding()) sinceFed.reset();
        double rpm = getRpm();
        if (rpm > targetRpm - RobotConfig.LAUNCH_RPM_TOLERANCE) {
            fullSpeed = true;
        } else if (fullSpeed && rpm < targetRpm * (1 - RobotConfig.LAUNCH_DIP) && sinceFed.seconds() < 0.3) {
            launched++;
            fullSpeed = false; // wait until it is back at speed before counting the next one
        }
    }
}
