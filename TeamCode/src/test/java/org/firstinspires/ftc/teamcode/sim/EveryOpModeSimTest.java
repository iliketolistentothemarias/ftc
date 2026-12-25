package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.opmodes.*;
import org.firstinspires.ftc.teamcode.tests.*;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Pose2d;
import org.junit.Test;

import java.util.ArrayList;
import java.util.List;

/** Starts every program on the Driver Station list, presses its buttons, and stops it. */
public class EveryOpModeSimTest {
    private static final Pose2d START = new Pose2d(-48, -36, 0);

    private static LinearOpMode[] all() {
        return new LinearOpMode[] {
                new AutoRed(), new AutoBlue(), new AutoSimpleLeave(), new TeleOpRed(), new TeleOpBlue(),
                new Test00RobotCheck(), new Test01WhatsConnected(), new Test02DriveMotors(), new Test03Odometry(),
                new Test04AutoDriving(), new Test05Intake(), new Test06Launcher(), new Test07Camera(),
                new Test08HiveAim(), new Test09CollectPollen(), new Test10AutoSteps(), new Test11DashboardControl(),
                new Test12ShotTuning()};
    }

    /** With all parts plugged in, and again with only the wheels. Nothing may crash or keep running. */
    @Test public void nothingCrashes() throws Exception {
        List<Thread> threads = new ArrayList<>();
        List<Throwable> problems = new ArrayList<>();
        for (boolean everything : new boolean[] {true, false}) {
            for (LinearOpMode opMode : all()) {
                Thread t = new Thread(() -> {
                    try { tryOut(opMode, everything); } catch (Throwable e) { synchronized (problems) { problems.add(e); } }
                });
                threads.add(t);
                t.start();
            }
            for (Thread t : threads) t.join();
        }
        for (Throwable p : problems) p.printStackTrace(System.out);
        assertTrue(problems.size() + " OpMode(s) had problems: " + problems, problems.isEmpty());
        System.out.println("---- all " + all().length + " programs ran, with all parts and with only the wheels");
    }

    private void tryOut(LinearOpMode opMode, boolean everything) throws Exception {
        SimRobot robot = new SimRobot(Alliance.RED, START);
        SimDriverStation ds = new SimDriverStation(opMode, robot.hardware(everything, everything, everything));
        String name = opMode.getClass().getSimpleName() + (everything ? "" : " (only wheels)");
        ds.init(1.5);
        assertFalse(name + " must not move anything before START", robot.anythingRunning());
        ds.start();
        ds.run(0.3);
        for (int i = 0; i < 12; i++) {
            button(opMode, i, true);
            ds.run(0.25);
            button(opMode, i, false);
            ds.run(0.1);
        }
        ds.stop();
        assertFalse(name + " must switch everything off", robot.anythingRunning());
    }

    private static void button(LinearOpMode o, int i, boolean down) {
        switch (i) {
            case 0: o.gamepad1.a = o.gamepad2.a = down; break;
            case 1: o.gamepad1.left_stick_y = down ? -1 : 0; break;
            case 2: o.gamepad1.x = o.gamepad2.x = down; break;
            case 3: o.gamepad1.b = o.gamepad2.b = down; break;
            case 4: o.gamepad1.dpad_down = o.gamepad2.dpad_down = down; break;
            case 5: o.gamepad1.right_bumper = o.gamepad2.right_bumper = down; break;
            case 6: o.gamepad1.left_bumper = down; break;
            case 7: o.gamepad1.y = o.gamepad2.y = down; break;
            case 8: o.gamepad1.dpad_left = down; break;
            case 9: o.gamepad1.dpad_right = down; break;
            case 10: o.gamepad2.right_trigger = down ? 1 : 0; break;
            default: o.gamepad1.back = down; o.gamepad1.dpad_up = down; break;
        }
    }
}
