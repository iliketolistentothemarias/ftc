package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.opmodes.TeleOpBlue;
import org.firstinspires.ftc.teamcode.opmodes.TeleOpRed;
import org.firstinspires.ftc.teamcode.tests.Test04AutoDriving;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Pose2d;
import org.junit.Test;

/** Driver controls and self-driving go the right way. */
public class DrivingSimTest {
    private static final Pose2d START = new Pose2d(-48, -36, 0);

    /** TELEOP starts with the autopilot on. X switches to driving by hand. */
    private static void autopilotOff(SimDriverStation ds) throws Exception {
        ds.opMode.gamepad1.x = true;
        ds.run(0.2);
        ds.opMode.gamepad1.x = false;
        ds.run(0.2);
    }

    /** Stick away from the driver must drive away from the driver, for both alliances. */
    @Test public void teleOpDrivesAwayFromTheDriver() throws Exception {
        for (Alliance alliance : Alliance.values()) {
            // The robot starts pointing away from its drivers, then turns 90 degrees.
            SimRobot robot = new SimRobot(alliance, Pose2d.ofRadians(0, 0, alliance.driverForwardHeading()));
            robot.openFloor = true;
            SimDriverStation ds = new SimDriverStation(alliance == Alliance.RED ? new TeleOpRed() : new TeleOpBlue(),
                    robot.hardware(true, false, true));
            ds.init(1);
            robot.place(Pose2d.ofRadians(0, 0, alliance.driverForwardHeading()));
            ds.start();
            autopilotOff(ds);
            ds.opMode.gamepad1.back = true; // it does not stand on a start spot here: tell it "I point away from the driver"
            ds.run(0.2);
            ds.opMode.gamepad1.back = false;
            ds.opMode.gamepad1.y = true;  // switch to field-centric
            ds.run(0.2);
            ds.opMode.gamepad1.y = false;
            ds.opMode.gamepad1.right_stick_x = -0.4f;
            ds.run(0.8);
            ds.opMode.gamepad1.right_stick_x = 0;
            ds.run(0.5);
            Pose2d before = robot.truth();
            ds.opMode.gamepad1.left_stick_y = -0.6f;
            ds.run(1);
            Pose2d after = robot.truth();
            ds.stop();
            double away = (after.x - before.x) * (alliance == Alliance.RED ? 1 : -1);
            assertTrue(alliance + " moved " + away + " in away from the driver", away > 15);
            assertTrue(alliance + " drifted sideways", Math.abs(after.y - before.y) < 0.25 * away);
        }
    }

    /** Test 04 must really end up back where it started. */
    @Test public void autoDrivingSquareComesBack() throws Exception {
        SimRobot robot = new SimRobot(Alliance.RED, START);
        robot.openFloor = true;
        SimDriverStation ds = new SimDriverStation(new Test04AutoDriving(), robot.hardware(true, false, false));
        ds.init(1);
        ds.start();
        ds.run(0.2);
        ds.opMode.gamepad1.y = true;
        ds.run(0.2);
        ds.opMode.gamepad1.y = false;
        for (int i = 0; i < 25 && !ds.screen().contains("Finished"); i++) ds.run(1);
        String screen = ds.screen();
        ds.stop();
        System.out.println("---- 36 in square: really ended " + robot.truth() + ", drove " + Math.round(robot.travelled) + " in");
        assertTrue(screen, screen.contains("Finished"));
        assertTrue(robot.travelled > 130);
        assertTrue(robot.truth().toString(), robot.truth().distanceTo(START) < 2);
    }

    /** Sticks, slow mode and intake triggers must do exactly what our first test program did. */
    @Test public void teleOpFeelsLikeOurFirstTestProgram() throws Exception {
        SimRobot robot = new SimRobot(Alliance.RED, START);
        SimDriverStation ds = new SimDriverStation(new TeleOpRed(), robot.hardware(false, false, true));
        ds.init(1);
        ds.start();
        autopilotOff(ds);
        float[][] sticks = {{-1, 0, 0}, {0, 1, 0}, {0, 0, 1}, {-0.5f, 0.3f, -0.2f}, {0.8f, -0.9f, 0.7f}};
        for (float[] s : sticks) {
            for (boolean slow : new boolean[] {false, true}) {
                ds.opMode.gamepad1.left_stick_y = s[0];
                ds.opMode.gamepad1.left_stick_x = s[1];
                ds.opMode.gamepad1.right_stick_x = s[2];
                ds.opMode.gamepad1.right_bumper = slow;
                ds.opMode.gamepad1.right_trigger = 0.7f;
                ds.run(0.15);
                // The formulas from the first test program:
                double y = -s[0], x = s[1] * 1.1, rx = s[2], speed = slow ? 0.4 : 1.0;
                double denom = slow ? 1.0 : Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0);
                if (slow && (Math.abs(y) + Math.abs(x) + Math.abs(rx)) * speed > 1) continue; // both cap at full power
                assertEquals("frontLeft", (y + x + rx) / denom * speed, robot.fl.command, 0.01);
                assertEquals("backLeft", (y - x + rx) / denom * speed, robot.bl.command, 0.01);
                assertEquals("frontRight", (y - x - rx) / denom * speed, robot.fr.command, 0.01);
                assertEquals("backRight", (y + x - rx) / denom * speed, robot.br.command, 0.01);
                assertEquals("intake", 0.7, robot.intake.command, 0.01);
                assertEquals("leftIntake", 0.7, robot.leftIntake.power, 0.01);
            }
        }
        ds.stop();
    }
}
