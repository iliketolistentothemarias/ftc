package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.tests.Test03Odometry;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Pose2d;
import org.junit.Test;

/** Test 03 measures the odometry pods correctly. */
public class PodCalibrationSimTest {
    private static final Pose2d START = new Pose2d(-48, -36, 0);

    /** Test 03's spin must find where the pods are really mounted. */
    @Test public void podCalibrationFindsTheRealPositions() throws Exception {
        SimRobot robot = new SimRobot(Alliance.RED, START);
        robot.realForwardPodLeft = RobotConfig.FORWARD_POD_LEFT_IN + 3.25;
        robot.realStrafePodForward = RobotConfig.STRAFE_POD_FORWARD_IN - 6.5;
        SimDriverStation ds = new SimDriverStation(new Test03Odometry(), robot.hardware(true, false, false));
        ds.init(1);
        ds.start();
        ds.run(0.2);
        ds.opMode.gamepad1.x = true;
        ds.run(0.2);
        ds.opMode.gamepad1.x = false;
        for (int i = 0; i < 45 && !ds.screen().contains("Copy into"); i++) ds.run(1);
        String screen = ds.screen();
        ds.stop();
        System.out.println("---- pod calibration (really +3.25 and -6.50):\n" + screen.substring(screen.indexOf("Copy into")));
        assertTrue(screen, Math.abs(number(screen, "FORWARD_POD_LEFT_IN = ") - robot.realForwardPodLeft) < 0.15);
        assertTrue(screen, Math.abs(number(screen, "STRAFE_POD_FORWARD_IN = ") - robot.realStrafePodForward) < 0.15);
    }

    private static double number(String text, String after) {
        String rest = text.substring(text.indexOf(after) + after.length());
        return Double.parseDouble(rest.split("\\s")[0]);
    }
}
