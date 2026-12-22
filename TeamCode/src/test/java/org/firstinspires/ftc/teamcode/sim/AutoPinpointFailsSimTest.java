package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.config.FieldPoses.Start;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.junit.Test;

import static org.junit.Assert.assertTrue;

/** The Pinpoint cable falls out 6 seconds into AUTO. */
public class AutoPinpointFailsSimTest {
    @Test public void pinpointUnpluggedMidMatch() throws Exception {
        AutoMatch match = new AutoMatch(Alliance.RED, Start.HIVE_SIDE, true, true);
        match.station.start();
        match.play(6);
        match.robot.pinpointBroken = true;
        match.play(23.5);
        assertTrue(match.station.screen(), match.station.screen().contains("FAILED, using wheel encoders"));
        match.finish("RED, Pinpoint unplugged at 6 s", 10);
    }
}
