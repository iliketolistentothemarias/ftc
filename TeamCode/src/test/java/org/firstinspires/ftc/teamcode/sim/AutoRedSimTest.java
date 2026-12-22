package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.config.FieldPoses.Start;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.junit.Test;

import static org.junit.Assert.assertTrue;

/** Full AUTO with everything working, RED. */
public class AutoRedSimTest {
    @Test public void redWithEverything() throws Exception {
        AutoMatch match = new AutoMatch(Alliance.RED, Start.HIVE_SIDE, true, true);
        match.station.start();
        match.play(29.5);
        match.finish("RED, everything working", 3);
        assertTrue("collected and launched more POLLEN", match.robot.launches.size() > 4);
    }
}
