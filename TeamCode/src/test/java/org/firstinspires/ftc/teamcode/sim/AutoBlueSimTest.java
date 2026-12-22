package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.config.FieldPoses.Start;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.junit.Test;

import static org.junit.Assert.assertTrue;

/** Full AUTO with everything working, BLUE, from the other start spot. */
public class AutoBlueSimTest {
    @Test public void blueWithEverything() throws Exception {
        AutoMatch match = new AutoMatch(Alliance.BLUE, Start.AUDIENCE_SIDE, true, true);
        match.station.start();
        match.play(29.5);
        match.finish("BLUE, everything working", 3);
        assertTrue("collected and launched more POLLEN", match.robot.launches.size() > 4);
    }
}
