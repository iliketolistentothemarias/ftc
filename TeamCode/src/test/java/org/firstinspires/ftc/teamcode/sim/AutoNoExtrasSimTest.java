package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.config.FieldPoses.Start;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.junit.Test;

/** No Pinpoint and no camera: must still launch and park with the wheel encoders. */
public class AutoNoExtrasSimTest {
    @Test public void wheelsAndGyroOnly() throws Exception {
        AutoMatch match = new AutoMatch(Alliance.RED, Start.HIVE_SIDE, false, false);
        match.station.start();
        match.play(20);
        match.finish("RED, no Pinpoint, no camera", 8);
    }
}
