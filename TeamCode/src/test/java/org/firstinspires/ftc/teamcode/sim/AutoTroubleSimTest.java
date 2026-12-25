package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.util.Alliance;
import org.junit.Test;

import java.util.function.Consumer;

/** AUTO when something is broken or somebody else changes the plan. It must still PARK and break no rules. */
public class AutoTroubleSimTest {
    private static final int MATCHES = 8;

    private int play(String what, boolean pinpoint, boolean camera, Consumer<SimRobot> trouble) throws Exception {
        int tips = 0;
        for (int seed = 1; seed <= MATCHES; seed++) {
            AutoMatch match = new AutoMatch(seed % 2 == 0 ? Alliance.BLUE : Alliance.RED, seed / 2 % 2, pinpoint, camera, seed, trouble).play();
            System.out.println(what + ": " + match.result());
            if (seed == 1) match.details();
            match.checkRules();
            tips += match.robot.tips;
        }
        System.out.printf("==== %s: %.1f TIPS on average%n", what, tips / (double) MATCHES);
        return tips;
    }

    @Test public void noCamera() throws Exception {
        assertTrue(play("no camera", true, false, r -> {}) >= MATCHES);
    }

    @Test public void emptyFlowers() throws Exception {
        assertTrue(play("FLOWERS are empty", true, true, r -> { for (double[] f : r.flowers) f[3] = 0; }) >= MATCHES);
    }

    @Test public void partnerTipsTheHive() throws Exception {
        assertTrue(play("partner TIPS at 6 s", true, true, r -> r.partnerTipsAt = 6) >= MATCHES);
    }

    /** With the ball sensor it stops at 4, even with a stray ball in front of both FLOWERS. */
    @Test public void strayBallsWithBallSensor() throws Exception {
        assertTrue(play("ball sensor, stray balls", true, true, r -> {
            r.ballSensor = true;
            int s = r.alliance == Alliance.RED ? 1 : -1;
            r.balls.add(new double[] {-60 * s, -24 * s});
            r.balls.add(new double[] {-24 * s, 60 * s});
        }) >= MATCHES);
    }

    /** The drive wheels slip, so without the pods it is less accurate, but it must still be safe. */
    @Test public void pinpointUnplugged() throws Exception {
        for (int seed = 1; seed <= 4; seed++) {
            AutoMatch match = new AutoMatch(Alliance.RED, 0, true, true, seed, r -> r.pinpointFailsAt = 6).play();
            System.out.println("Pinpoint unplugged at 6 s: " + match.result());
            match.details();
            assertTrue(match.station.screen(), match.station.screen().contains("FAILED, using wheel encoders"));
            assertTrue("launched the pre-loads", match.robot.tips >= 1);
        }
    }
}
