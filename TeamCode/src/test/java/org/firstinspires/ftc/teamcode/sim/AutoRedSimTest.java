package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.util.Alliance;
import org.junit.Test;

/** Many full AUTOs in a row, each with a slightly different robot, start and luck. */
public class AutoRedSimTest {
    static final int MATCHES = 20;

    @Test public void redManyMatches() throws Exception { play(Alliance.RED); }

    static void play(Alliance alliance) throws Exception {
        for (int start = 0; start < 2; start++) {
            double points = 0;
            int twoTips = 0, tooMany = 0;
            for (int seed = 1; seed <= MATCHES; seed++) {
                AutoMatch match = new AutoMatch(alliance, start, true, true, seed, r -> {}).play();
                System.out.println(match.result());
                if (seed == 1) match.details();
                match.checkRules();
                points += match.points;
                if (match.robot.tips >= 2) twoTips++;
                if (match.tooMany()) tooMany++;
            }
            System.out.printf("==== %s start %d: %.1f points on average, 2 TIPS or more in %d of %d, a 5th ball in %d%n", alliance, start + 1, points / MATCHES, twoTips, MATCHES, tooMany);
            assertTrue("G407: more than 4 balls only with very bad luck", tooMany <= 1);
            assertTrue("2 TIPS in most matches", twoTips >= MATCHES * 0.8);
        }
    }
}
