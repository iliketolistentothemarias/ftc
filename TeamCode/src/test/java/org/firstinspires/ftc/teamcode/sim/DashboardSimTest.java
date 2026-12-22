package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.opmodes.TeleOpRed;
import org.firstinspires.ftc.teamcode.tests.Test11DashboardControl;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Pose2d;
import org.json.JSONObject;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.io.InputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.util.Scanner;

/** Uses the dashboard over a real network connection, with a pretend robot. */
public class DashboardSimTest {
    private static final String FORWARD = "move=STICKS&forward=1&power=0.4", NOTHING = "move=NONE";
    private SimDashboard server;
    private SimRobot robot;
    private SimDriverStation ds;
    private int n = 0;

    @Before public void startServer() throws Exception { server = new SimDashboard(0); }
    @After public void stop() { ds.stop(); server.stop(); }

    private void run(LinearOpMode opMode) throws Exception {
        robot = new SimRobot(Alliance.RED, new Pose2d(0, 0, 0));
        ds = new SimDriverStation(opMode, robot.hardware(true, true, true));
        ds.init(1);
        ds.start();
        ds.run(0.2);
    }

    private HttpURLConnection open(String path) throws Exception {
        return (HttpURLConnection) new URL("http://127.0.0.1:" + server.getListeningPort() + path).openConnection();
    }

    private static String text(InputStream in) {
        Scanner s = new Scanner(in, "UTF-8").useDelimiter("\\A");
        return s.hasNext() ? s.next() : "";
    }

    private String press(String buttons) throws Exception { return press("me", buttons); }

    private String press(String client, String buttons) throws Exception {
        HttpURLConnection c = open("/dashboard/control?client=" + client + "&n=" + ++n + "&" + buttons);
        c.setRequestMethod("POST");
        c.setRequestProperty("X-Dashboard", "1");
        return text(c.getInputStream());
    }

    private void hold(String buttons, double seconds) throws Exception {
        for (int i = 0; i < seconds * 10; i++) { press(buttons); ds.run(0.1); }
    }

    private JSONObject data() throws Exception { return new JSONObject(text(open("/dashboard/data?since=0").getInputStream())); }

    @Test public void onlyMovesWhileAButtonIsHeld() throws Exception {
        run(new Test11DashboardControl());
        assertEquals("a button that was already down at the start is ignored", "let go", press(FORWARD));
        ds.run(0.2);
        assertFalse(robot.anythingRunning());

        assertEquals("ok", press(NOTHING));
        hold(FORWARD, 1);
        assertTrue("drives forward", robot.truth().x > 5);

        ds.run(0.6); // the page went quiet
        assertFalse("stops by itself when the connection is lost", robot.anythingRunning());
        assertEquals("does not start again by itself", "let go", press(FORWARD));
        ds.run(0.2);
        assertFalse(robot.anythingRunning());

        press(NOTHING);
        hold("move=NONE&launcher=1&rpm=2000&intake=1", 0.5);
        assertTrue("launcher and intake run", robot.launcher.command > 0 && robot.intake.command > 0);
        assertEquals("a second computer has to wait", "busy", press("other", NOTHING));
        press(NOTHING);
        ds.run(0.2);
        assertFalse(robot.anythingRunning());
    }

    @Test public void drivesToASpotAndShowsLiveData() throws Exception {
        run(new Test11DashboardControl());
        press(NOTHING + "&setX=-48&setY=-24&setH=0");
        ds.run(0.2);
        robot.place(new Pose2d(-48, -24, 0));
        press(NOTHING);
        hold("move=DRIVE_TO&x=-24&y=0&h=90&power=0.6", 0.5);
        data();
        hold("move=DRIVE_TO&x=-24&y=0&h=90&power=0.6", 3);
        JSONObject d = data(), now = d.getJSONObject("now"), pose = now.getJSONObject("pose");
        assertEquals("running", d.getString("state"));
        assertEquals("Test 11: Dashboard Control", d.getString("program"));
        assertTrue(d.getBoolean("remote"));
        assertEquals("the page shows where the robot really is", robot.truth().x, pose.getDouble("x"), 1.5);
        assertEquals(robot.truth().y, pose.getDouble("y"), 1.5);
        assertEquals("arrived", -24, robot.truth().x, 2);
        assertEquals("arrived", 0, robot.truth().y, 2);
        assertEquals(13.0, now.getDouble("battery"), 0.01);
        assertEquals(4, now.getJSONArray("wheels").length());
        assertTrue("path", d.getJSONArray("samples").length() > 40);
    }

    @Test public void matchProgramsCanOnlyBeWatched() throws Exception {
        run(new TeleOpRed());
        assertEquals("closed", press(NOTHING));
        assertEquals("closed", press(FORWARD));
        ds.run(0.3);
        assertFalse("nothing moves", robot.anythingRunning());
        assertFalse(data().getBoolean("remote"));
        assertEquals("RED TeleOp - BIOBUZZ", data().getString("program"));
    }

    @Test public void otherWebsitesCannotMoveTheRobot() throws Exception {
        run(new Test11DashboardControl());
        HttpURLConnection noHeader = open("/dashboard/control?client=x&n=1&move=NONE");
        noHeader.setRequestMethod("POST");
        assertEquals(403, noHeader.getResponseCode());
        assertEquals("GET is not enough", 403, open("/dashboard/control?client=x&n=1&move=NONE").getResponseCode());
        press("move=STICKS&forward=NaN&power=99&launcher=1&rpm=Infinity"); // odd numbers must not crash it
        ds.run(0.3);
    }

    @Test public void pageAndCamera() throws Exception {
        run(new Test11DashboardControl());
        assertTrue(text(open("/dashboard").getInputStream()).contains("LionBots Dashboard"));
        SimCamera camera = new SimCamera();
        camera.robot = robot;
        HttpURLConnection video = open("/dashboard/camera");
        assertTrue(video.getContentType(), video.getContentType().startsWith("multipart/x-mixed-replace"));
        byte[] some = new byte[8];
        assertEquals(8, video.getInputStream().read(some));
        video.disconnect();
    }
}
