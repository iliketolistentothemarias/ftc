package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.opmodes.TeleOpRed;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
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
import java.util.Collections;
import java.util.Scanner;

/** Uses the dashboard over a real network connection, with a pretend robot. */
public class DashboardSimTest {
    private static final String FORWARD = "move=STICKS&forward=1&power=0.4", NOTHING = "move=NONE";
    private SimDashboard server;
    private SimRobot robot;
    private SimDriverStation ds;
    private int n = 0;

    @Before public void startServer() throws Exception { server = new SimDashboard(0); }
    @After public void stop() {
        server.stop();
        if (ds != null) ds.stop();
    }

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
        ds.opMode.gamepad1.x = true; // autopilot off, or the launcher spins up by itself
        ds.run(0.3);
        ds.opMode.gamepad1.x = false;
        ds.run(0.3);
        assertEquals("closed", press(NOTHING));
        assertEquals("closed", press(FORWARD));
        ds.run(0.3);
        assertFalse("nothing moves", robot.anythingRunning());
        assertFalse(data().getBoolean("remote"));
        assertEquals("RED TeleOp - BIOBUZZ", data().getString("program"));
    }

    private String problemWith(String name) throws Exception {
        org.json.JSONArray parts = data().getJSONObject("setup").getJSONArray("parts");
        for (int i = 0; i < parts.length(); i++) {
            if (parts.getJSONObject(i).getString("name").equals(name)) return parts.getJSONObject(i).getString("problem");
        }
        throw new AssertionError(name + " is not in the parts list");
    }

    /** What we saw on the real robot: only wheels in the configuration, and INIT pressed but not START. */
    @Test public void saysWhatIsWrongWithTheConfiguration() throws Exception {
        robot = new SimRobot(Alliance.RED, new Pose2d(0, 0, 0));
        HardwareMap map = robot.hardware(false, false, false);
        map.put("Left_Intake", robot.servo(robot.leftIntake));
        map.put("launcher", robot.servo(robot.windmill));
        ds = new SimDriverStation(new Test11DashboardControl(), map);
        ds.init(0.5);
        assertEquals("init", data().getString("state"));
        assertTrue("the page can say: press START", data().getBoolean("remoteProgram"));
        assertFalse(data().getBoolean("remote"));
        assertEquals("", problemWith("frontLeft"));
        assertTrue(problemWith("intake"), problemWith("intake").startsWith("Not in the configuration"));
        assertTrue(problemWith("leftIntake"), problemWith("leftIntake").startsWith("Rename \"Left_Intake\""));
        assertTrue(problemWith("launcher"), problemWith("launcher").startsWith("Set up as Continuous Rotation Servo"));
    }

    /** Without wheels the program cannot run at all. The page must still say why. */
    @Test public void explainsEvenWhenTheProgramCannotStart() throws Exception {
        robot = new SimRobot(Alliance.RED, new Pose2d(0, 0, 0));
        ds = new SimDriverStation(new Test11DashboardControl(), new SimRobot.SimHardwareMap());
        try {
            ds.init(0.5);
            throw new IllegalStateException("should not run without wheels");
        } catch (AssertionError expected) { /* the Driver Station shows this error too */ }
        assertTrue(problemWith("frontLeft"), problemWith("frontLeft").contains("frontLeft"));
        ds = null;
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
        RobotConfig.CAMERA_VIDEO_PORT = 1; // nothing there
        assertEquals(500, open("/dashboard/camera").getResponseCode());
        String why = data().getString("videoProblem");
        assertTrue("asks the camera (.1), not the hub's end of the cable: " + why, why.startsWith("127.0.0.1:1/"));

        SimCamera camera = new SimCamera();
        camera.robot = robot;
        playsVideo();
        camera.pageFirst = true;
        playsVideo();
        assertEquals("", data().getString("videoProblem"));
        assertTrue(data().getJSONObject("now").getJSONObject("camera").getBoolean("answering"));
    }

    private String color(boolean on) throws Exception {
        HttpURLConnection c = open("/dashboard/color?exposure=20&on=" + (on ? 1 : 0));
        c.setRequestMethod("POST");
        c.setRequestProperty("X-Dashboard", "1");
        return text(c.getInputStream());
    }

    /** What we saw on the real robot: the AprilTag pipeline sends black and white. */
    @Test public void switchesTheCameraToColorAndBack() throws Exception {
        SimCamera camera = new SimCamera();
        run(new Test11DashboardControl());
        camera.robot = robot;
        assertFalse(camera.inColor());
        assertEquals(403, open("/dashboard/color?on=1").getResponseCode());

        assertEquals("", color(true));
        assertTrue(camera.inColor());
        ds.run(0.3);
        assertTrue(data().getJSONObject("now").getJSONObject("camera").getBoolean("color"));
        assertEquals(RobotConfig.PIPELINE_COLOR, data().getJSONObject("now").getJSONObject("camera").getInt("pipeline"));
        assertTrue("nothing saved on the camera", camera.saved.isEmpty());
        hold("move=AIM_AT_HIVE&power=0.4", 0.5);
        assertTrue("the robot's loop leaves the color picture alone", camera.inColor());

        assertEquals("", color(false));
        assertEquals(RobotConfig.PIPELINE_APRILTAG, robot.cameraSlot);
        assertFalse(camera.inColor());

        camera.takesTemporarySettings = false; // then it saves a color pipeline in the spare slot
        assertEquals("", color(true));
        assertTrue(camera.inColor());
        assertEquals("only the spare slot", Collections.singleton(RobotConfig.PIPELINE_COLOR), camera.saved.keySet());
        assertEquals("", color(false));

        String byHand = "{\"desc\":\"mine\",\"kind\":\"pipe_viewfinder\"}";
        camera.saved.put(RobotConfig.PIPELINE_COLOR, byHand);
        assertEquals("a slot set to color by hand is fine as it is", "", color(true));
        assertEquals(byHand, camera.saved.get(RobotConfig.PIPELINE_COLOR));
        assertEquals("", color(false));

        String theirs = "{\"desc\":\"mine\",\"kind\":\"pipe_fiducial\"}";
        camera.saved.put(RobotConfig.PIPELINE_COLOR, theirs);
        assertTrue(color(true).contains("black and white"));
        assertEquals("never saves over somebody's work", theirs, camera.saved.get(RobotConfig.PIPELINE_COLOR));
        assertEquals("stays on the picked pipeline", RobotConfig.PIPELINE_COLOR, robot.cameraSlot);
    }

    @Test public void matchProgramsKeepTheirCamera() throws Exception {
        SimCamera camera = new SimCamera();
        run(new TeleOpRed());
        camera.robot = robot;
        assertTrue(color(true).contains("only switch the picture in Test 11"));
        assertEquals(RobotConfig.PIPELINE_APRILTAG, robot.cameraSlot);
    }

    private void playsVideo() throws Exception {
        HttpURLConnection video = open("/dashboard/camera");
        assertTrue(video.getContentType(), video.getContentType().startsWith("multipart/x-mixed-replace"));
        byte[] some = new byte[8];
        assertEquals(8, video.getInputStream().read(some));
        video.disconnect();
    }
}
