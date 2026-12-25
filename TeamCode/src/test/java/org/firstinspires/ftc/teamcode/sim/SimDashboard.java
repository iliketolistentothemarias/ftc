package org.firstinspires.ftc.teamcode.sim;

import com.qualcomm.robotcore.util.WebHandlerManager;

import org.firstinspires.ftc.robotcore.internal.webserver.WebHandler;
import org.firstinspires.ftc.teamcode.config.FieldPoses;
import org.firstinspires.ftc.teamcode.dashboard.DashboardServer;
import org.firstinspires.ftc.teamcode.opmodes.AutoRed;
import org.firstinspires.ftc.teamcode.tests.Test11DashboardControl;
import org.firstinspires.ftc.teamcode.util.Alliance;

import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.util.HashMap;
import java.util.Map;

import fi.iki.elonen.NanoHTTPD;

/**
 * Try the dashboard with a pretend robot, no hub needed:
 *
 *   ./gradlew :TeamCode:dashboardDemo                  then open http://localhost:8090/dashboard
 *   ./gradlew :TeamCode:dashboardDemo --args=auto      watch the RED Auto instead
 *   ./gradlew :TeamCode:dashboardDemo --args=wheels    a robot with only wheels, waiting 30 s for START
 */
public class SimDashboard extends NanoHTTPD {
    private final Map<String, WebHandler> pages = new HashMap<>();

    SimDashboard(int port) throws IOException {
        super("127.0.0.1", port);
        WebHandlerManager manager = SimRobot.fake(WebHandlerManager.class, (name, a) -> {
            if (name.equals("register")) pages.put((String) a[0], (WebHandler) a[1]);
            return null;
        });
        DashboardServer.addTo(manager, () -> Files.newInputStream(new File("src/main/assets/dashboard.html").toPath()));
        start(5000, true);
    }

    @Override public Response serve(IHTTPSession session) {
        WebHandler page = pages.get(session.getUri());
        try {
            return page != null ? page.getResponse(session) : newFixedLengthResponse(Response.Status.NOT_FOUND, MIME_PLAINTEXT, "");
        } catch (IOException | ResponseException e) {
            return newFixedLengthResponse(Response.Status.INTERNAL_ERROR, MIME_PLAINTEXT, String.valueOf(e));
        }
    }

    public static void main(String[] args) throws Exception {
        boolean auto = args.length > 0 && args[0].equals("auto");
        boolean onlyWheels = args.length > 0 && args[0].equals("wheels");
        new SimDashboard(8090);
        System.out.println("Open http://localhost:8090/dashboard   (Ctrl+C to end)");
        SimCamera camera = new SimCamera();
        while (true) {
            SimRobot robot = new SimRobot(Alliance.RED, FieldPoses.Start.BY_OUR_CELL.redPose);
            camera.robot = robot;
            SimDriverStation ds = new SimDriverStation(auto ? new AutoRed() : new Test11DashboardControl(),
                    robot.hardware(!onlyWheels, !onlyWheels, !onlyWheels));
            ds.init(onlyWheels ? 30 : 3);
            ds.start();
            ds.run(auto ? 32 : 3600);
            ds.stop();
            SimDriverStation.sleep(4000);
        }
    }
}
