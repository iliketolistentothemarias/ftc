package org.firstinspires.ftc.teamcode.dashboard;

import android.content.Context;

import com.qualcomm.ftccommon.configuration.RobotConfigFileManager;
import com.qualcomm.robotcore.util.WebHandlerManager;

import org.firstinspires.ftc.ftccommon.external.WebHandlerRegistrar;
import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.json.JSONException;

import java.io.FilterInputStream;
import java.io.IOException;
import java.io.InputStream;
import java.net.HttpURLConnection;
import java.net.URL;

import fi.iki.elonen.NanoHTTPD;
import fi.iki.elonen.NanoHTTPD.IHTTPSession;
import fi.iki.elonen.NanoHTTPD.Method;
import fi.iki.elonen.NanoHTTPD.Response;

/**
 * Adds the dashboard to the web server that already runs on the Control Hub (the one with the
 * Manage page). On the hub's Wi-Fi, open:   http://192.168.43.1:8080/dashboard
 *
 *   /dashboard           the page itself (TeamCode/src/main/assets/dashboard.html)
 *   /dashboard/data      live data            (from Dashboard)
 *   /dashboard/control   the page's buttons   (to RemoteControls)
 *   /dashboard/camera    the Limelight's live video, passed along
 *   /dashboard/color     switches the Limelight to a color picture and back
 */
public final class DashboardServer {
    private DashboardServer() {}

    public interface PageOpener { InputStream open() throws IOException; }

    /** The Robot Controller app calls this by itself when it starts. */
    @WebHandlerRegistrar
    public static void addToHub(Context context, WebHandlerManager server) {
        Dashboard.findConfigurationNameWith(() -> new RobotConfigFileManager().getActiveConfig().getName());
        addTo(server, () -> context.getAssets().open("dashboard.html"));
    }

    public static void addTo(WebHandlerManager server, PageOpener page) {
        server.register("/dashboard", session -> fresh(NanoHTTPD.newChunkedResponse(
                Response.Status.OK, "text/html; charset=utf-8", page.open())));
        server.register("/dashboard/data", DashboardServer::data);
        server.register("/dashboard/control", DashboardServer::control);
        server.register("/dashboard/camera", session -> camera());
        server.register("/dashboard/color", DashboardServer::color);
    }

    private static Response data(IHTTPSession session) {
        long since = 0;
        try {
            since = Long.parseLong(String.valueOf(session.getParms().get("since")));
        } catch (NumberFormatException e) { /* send everything */ }
        try {
            return fresh(NanoHTTPD.newFixedLengthResponse(Response.Status.OK, "application/json",
                    Dashboard.read(since).toString()));
        } catch (JSONException e) {
            return text(Response.Status.INTERNAL_ERROR, "Could not read the robot: " + e.getMessage());
        }
    }

    /**
     * The X-Dashboard header proves this came from our own page: a browser does not let another
     * website send it. So nobody's random web page can move the robot.
     */
    private static Response control(IHTTPSession session) {
        if (!fromOurPage(session)) return forbidden();
        return text(Response.Status.OK, RemoteControls.receive(session.getParms()));
    }

    private static boolean fromOurPage(IHTTPSession session) {
        return session.getMethod() == Method.POST && "1".equals(session.getHeaders().get("x-dashboard"));
    }

    private static Response forbidden() {
        return text(Response.Status.FORBIDDEN, "Only the dashboard page can do this");
    }

    /** Answers with nothing when it worked, or with the problem. */
    private static Response color(IHTTPSession session) {
        if (!fromOurPage(session)) return forbidden();
        int exposureMs = 15;
        try {
            exposureMs = Math.max(1, Math.min(33, Integer.parseInt(String.valueOf(session.getParms().get("exposure")))));
        } catch (NumberFormatException e) { /* use the usual one */ }
        return text(Response.Status.OK, Dashboard.lookInColor("1".equals(session.getParms().get("on")), exposureMs));
    }

    /** Passes the camera's video along. Tries each place a Limelight may offer it. */
    private static Response camera() {
        String host = Dashboard.cameraHost();
        if (host == null) return noVideo("No program has found the camera yet. Press INIT on the Driver Hub.");
        int port = RobotConfig.CAMERA_VIDEO_PORT;
        String[] places = {":" + port + "/", ":" + port + "/stream.mjpg", ":" + (port + 2) + "/"};
        StringBuilder problems = new StringBuilder();
        for (String place : places) {
            HttpURLConnection connection = null;
            try {
                connection = (HttpURLConnection) new URL("http://" + host + place).openConnection();
                connection.setConnectTimeout(1500);
                connection.setReadTimeout(3000);
                InputStream video = connection.getInputStream();
                String type = String.valueOf(connection.getContentType());
                if (type.startsWith("multipart/") || type.startsWith("image/")) {
                    Dashboard.videoProblem("");
                    return fresh(NanoHTTPD.newChunkedResponse(Response.Status.OK, type, closing(video, connection)));
                }
                problems.append(host).append(place).append(" sent ").append(type).append(", not video. ");
            } catch (IOException e) {
                problems.append(host).append(place).append(": ").append(e.getMessage()).append(". ");
            }
            if (connection != null) connection.disconnect();
        }
        return noVideo(problems.toString().trim());
    }

    private static Response noVideo(String problem) {
        Dashboard.videoProblem(problem);
        return text(Response.Status.INTERNAL_ERROR, problem);
    }

    /** The video never ends, so hang up on the camera when the page is closed. */
    private static InputStream closing(InputStream video, HttpURLConnection connection) {
        return new FilterInputStream(video) {
            @Override public void close() { connection.disconnect(); }
        };
    }

    private static Response text(Response.Status status, String message) {
        return fresh(NanoHTTPD.newFixedLengthResponse(status, NanoHTTPD.MIME_PLAINTEXT, message));
    }

    private static Response fresh(Response r) {
        r.addHeader("Cache-Control", "no-store");
        return r;
    }
}
