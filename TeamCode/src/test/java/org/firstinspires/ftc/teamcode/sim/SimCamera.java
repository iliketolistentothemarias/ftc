package org.firstinspires.ftc.teamcode.sim;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.firstinspires.ftc.teamcode.util.Pose2d;

import java.io.BufferedReader;
import java.io.IOException;
import java.io.InputStreamReader;
import java.io.OutputStream;
import java.net.InetAddress;
import java.net.ServerSocket;
import java.net.Socket;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.ArrayList;
import java.util.List;

/** Sends live video like the Limelight does: a simple drawing of what the pretend robot sees. */
class SimCamera {
    private static final int W = 320, H = 240, FLOOR = 0x55585c, WALL = 0x8c9299, POLLEN = 0xf2c400, HIVE = 0xd9534f;
    volatile SimRobot robot;
    /** Some cameras send a web page at "/" and the video at "/stream.mjpg". */
    volatile boolean pageFirst;

    /** Uses any free port and tells the robot code which one. */
    SimCamera() throws IOException {
        ServerSocket server = new ServerSocket(0, 5, InetAddress.getLoopbackAddress());
        RobotConfig.CAMERA_VIDEO_PORT = server.getLocalPort();
        daemon(() -> {
            while (true) {
                Socket viewer = server.accept();
                daemon(() -> send(viewer));
            }
        });
    }

    private interface Job { void run() throws IOException; }

    private static void daemon(Job job) {
        Thread t = new Thread(() -> { try { job.run(); } catch (IOException e) { /* the viewer left */ } });
        t.setDaemon(true);
        t.start();
    }

    private void send(Socket viewer) throws IOException {
        try (Socket s = viewer) {
            OutputStream out = s.getOutputStream();
            String request = new BufferedReader(new InputStreamReader(s.getInputStream())).readLine();
            if (pageFirst && request != null && request.startsWith("GET / ")) {
                out.write("HTTP/1.0 200 OK\r\nContent-Type: text/html\r\n\r\n<img src=stream.mjpg>".getBytes());
                return;
            }
            out.write("HTTP/1.0 200 OK\r\nContent-Type: multipart/x-mixed-replace; boundary=frame\r\n\r\n".getBytes());
            while (true) {
                byte[] picture = picture();
                out.write(("--frame\r\nContent-Type: image/bmp\r\nContent-Length: " + picture.length + "\r\n\r\n").getBytes());
                out.write(picture);
                out.write("\r\n".getBytes());
                out.flush();
                SimDriverStation.sleep(80);
            }
        }
    }

    private byte[] picture() {
        ByteBuffer b = ByteBuffer.allocate(54 + W * H * 3).order(ByteOrder.LITTLE_ENDIAN);
        b.put((byte) 'B').put((byte) 'M').putInt(b.capacity()).putInt(0).putInt(54);
        b.putInt(40).putInt(W).putInt(H).putShort((short) 1).putShort((short) 24).putInt(0).putInt(W * H * 3);
        for (int row = 0; row < H; row++) for (int x = 0; x < W; x++) dot(b, x, row, row < H / 2 ? FLOOR : WALL);
        SimRobot r = robot;
        if (r == null) return b.array();
        Pose2d at = r.truth();
        List<double[]> balls;
        synchronized (r) { balls = new ArrayList<>(r.balls); }
        for (double[] ball : balls) thing(b, at, ball[0], ball[1], -6, 2, POLLEN);
        thing(b, at, r.hive.x, r.hive.y, 14, 7, HIVE);
        return b.array();
    }

    /** A round thing on the field: `up` inches above the camera, with this radius. */
    private static void thing(ByteBuffer b, Pose2d at, double fx, double fy, double up, double radius, int color) {
        double dx = fx - at.x, dy = fy - at.y, cos = Math.cos(at.heading), sin = Math.sin(at.heading);
        double ahead = dx * cos + dy * sin - SimRobot.CAMERA_FORWARD, left = -dx * sin + dy * cos, zoom = W / 2.0;
        if (ahead < 4) return;
        double cx = W / 2.0 - left / ahead * zoom, cy = H / 2.0 + up / ahead * zoom, size = radius / ahead * zoom;
        for (int row = (int) Math.max(0, cy - size); row < Math.min(H, cy + size); row++) {
            for (int x = (int) Math.max(0, cx - size); x < Math.min(W, cx + size); x++) {
                if (Math.hypot(x - cx, row - cy) <= size) dot(b, x, row, color);
            }
        }
    }

    private static void dot(ByteBuffer b, int x, int row, int color) {
        int i = 54 + (row * W + x) * 3;
        b.put(i, (byte) color).put(i + 1, (byte) (color >> 8)).put(i + 2, (byte) (color >> 16));
    }
}
