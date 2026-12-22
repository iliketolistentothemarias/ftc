package org.firstinspires.ftc.teamcode.vision;

import org.firstinspires.ftc.teamcode.config.RobotConfig;
import org.json.JSONException;
import org.json.JSONObject;

import java.io.IOException;
import java.io.InputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.util.Iterator;
import java.util.Scanner;

/**
 * Makes the Limelight send a COLOR picture, for the dashboard. (Its AprilTag pipeline
 * sends black and white.) Uses a spare pipeline slot, so our AprilTag and pollen pipelines stay as
 * they are.
 *
 * It first changes the spare slot only until the next switch or restart. If the Limelight does not
 * accept that, it saves a color pipeline there, but only when nobody has set that slot up yet.
 *
 * Slow (it waits for the camera), so never call this from the robot's loop.
 */
final class ColorPicture {
    /** GRAY is the AprilTag type, the only one that sends black and white. */
    private static final String COLOR = "pipe_color", GRAY = "pipe_fiducial";
    private static final int CONNECT_MS = 1500, READ_MS = 5000, SWITCH_MS = 3000;
    private static final int SLOT = RobotConfig.PIPELINE_COLOR;
    private static final String BY_HAND = " Set it by hand: plug the Limelight into a laptop, open limelight.local:5801,"
            + " choose pipeline " + SLOT + " and set its type to the color one (Color / Retroreflective).";

    private final String address;

    ColorPicture(String cameraHost) { address = "http://" + cameraHost + ":" + RobotConfig.CAMERA_SETTINGS_PORT; }

    /**
     * Call this after switching to the spare slot. Returns "" when it sends color, or what is wrong.
     * A slot that somebody already set to a color type is used as it is.
     */
    String setUp(int exposureMs) {
        try {
            JSONObject slot = new JSONObject(ask("GET", "/pipeline-atindex?index=" + SLOT, null));
            String typeSetting = typeSetting(slot);
            JSONObject blank = null;
            if (typeSetting == null) {
                blank = new JSONObject(ask("GET", "/pipeline-default", null));
                typeSetting = typeSetting(blank);
            }
            JSONObject change = new JSONObject();
            boolean gray = GRAY.equals(slot.optString(typeSetting, GRAY));
            if (typeSetting != null && gray) change.put(typeSetting, COLOR);
            if (slot.has("exposure") || (blank != null && blank.has("exposure"))) change.put("exposure", exposureMs * 100); // in 0.01 ms
            if (change.length() > 0) ask("POST", "/update-pipeline", change.toString());
            if (isColor()) return "";

            // Not accepted for a short time only, so save it, but never over somebody's work.
            if (typeSetting == null) return "This Limelight does not say how to change its pipeline type." + BY_HAND;
            if (blank == null) blank = new JSONObject(ask("GET", "/pipeline-default", null));
            if (!same(slot, blank)) return "Pipeline " + SLOT + " is black and white." + BY_HAND;
            for (Iterator<String> names = change.keys(); names.hasNext(); ) {
                String name = names.next();
                blank.put(name, change.get(name));
            }
            ask("POST", "/upload-pipeline?index=" + SLOT, blank.toString());
            ask("POST", "/pipeline-switch?index=" + SLOT, null);
            return isColor() ? "" : "Pipeline " + SLOT + " is still black and white." + BY_HAND;
        } catch (IOException | JSONException e) {
            return "On pipeline " + SLOT + ", but the Limelight did not take the color settings (" + e.getMessage() + ")." + BY_HAND;
        }
    }

    /** Every pipeline names its type with a word like "pipe_fiducial". Which setting holds it? */
    private static String typeSetting(JSONObject pipeline) {
        for (Iterator<String> names = pipeline.keys(); names.hasNext(); ) {
            String name = names.next();
            if (pipeline.optString(name).startsWith("pipe_")) return name;
        }
        return null;
    }

    private static boolean same(JSONObject a, JSONObject b) {
        if (a.length() != b.length()) return false;
        for (Iterator<String> names = a.keys(); names.hasNext(); ) {
            String name = names.next();
            if (!a.optString(name).equals(b.optString(name))) return false;
        }
        return true;
    }

    /** Asks the camera itself, because a settings change can be ignored without an error. */
    private boolean isColor() throws IOException, JSONException {
        long end = System.nanoTime() + SWITCH_MS * 1_000_000L;
        do {
            JSONObject status = new JSONObject(ask("GET", "/status", null));
            String type = status.optString("pipelineType");
            if (status.optInt("pipelineIndex", SLOT) == SLOT && !type.isEmpty() && !type.equals(GRAY)) return true;
            try {
                Thread.sleep(150);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                return false;
            }
        } while (System.nanoTime() < end);
        return false;
    }

    private String ask(String method, String path, String send) throws IOException {
        HttpURLConnection c = (HttpURLConnection) new URL(address + path).openConnection();
        try {
            c.setRequestMethod(method);
            c.setConnectTimeout(CONNECT_MS);
            c.setReadTimeout(READ_MS);
            if (method.equals("POST")) {
                byte[] body = (send == null ? "" : send).getBytes("UTF-8");
                c.setDoOutput(true);
                c.setRequestProperty("Content-Type", "application/json");
                c.setFixedLengthStreamingMode(body.length);
                c.getOutputStream().write(body);
            }
            int code = c.getResponseCode();
            if (code != HttpURLConnection.HTTP_OK) throw new IOException(path + " answered " + code);
            try (InputStream in = c.getInputStream()) {
                Scanner all = new Scanner(in, "UTF-8").useDelimiter("\\A");
                return all.hasNext() ? all.next() : "";
            }
        } finally {
            c.disconnect();
        }
    }
}
