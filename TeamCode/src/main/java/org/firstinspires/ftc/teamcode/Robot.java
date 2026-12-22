package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.dashboard.Dashboard;
import org.firstinspires.ftc.teamcode.odometry.Odometry;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Launcher;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDrive;
import org.firstinspires.ftc.teamcode.util.Hw;
import org.firstinspires.ftc.teamcode.util.Pose2d;
import org.firstinspires.ftc.teamcode.vision.Vision;

import java.util.List;

/** The whole robot. Build one in every OpMode and call update() once per loop. */
public class Robot {
    public final MecanumDrive drive;
    public final Odometry odometry;
    public final Intake intake;
    public final Launcher launcher;
    public final Vision vision;

    private final List<LynxModule> hubs;
    private final List<VoltageSensor> voltageSensors;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double loopMs = 0;

    /** In an OpMode: new Robot(this) */
    public Robot(OpMode opMode) {
        Dashboard.programStarting(opMode);
        HardwareMap map = opMode.hardwareMap;
        Hw.missing.clear();
        // Bulk reads: one USB transaction per hub per loop for all encoders = much faster loops.
        hubs = map.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        drive = new MecanumDrive(map);
        odometry = new Odometry(map, drive);
        intake = new Intake(map);
        launcher = new Launcher(map);
        vision = new Vision(map);
        voltageSensors = map.getAll(VoltageSensor.class);
        Dashboard.robotReady(this);
        loopTimer.reset();
    }

    /** Refresh sensors and odometry. Call exactly once at the top of every loop. */
    public void update() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        odometry.update();
        loopMs = loopTimer.milliseconds();
        loopTimer.reset();
        Dashboard.record(this); // live data for the laptop
    }

    public Pose2d pose() { return odometry.getPose(); }

    public double loopMs() { return loopMs; }

    /** Battery voltage. A fresh reading takes a few ms, so don't ask every loop. */
    public double batteryVolts() {
        double lowest = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : voltageSensors) {
            double volts = sensor.getVoltage();
            if (volts > 0) lowest = Math.min(lowest, volts);
        }
        return Double.isInfinite(lowest) ? 0 : lowest;
    }

    public void stopAll() {
        drive.stop();
        intake.stop();
        launcher.stop();
    }

    public void addTelemetry(Telemetry t) {
        t.addData("Position (x, y, heading)", pose());
        t.addData("Odometry", odometry.status());
        t.addData("Launcher rpm", "%.0f / %.0f %s", launcher.getRpm(), launcher.getTargetRpm(),
                launcher.atSpeed() ? "READY" : "");
        t.addData("Loop", "%.0f ms", loopMs);
        if (!Hw.missing.isEmpty()) t.addData("NOT FOUND in config", Hw.missingSummary());
    }
}
