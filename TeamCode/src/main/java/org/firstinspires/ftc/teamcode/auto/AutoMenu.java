package org.firstinspires.ftc.teamcode.auto;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.FieldPoses;
import org.firstinspires.ftc.teamcode.util.Buttons;

/** The choices the drive coach makes on gamepad 1 during INIT. */
public class AutoMenu {
    public FieldPoses.Start start = FieldPoses.Start.HIVE_SIDE;
    public int delaySeconds = 0;
    public boolean collectMore = true;
    public boolean park = true;

    /** Call every INIT loop, after pad.update(). */
    public void update(Buttons pad) {
        FieldPoses.Start[] all = FieldPoses.Start.values();
        if (pad.up()) start = all[(start.ordinal() + 1) % all.length];
        if (pad.down()) start = all[(start.ordinal() + all.length - 1) % all.length];
        if (pad.right()) delaySeconds = Math.min(15, delaySeconds + 1);
        if (pad.left()) delaySeconds = Math.max(0, delaySeconds - 1);
        if (pad.x()) collectMore = !collectMore;
        if (pad.y()) park = !park;
    }

    public void show(Telemetry t, boolean cameraFound) {
        t.addData("Start (dpad up/down)", start.label);
        t.addData("Delay (dpad left/right)", "%d s", delaySeconds);
        t.addData("Collect more POLLEN (X)", !cameraFound ? "off (no Limelight)" : collectMore ? "ON" : "off");
        t.addData("Park (Y)", park ? "ON" : "off");
        if (!FieldPoses.MEASURED) {
            t.addLine("!! FieldPoses.java still has PLACEHOLDER positions. Keep a hand on STOP.");
        }
    }
}
