package org.firstinspires.ftc.teamcode.auto;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.brain.Brain;
import org.firstinspires.ftc.teamcode.config.FieldPoses;
import org.firstinspires.ftc.teamcode.util.Buttons;

/** The choices the drive coach makes on gamepad 1 during INIT. Agree on them with your partner team. */
public class AutoMenu {
    /** Which POLLEN is ours. Leave some for a partner that also collects. */
    public enum Pollen {
        EVERYTHING("everything on our side"),
        NOT_SIDE_FLOWER("not the side FLOWER (partner takes it)"),
        NOT_FAR_FLOWER("not the far FLOWER (partner takes it)"),
        ONLY_PRELOADS("only our 4 pre-loads");
        final String label;
        Pollen(String label) { this.label = label; }
    }

    public FieldPoses.Start start = FieldPoses.Start.BY_OUR_CELL;
    public int delaySeconds = 0;
    public Pollen pollen = Pollen.EVERYTHING;
    public boolean park = true;

    /** Call every INIT loop, after pad.update(). */
    public void update(Buttons pad) {
        FieldPoses.Start[] all = FieldPoses.Start.values();
        if (pad.up()) start = all[(start.ordinal() + 1) % all.length];
        if (pad.down()) start = all[(start.ordinal() + all.length - 1) % all.length];
        if (pad.right()) delaySeconds = Math.min(15, delaySeconds + 1);
        if (pad.left()) delaySeconds = Math.max(0, delaySeconds - 1);
        if (pad.x()) pollen = Pollen.values()[(pollen.ordinal() + 1) % Pollen.values().length];
        if (pad.y()) park = !park;
    }

    /** Take the POLLEN that is not ours out of the plan. */
    public void applyTo(Brain brain) {
        for (Brain.Source s : brain.sources) {
            if (pollen == Pollen.ONLY_PRELOADS
                    || (pollen == Pollen.NOT_SIDE_FLOWER && s.name.startsWith("side"))
                    || (pollen == Pollen.NOT_FAR_FLOWER && s.name.startsWith("far"))) s.balls = 0;
        }
    }

    public void show(Telemetry t) {
        t.addData("Start (dpad up/down)", start.label);
        t.addData("Delay (dpad left/right)", "%d s", delaySeconds);
        t.addData("POLLEN to collect (X)", pollen.label);
        t.addData("Park (Y)", park ? "ON" : "off");
    }
}
