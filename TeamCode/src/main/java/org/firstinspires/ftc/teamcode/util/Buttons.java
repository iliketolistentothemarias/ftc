package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.robotcore.hardware.Gamepad;

/** Detects the moment a button goes down, so one press = one action. Call update() once per loop. */
public final class Buttons {
    private final Gamepad pad;
    private final Gamepad prev = new Gamepad();
    private final Gamepad now = new Gamepad();

    public Buttons(Gamepad pad) { this.pad = pad; }

    public void update() {
        prev.copy(now);
        now.copy(pad);
    }

    public boolean a() { return now.a && !prev.a; }
    public boolean b() { return now.b && !prev.b; }
    public boolean x() { return now.x && !prev.x; }
    public boolean y() { return now.y && !prev.y; }
    public boolean up() { return now.dpad_up && !prev.dpad_up; }
    public boolean down() { return now.dpad_down && !prev.dpad_down; }
    public boolean left() { return now.dpad_left && !prev.dpad_left; }
    public boolean right() { return now.dpad_right && !prev.dpad_right; }
    public boolean back() { return now.back && !prev.back; }
    public boolean start() { return now.start && !prev.start; }
}
