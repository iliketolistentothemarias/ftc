package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.util.Alliance;

@TeleOp(name = "BLUE TeleOp - BIOBUZZ", group = "BIOBUZZ")
public class TeleOpBlue extends BioBuzzTeleOp {
    @Override protected Alliance alliance() { return Alliance.BLUE; }
}
