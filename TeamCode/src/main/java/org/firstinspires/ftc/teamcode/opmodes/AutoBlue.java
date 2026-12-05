package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.util.Alliance;

@Autonomous(name = "BLUE Auto - BIOBUZZ", group = "BIOBUZZ", preselectTeleOp = "BLUE TeleOp - BIOBUZZ")
public class AutoBlue extends BioBuzzAuto {
    @Override protected Alliance alliance() { return Alliance.BLUE; }
}
