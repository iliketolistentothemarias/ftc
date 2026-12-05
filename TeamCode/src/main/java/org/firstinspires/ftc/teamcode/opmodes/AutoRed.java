package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.util.Alliance;

@Autonomous(name = "RED Auto - BIOBUZZ", group = "BIOBUZZ", preselectTeleOp = "RED TeleOp - BIOBUZZ")
public class AutoRed extends BioBuzzAuto {
    @Override protected Alliance alliance() { return Alliance.RED; }
}
