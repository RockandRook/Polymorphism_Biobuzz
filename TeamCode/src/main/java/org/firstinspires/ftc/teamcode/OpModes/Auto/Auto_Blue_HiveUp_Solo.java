package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.OpModes.TeleOp.JustinControls;
import org.firstinspires.ftc.teamcode.Other.Alliances;
import org.firstinspires.ftc.teamcode.PedroPathing.Constants;

@Autonomous(name = "Blue, Hive Up, Solo", preselectTeleOp = "JustinControls")
public class Auto_Blue_HiveUp_Solo extends MainAuto_Up_Solo{
    @Override
    public Alliances alliance(){
        return Alliances.BLUE;
    }
}