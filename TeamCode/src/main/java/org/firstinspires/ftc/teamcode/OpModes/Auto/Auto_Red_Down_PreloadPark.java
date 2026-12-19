package org.firstinspires.ftc.teamcode.OpModes.Auto;

import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Other.Alliances;
import org.firstinspires.ftc.teamcode.PedroPathing.Paths;
import org.firstinspires.ftc.teamcode.PedroPathing.Poses;

@Autonomous(name = "Red, Down, Preload + Park", group = "Simple", preselectTeleOp = "JustinControls")
public class Auto_Red_Down_PreloadPark extends SimpleParkAuto {
    @Override public Alliances alliance() { return Alliances.RED; }
    @Override public Pose startPose() { return Poses.RED_START_DOWN; }
    @Override public boolean shootPreload() { return true; }
    @Override public Command route() {
        return sequential(
                follow(follower, Paths.toParkApproach(Alliances.RED)),
                follow(follower, Paths.backIntoPark(Alliances.RED)));
    }
}
