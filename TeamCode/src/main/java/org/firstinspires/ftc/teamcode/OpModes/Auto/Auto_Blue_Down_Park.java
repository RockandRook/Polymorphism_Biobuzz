package org.firstinspires.ftc.teamcode.OpModes.Auto;

import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.Other.Alliances;
import org.firstinspires.ftc.teamcode.PedroPathing.Paths;
import org.firstinspires.ftc.teamcode.PedroPathing.Poses;

@Autonomous(name = "Blue, Down, Park Only", group = "Simple", preselectTeleOp = "JustinControls")
public class Auto_Blue_Down_Park extends SimpleParkAuto {
    @Override public Alliances alliance() { return Alliances.BLUE; }
    @Override public Pose startPose() { return Poses.BLUE_START_DOWN; }
    @Override public boolean shootPreload() { return false; }
    @Override public Command route() {
        return sequential(
                follow(follower, Paths.toParkApproach(Alliances.BLUE)),
                follow(follower, Paths.backIntoPark(Alliances.BLUE)));
    }
}
