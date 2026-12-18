package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Other.Alliances;
import org.firstinspires.ftc.teamcode.PedroPathing.Constants;
import org.firstinspires.ftc.teamcode.PedroPathing.Paths;
import org.firstinspires.ftc.teamcode.PedroPathing.Poses;
import org.firstinspires.ftc.teamcode.Subsystems.Robot;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;


public abstract class MainAuto_Up_Solo extends LinearOpMode {
    private Follower follower;
    protected Robot robot;

    @Override
    public void runOpMode() throws InterruptedException {
        Scheduler.reset();

        robot = new Robot(hardwareMap,telemetry,follower);
        follower = Constants.create(hardwareMap);
        follower.setPose(alliance() == Alliances.RED ? Poses.RED_START_UP : Poses.BLUE_START_UP);
        schedule(autoRoutine());
        follower.update();
        waitForStart();
        while(opModeIsActive()){
            follower.update();
            Scheduler.execute();
            telemetry.addData("X", follower.pose().x());
            telemetry.addData("Y", follower.pose().y());
            telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
            telemetry.addData("Follower Mode", follower.mode());
            telemetry.update();
        }
    }

    private Command autoRoutine() {
        return sequential(
                instant(()->{robot.intake.startMotor();robot.launcher.startLauncher();}),
                waitMs(1000),
                robot.transfer.run(1000),
                follow(follower, Paths.grabCorner(alliance())),
                robot.transfer.run(1000),
                follow(follower,Paths.goToFlower1(alliance())),
                instant(()->{robot.flowerRamp.down();}),
                follow(follower,Paths.pickUp1(alliance())),
                waitMs(1000),
                follow(follower,Paths.toShootPos(alliance())),
                instant(()->{robot.flowerRamp.up();}),
                robot.transfer.run(1000),
                follow(follower,Paths.goToFlower2(alliance())),
                follow(follower,Paths.pickUp2(alliance())),
                waitMs(1000),
                robot.transfer.run(1000),
                follow(follower,Paths.park(alliance()))
        );
    }

    public abstract Alliances alliance();
}
