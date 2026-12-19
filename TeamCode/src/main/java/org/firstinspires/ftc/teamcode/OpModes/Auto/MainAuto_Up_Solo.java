package org.firstinspires.ftc.teamcode.OpModes.Auto;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.LookupTable.LookupTable;
import org.firstinspires.ftc.teamcode.Other.Alliances;
import org.firstinspires.ftc.teamcode.PedroPathing.Constants;
import org.firstinspires.ftc.teamcode.PedroPathing.Paths;
import org.firstinspires.ftc.teamcode.PedroPathing.Poses;
import org.firstinspires.ftc.teamcode.Subsystems.Robot;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;


public abstract class MainAuto_Up_Solo extends LinearOpMode {
    private Follower follower;
    protected Robot robot;
    protected Servo hood;

    @Override
    public void runOpMode() throws InterruptedException {
        Scheduler.reset();
        Constants.alliance = alliance();
        follower = Constants.create(hardwareMap);
        robot = new Robot(hardwareMap,telemetry,follower);
        follower.setPose(alliance() == Alliances.RED ? Poses.RED_START_UP : Poses.BLUE_START_UP);
        hood = hardwareMap.get(Servo.class, "hood");
        Poses.autoPose = follower.pose();
        Poses.autoTurretAngle = robot.turret.getCurrentAngle();
        waitForStart();
        schedule(autoRoutine());
        follower.update();

        while(opModeIsActive()){
            follower.update();
            Poses.autoPose = follower.pose();
            Scheduler.execute();
            Pose goal = Poses.closestGoal(follower);
            robot.turret.aimAtFieldPoint(goal);
            robot.turret.update();   // runs the turret controller; aimAtFieldPoint only sets the target
            robot.launcher.startLauncher();
            double d = Poses.distanceToGoal(goal,follower);
            hood.setPosition(Range.clip(LookupTable.hood(d), 0.15, 0.55));
            telemetry.addData("X", follower.pose().x());
            telemetry.addData("Y", follower.pose().y());
            telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
            telemetry.addData("Follower Mode", follower.mode());
            telemetry.update();
            Poses.autoTurretAngle = robot.turret.getCurrentAngle();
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
