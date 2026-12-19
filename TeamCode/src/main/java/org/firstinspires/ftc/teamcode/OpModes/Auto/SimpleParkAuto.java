package org.firstinspires.ftc.teamcode.OpModes.Auto;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.LookupTable.LookupTable;
import org.firstinspires.ftc.teamcode.Other.Alliances;
import org.firstinspires.ftc.teamcode.PedroPathing.Constants;
import org.firstinspires.ftc.teamcode.PedroPathing.Poses;
import org.firstinspires.ftc.teamcode.Subsystems.Robot;

/**
 * Simple auto: optionally shoot the preload from the start pose, then drive to park.
 * Subclasses pick the alliance, start pose, whether to shoot, and the drive route.
 * The turret is assumed to start pointing straight forward (0 degrees).
 */
public abstract class SimpleParkAuto extends LinearOpMode {
    /** Time for the flywheel to spin up and the turret to aim before feeding. */
    public static long SPIN_UP_MS = 1000;
    /** How long the transfer runs to fire the preload. */
    public static long FEED_MS = 1000;

    protected Follower follower;
    protected Robot robot;
    protected Servo hood;
    private boolean shooting = false;

    public abstract Alliances alliance();
    public abstract Pose startPose();
    public abstract boolean shootPreload();
    /** The drive from the start pose to the park pose. */
    public abstract Command route();

    @Override
    public void runOpMode() throws InterruptedException {
        Scheduler.reset();
        Constants.alliance = alliance();
        follower = Constants.create(hardwareMap);
        robot = new Robot(hardwareMap, telemetry, follower);
        follower.setPose(startPose());
        hood = hardwareMap.get(Servo.class, "hood");
        Poses.autoPose = startPose();
        Poses.autoTurretAngle = robot.turret.getCurrentAngle();

        telemetry.addData("Start pose", startPose().toString());
        telemetry.addData("Shoots preload", shootPreload());
        telemetry.update();
        waitForStart();

        schedule(shootPreload() ? sequential(shootPreloadCommand(), route()) : route());

        while (opModeIsActive()) {
            follower.update();
            Poses.autoPose = follower.pose();
            Scheduler.execute();

            if (shootPreload()) {
                // Keep the turret on the goal the whole auto so TeleOp starts aimed
                Pose goal = Poses.closestGoal(follower);
                robot.turret.aimAtFieldPoint(goal);
                double d = Poses.distanceToGoal(goal, follower);
                hood.setPosition(Range.clip(LookupTable.hood(d), 0.15, 0.55));
            }
            if (shooting) {
                robot.launcher.startLauncher();
            } else {
                robot.launcher.stopLauncher();
            }
            robot.turret.update();   // runs the turret controller; without it the turret never moves
            Poses.autoTurretAngle = robot.turret.getCurrentAngle();

            telemetry.addData("X", follower.pose().x());
            telemetry.addData("Y", follower.pose().y());
            telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
            telemetry.addData("Turret angle", robot.turret.getCurrentAngle());
            telemetry.addData("Follower Mode", follower.mode());
            telemetry.update();
        }
    }

    private Command shootPreloadCommand() {
        return sequential(
                instant(() -> { shooting = true; robot.intake.startMotor(); }),
                waitMs(SPIN_UP_MS),
                robot.transfer.run(FEED_MS),
                instant(() -> { shooting = false; robot.intake.stopMotor(); })
        );
    }
}
