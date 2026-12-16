package org.firstinspires.ftc.teamcode.OpModes.TeleOp;

import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.teamcode.LookupTable.LookupTable;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Other.Alliances;
import org.firstinspires.ftc.teamcode.PedroPathing.Constants;
import org.firstinspires.ftc.teamcode.PedroPathing.Poses;
import org.firstinspires.ftc.teamcode.Subsystems.DoubleLauncher;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Launcher;
import org.firstinspires.ftc.teamcode.Subsystems.Transfer;
import org.firstinspires.ftc.teamcode.Subsystems.Turret;

public abstract class MainTeleOp extends LinearOpMode {
    protected Follower follower;
    protected Servo hood;
    protected PoseFactory p = PoseFactory.degrees();
    protected Launcher launcher;
    protected Turret turret;
    protected Intake intake;
    protected Transfer transfer;
    protected Servo flower;
    private boolean flowerReleased = true;

    private boolean launcherOn = false;
    double driverHeading; //for where the driver is

    protected void initRobot() {

        flower = hardwareMap.get(Servo.class, "flower");
        flower.setPosition(0.05); //set to 0.05
    }

    protected void initDrive() {
        follower = Constants.create(hardwareMap);
        follower.setPose(Poses.BLUE_START_DOWN);
    }

    /** Field-centric drive from gamepad1. Call every loop (follower.update() is separate). */
    protected void driveWithGamepad1() {
        driverHeading = (Constants.alliance == Alliances.RED) ? 0 : Math.PI;
        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x,
                follower.pose().heading() - driverHeading
        );
        ManualDrive.driveOrHold(follower, powers);
    }

    /** Same goal choice the TeleOp uses. */
    protected Pose closestGoal() {
        boolean red = Constants.alliance == Alliances.RED;
        if (follower.pose().y() < 70.75) return red ? Poses.RED_GOAL_BOTTOM : Poses.BLUE_GOAL_BOTTOM;
        return red ? Poses.RED_GOAL_TOP : Poses.BLUE_GOAL_TOP;
    }

    protected double distanceToGoal(Pose goal) {
        Pose r = follower.pose();
        double pivotX = r.x() + Turret.PIVOT_OFFSET_X_IN * Math.cos(r.heading())
                - Turret.PIVOT_OFFSET_Y_IN * Math.sin(r.heading());
        double pivotY = r.y() + Turret.PIVOT_OFFSET_X_IN * Math.sin(r.heading())
                + Turret.PIVOT_OFFSET_Y_IN * Math.cos(r.heading());
        return Math.hypot(goal.x() - pivotX, goal.y() - pivotY);
    }

    public void runOpMode(){
        //init
        initDrive();
        launcher = new Launcher(hardwareMap,telemetry,follower);
        turret = new Turret(hardwareMap,telemetry,follower);
        transfer = new Transfer(hardwareMap,telemetry);
        intake = new Intake(hardwareMap,telemetry,transfer);
        hood = hardwareMap.get(Servo.class, "hood");
        waitForStart();
        initRobot();
        long lastLoopNanos = System.nanoTime();
        while(opModeIsActive()){
            driveWithGamepad1();

            if(intakeToggle()){
                intake.toggle();
            }
            if(launcherToggle()){
                launcherOn = !launcherOn;
            }
            if(shoot()){
                transfer.startMotor();
            }else{
                transfer.stopMotor();
            }

            Pose goal = closestGoal();
            turret.aimAtFieldPoint(goal);

            double d = distanceToGoal(goal);
            hood.setPosition(Range.clip(LookupTable.hood(d), 0.15, 0.55));
            if (launcherOn) {
                launcher.startLauncher(LookupTable.rpm(d) * 28 / 60.0);   // RPM -> ticks/s
            } else {
                launcher.stopLauncher();
            }
            double actualRpm = launcher.getMotor().getVelocity() * 60.0 / 28;
            telemetry.addData("flywheel rpm", "%.0f / %.0f", actualRpm, LookupTable.rpm(d));

            telemetry.addData("distance", "%.1f in %s", d, LookupTable.inRange(d) ? "" : "(OUTSIDE TABLE)");
            telemetry.addData("table rpm / hood", "%.0f / %.2f", LookupTable.rpm(d), LookupTable.hood(d));

            updateFlowerServo();
            telemetry.addData("Servo Position", flower.getPosition());
            turret.update();
            follower.update();
            telemetry.addData("Aiming at point", goal.toString());
            telemetry.addData("Heading: ", Math.toDegrees(follower.pose().heading()));
            telemetry.addData("Pose: ", follower.pose().x() + " " + follower.pose().y());
            // debug: how long one pass of this loop takes, and battery sag
            long nowNanos = System.nanoTime();
            telemetry.addData("loop time", "%.1f ms", (nowNanos - lastLoopNanos) / 1e6);
            lastLoopNanos = nowNanos;
            telemetry.addData("battery", "%.2f V", hardwareMap.voltageSensor.iterator().next().getVoltage());
            telemetry.update();
        }
    }
    // for (opModeIsActive()) loop
    protected void updateFlowerServo() {
        if (gamepad1.leftBumperWasPressed()) {
            flowerReleased = !flowerReleased;
        }

        if (!flowerReleased) {
            flower.setPosition(0.05);
        } else {
            flower.setPosition(1);
        }
    }

    public abstract boolean intakeToggle();
    public abstract boolean launcherToggle();
    public abstract boolean flowerRamp();
    public abstract boolean localizationButton();
    public abstract boolean shoot();
}
