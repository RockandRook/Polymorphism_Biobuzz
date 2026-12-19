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
import org.firstinspires.ftc.teamcode.Subsystems.Robot;
import org.firstinspires.ftc.teamcode.Subsystems.Transfer;
import org.firstinspires.ftc.teamcode.Subsystems.Turret;
import org.firstinspires.ftc.teamcode.Subsystems.Indicators;

public abstract class MainTeleOp extends LinearOpMode {
    protected Follower follower;
    protected Servo hood;
    protected PoseFactory p = PoseFactory.degrees();
    protected Robot robot;
    protected Launcher launcher;
    protected Turret turret;
    protected Intake intake;
    protected Transfer transfer;

    private boolean launcherOn = false;
    private boolean isFieldCentric = true;
    double driverHeading; //for where the driver is

    protected void initDrive() {
        follower = Constants.create(hardwareMap);
        follower.setPose(Poses.autoPose);
    }

    /** Field-centric drive from gamepad1. Call every loop (follower.update() is separate). */
    protected void driveWithGamepad1() {
        driverHeading = (Constants.alliance == Alliances.RED) ? 0 : Math.PI;
        DrivePowers powers =  isFieldCentric ? ManualDrive.fieldCentric(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x,
                follower.pose().heading() - driverHeading
        ) : new DrivePowers(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x);
        ManualDrive.driveOrHold(follower, powers);
    }


    public void runOpMode(){
        //init
        initDrive();
        robot = new Robot(hardwareMap,telemetry,follower);
        launcher = robot.launcher;
        turret = robot.turret;
        turret.setAngleDegrees(Poses.autoTurretAngle);
        transfer = robot.transfer;
        intake = robot.intake;
        hood = hardwareMap.get(Servo.class, "hood");
        waitForStart();
        robot.flowerRamp.up();
        long lastLoopNanos = System.nanoTime();
        while(opModeIsActive()){
            driveWithGamepad1();
            if(intakeToggle()){
                intake.toggle();
            }
            if(intake.running()){
                transfer.startMotor(0.5);
            }
            if(launcherToggle()){
                launcherOn = !launcherOn;
            }
            if(shoot()){
                transfer.startMotor();
            }else{
                transfer.stopMotor();
            }
            if(flowerRamp()){
                robot.flowerRamp.toggle();
            }
            //below is driver 2 helping code
            //dpad up is change alliance
            //dpad down is corner localize (with heading)
            //dpad right is toggle field centric (lights will go purple)
            //dpad left is corner localize no heading
            if(gamepad2.dpadUpWasPressed()){
                Constants.alliance = (Constants.alliance == Alliances.RED) ? Alliances.RED : Alliances.BLUE;
            }
            if(gamepad2.dpadDownWasPressed()){
                follower.setPose((Constants.alliance == Alliances.RED) ? Poses.LOCALIZE_CORNER_TOPLEFT : Poses.LOCALIZE_CORNER_BOTTOMRIGHT);
                gamepad2.rumbleBlips(1);
            }
            if(gamepad2.dpadRightWasPressed()){
                isFieldCentric = !isFieldCentric;
                gamepad2.rumbleBlips(3);
            }
            if(gamepad2.dpadLeftWasPressed()){
                double heading = follower.pose().heading();
                follower.setPose((Constants.alliance == Alliances.RED) ? Poses.LOCALIZE_CORNER_TOPLEFT : Poses.LOCALIZE_CORNER_BOTTOMRIGHT);
                follower.setHeading(heading); //restores previous heading
                gamepad2.rumbleBlips(2);
            }

            Pose goal = Poses.closestGoal(follower);
            turret.aimAtFieldPoint(goal);

            double d = Poses.distanceToGoal(goal,follower);
            hood.setPosition(Range.clip(LookupTable.hood(d), 0.15, 0.55));
            if (launcherOn) {
                launcher.startLauncher();   // RPM -> ticks/s
            } else {
                launcher.stopLauncher();
            }
            double actualRpm = launcher.getMotor().getVelocity() * 60.0 / 28;
            telemetry.addData("flywheel rpm", "%.0f / %.0f", actualRpm, LookupTable.rpm(d));

            telemetry.addData("distance", "%.1f in %s", d, LookupTable.inRange(d) ? "" : "(OUTSIDE TABLE)");
            telemetry.addData("table rpm / hood", "%.0f / %.2f", LookupTable.rpm(d), LookupTable.hood(d));
            turret.update();
            follower.update();
            telemetry.addData("Aiming at point", goal.toString());
            telemetry.addData("Heading: ", Math.toDegrees(follower.pose().heading()));
            telemetry.addData("Pose: ", follower.pose().x() + " " + follower.pose().y());
            // debug: how long one pass of this loop takes, and battery sag
            //long nowNanos = System.nanoTime();
            //telemetry.addData("loop time", "%.1f ms", (nowNanos - lastLoopNanos) / 1e6);
            //lastLoopNanos = nowNanos;
            //telemetry.addData("battery", "%.2f V", hardwareMap.voltageSensor.iterator().next().getVoltage());

            //indicator code here
            if(!isFieldCentric){robot.indicators.setColor(Indicators.VIOLET);}
            else if(Constants.alliance == Alliances.RED){robot.indicators.setColor(Indicators.RED);}
            else {robot.indicators.setColor(Indicators.BLUE);}

            telemetry.update();
        }
    }

    public abstract boolean intakeToggle();
    public abstract boolean launcherToggle();
    public abstract boolean flowerRamp();
    public abstract boolean localizationButton();
    public abstract boolean shoot();
}
