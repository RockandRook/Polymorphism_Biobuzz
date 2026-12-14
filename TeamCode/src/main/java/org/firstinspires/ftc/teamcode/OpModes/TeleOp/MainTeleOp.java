package org.firstinspires.ftc.teamcode.OpModes.TeleOp;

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
    protected PoseFactory p = PoseFactory.degrees();
    protected Launcher launcher;
    protected Turret turret;
    protected Intake intake;
    protected Transfer transfer;
    protected Servo flower;
    private boolean flowerReleased = true;
    double driverHeading; //for where the driver is

    protected void initRobot() {

        flower = hardwareMap.get(Servo.class, "flower");
        flower.setPosition(0.05); //set to 0.05
    }

    public void runOpMode(){
        //init
        follower = Constants.create(hardwareMap);
        follower.setPose(Poses.BLUE_START_DOWN);
        launcher = new Launcher(hardwareMap,telemetry,follower);
        turret = new Turret(hardwareMap,telemetry,follower);
        transfer = new Transfer(hardwareMap,telemetry);
        intake = new Intake(hardwareMap,telemetry);
        waitForStart();
        initRobot();
        while(opModeIsActive()){
            //loop
            driverHeading = (Constants.alliance == Alliances.RED) ? 0 : Math.PI; //calculate so that if alliance is emergency changed it stays correct
            DrivePowers powers = ManualDrive.fieldCentric(
                    -gamepad1.left_stick_y,
                    -gamepad1.left_stick_x,
                    -gamepad1.right_stick_x,
                    follower.pose().heading() - driverHeading
            );
            ManualDrive.driveOrHold(follower,powers);

            if(intakeToggle()){
                intake.toggle();
            }
            if(launcherToggle()){
                launcher.toggle();
            }
            if(shoot()){
                transfer.startMotor();
            }else{
                transfer.stopMotor();
            }

            Pose closestGoal;
            if(follower.pose().y() < 70.75){
                if(Constants.alliance == Alliances.RED){
                    closestGoal = Poses.RED_GOAL_BOTTOM;
                }else{
                    closestGoal = Poses.BLUE_GOAL_BOTTOM;
                }
            }else{
                if(Constants.alliance == Alliances.RED){
                    closestGoal = Poses.RED_GOAL_TOP;
                }else{
                    closestGoal = Poses.BLUE_GOAL_TOP;
                }
            }
            turret.aimAtFieldPoint(closestGoal);

            updateFlowerServo();
            telemetry.addData("Servo Position", flower.getPosition());
            turret.update();
            follower.update();
            telemetry.addData("Aiming at point",closestGoal.toString());
            telemetry.addData("Heading: ", Math.toDegrees(follower.pose().heading()));
            telemetry.addData("Pose: ", follower.pose().x() + " " + follower.pose().y());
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
