package org.firstinspires.ftc.teamcode.OpModes.TeleOp;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Other.Alliances;
import org.firstinspires.ftc.teamcode.PedroPathing.Constants;
import org.firstinspires.ftc.teamcode.PedroPathing.Poses;
import org.firstinspires.ftc.teamcode.Subsystems.DoubleLauncher;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Launcher;
import org.firstinspires.ftc.teamcode.Subsystems.Transfer;
import org.firstinspires.ftc.teamcode.Subsystems.Turret;

public abstract class MainTeleOp extends LinearOpMode {
    private Follower follower;
    private PoseFactory p = PoseFactory.degrees();
    private Launcher launcher;
    private Turret turret;
    private Intake intake;
    private Transfer transfer;
    double driverHeading; //for where the driver is

    public void runOpMode(){
        //init
        follower = Constants.create(hardwareMap);
        follower.setPose(Poses.BLUE_START_DOWN);
        launcher = new Launcher(hardwareMap,telemetry,follower);
        turret = new Turret(hardwareMap,telemetry,follower);
        transfer = new Transfer(hardwareMap,telemetry);
        intake = new Intake(hardwareMap,telemetry);
        waitForStart();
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

            turret.update();
            follower.update();
            telemetry.addData("Aiming at point",closestGoal.toString());
            telemetry.addData("Heading: ", Math.toDegrees(follower.pose().heading()));
            telemetry.addData("Pose: ", follower.pose().x() + " " + follower.pose().y());
            telemetry.update();
        }
    }

    public abstract boolean intakeToggle();
    public abstract boolean launcherToggle();
    public abstract boolean flowerRamp();
    public abstract boolean localizationButton();
    public abstract boolean shoot();
}
