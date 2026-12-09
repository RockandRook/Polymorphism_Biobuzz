package org.firstinspires.ftc.teamcode.OpModes.TeleOp;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.PedroPathing.Constants;
import org.firstinspires.ftc.teamcode.PedroPathing.Poses;
import org.firstinspires.ftc.teamcode.Subsystems.DoubleLauncher;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Turret;

public abstract class MainTeleOp extends LinearOpMode {
    private Follower follower;
    private PoseFactory p = PoseFactory.degrees();
    private DoubleLauncher launcher;
    private Turret turret;
    private Intake intake;
    public void runOpMode(){
        //init
        follower = Constants.create(hardwareMap);
        follower.setPose(Poses.BLUE_START_DOWN);
        launcher = new DoubleLauncher(hardwareMap,telemetry,follower);
        turret = new Turret();
        intake = new Intake(hardwareMap,telemetry);
        waitForStart();
        while(opModeIsActive()){
            //loop
            DrivePowers powers = ManualDrive.fieldCentric(
                    -gamepad1.left_stick_y,
                    -gamepad1.left_stick_x,
                    -gamepad1.right_stick_x,
                    follower.pose().heading()
            );
            ManualDrive.driveOrHold(follower,powers);

            follower.update();
            telemetry.addData("Heading: ", Math.toDegrees(follower.pose().heading()));
            telemetry.update();
        }
    }


}
