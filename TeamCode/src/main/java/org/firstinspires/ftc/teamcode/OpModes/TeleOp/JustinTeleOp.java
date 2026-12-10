package org.firstinspires.ftc.teamcode.OpModes.TeleOp;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.PedroPathing.Constants;
import org.firstinspires.ftc.teamcode.Subsystems.DoubleLauncher;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Turret;

@TeleOp
public class JustinTeleOp extends LinearOpMode {
    private Follower follower;
    private PoseFactory p = PoseFactory.radians();
    private DoubleLauncher launcher;
    private Turret turret;
    private Intake intake;
    public void runOpMode(){
        //init
        follower = Constants.create(hardwareMap);
        launcher = new DoubleLauncher(hardwareMap,telemetry,follower);
        turret = new Turret(hardwareMap,telemetry);
        intake = new Intake(hardwareMap,telemetry);
        waitForStart();
        while(opModeIsActive()){
            //loop
            DrivePowers powers = ManualDrive.fieldCentric(
                    -gamepad1.left_stick_y,
                    gamepad1.left_stick_x,
                    gamepad1.right_stick_x,
                    follower.pose().heading()
            );
            ManualDrive.driveOrHold(follower,powers);
            follower.update();
        }
    }
}
