package org.firstinspires.ftc.teamcode.Tuning;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.Subsystems.DoubleLauncher;
import org.firstinspires.ftc.teamcode.Subsystems.Launcher;

@TeleOp
public class PIDFTuning extends LinearOpMode {
    Launcher launcher;
    Follower follower;
    double velocity;
    boolean changingF;
    double[] adders = {0.01,0.1,1,10,100};
    int adder = 0;

    @Override
    public void runOpMode() throws InterruptedException {
        launcher = new Launcher(hardwareMap,telemetry,null);
        launcher.setDirection(DcMotorSimple.Direction.REVERSE);
        changingF = true;
        waitForStart();
        while(opModeIsActive()){
            if(gamepad1.dpadDownWasPressed()) velocity-=adders[adder];
            if(gamepad1.dpadUpWasPressed()) velocity+=adders[adder];
            if(gamepad1.dpadLeftWasPressed()){
                if(changingF)
                    launcher.getPidfCoefficients().f-=adders[adder];
                else
                    launcher.getPidfCoefficients().p-=adders[adder];
                launcher.updatePIDFCoefficients();
            }
            if(gamepad1.dpadRightWasPressed()){
                if(changingF)
                    launcher.getPidfCoefficients().f+=adders[adder];
                else
                    launcher.getPidfCoefficients().p+=adders[adder];
                launcher.updatePIDFCoefficients();
            }
            if(gamepad1.circleWasPressed()){
                adder++;
                adder%=adders.length;
            }
            //1500 vel, 13.6 F1, 15 F2,0,0
            if(gamepad1.squareWasPressed())changingF=!changingF;
            launcher.startLauncher(velocity);
            telemetry.addData("Wanted velocity",velocity);
            telemetry.addData("Actual velocity",launcher.getMotor().getVelocity());
            telemetry.addData("F",launcher.getPidfCoefficients().f);
            telemetry.addData("P",launcher.getPidfCoefficients().p);
            telemetry.addData("Changing value",changingF?"F":"P");
            telemetry.addData("Adding by",adders[adder]);
            telemetry.addLine("Press circle to change adder, square to change P/F");
            telemetry.update();
        }
    }
}
