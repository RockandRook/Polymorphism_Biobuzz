package org.firstinspires.ftc.teamcode.Testing;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Subsystems.Turret;

@TeleOp(name = "Turret Test")
public class TurretTesting extends LinearOpMode {

    @Override
    public void runOpMode() {
        // Turret must face straight forward here, as it becomes 0 degs
        Turret turret = new Turret(hardwareMap, telemetry,null);

        telemetry.addLine("Turret facing forward?");
        telemetry.addLine("D-pad: up 0°, left 90°, right -90°, down 170°");
        telemetry.addLine("Right stick X: nudge target");
        telemetry.update();

        waitForStart();

        double target = 0;
        while (opModeIsActive()) {
            if (gamepad1.dpad_up)    target = 0;
            if (gamepad1.dpad_left)  target = 90;
            if (gamepad1.dpad_right) target = -90;
            if (gamepad1.dpad_down)  target = 180;
            target -= gamepad1.right_stick_x * 2;   // about 2° per loop at full stick

            turret.setTargetAngle(target);
            turret.update();                          // moves the motor

            telemetry.addData("at target", turret.atTarget());
            telemetry.addData("ticks", turret.getCurrentPosition());
            telemetry.update();                       // shows turret's lines too
        }
        turret.stop();
    }
}