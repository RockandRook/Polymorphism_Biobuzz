package org.firstinspires.ftc.teamcode.Testing;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

/**
 * Bare-bones test: left trigger drives the intake, right trigger drives the launcher.
 * No Pedro, no subsystems, no toggles. Also shows which face buttons the
 * Driver Station is actually receiving.
 */
@TeleOp(name = "Hardware Test", group = "Tuning")
public class HardwareTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        CRServo intake = hardwareMap.get(CRServo.class, "intake");
        DcMotorEx launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        launcher.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        telemetry.addLine("Ready. Left trigger = intake, right trigger = launcher.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            intake.setPower(gamepad1.left_trigger);
            launcher.setPower(gamepad1.right_trigger);

            telemetry.addLine("Left trigger = intake, right trigger = launcher");
            telemetry.addData("Intake cmd", "%.2f", gamepad1.left_trigger);
            telemetry.addData("Launcher cmd", "%.2f", gamepad1.right_trigger);
            telemetry.addData("Launcher velocity", "%.0f", launcher.getVelocity());
            telemetry.addData("A / B / X / Y", "%b / %b / %b / %b",
                    gamepad1.a, gamepad1.b, gamepad1.x, gamepad1.y);
            telemetry.addData("Circle / Triangle", "%b / %b",
                    gamepad1.circle, gamepad1.triangle);
            telemetry.update();
        }
    }
}