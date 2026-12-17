package org.firstinspires.ftc.teamcode.Testing;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Checks whether the turret encoder miscounts when the drive motors run.
 *
 * Put the robot on a stand so the wheels spin freely, and put a tape mark on the turret.
 * The turret motor is left UNPOWERED, so the turret should not move at all.
 * If "turret ticks" changes while the turret stays on its mark, the encoder is picking up
 * interference (for example from a nearby drive motor's magnets or current).
 *
 * gamepad1:
 *   left stick Y   run all four drive motors forward/back
 *   right stick X  spin the drive motors as if turning
 *   A (hold)       rapid full-power reversals every 0.2 s (big current spikes)
 *   B              reset the min/max record
 *   Y              zero the turret encoder
 */
@TeleOp(name = "Turret Encoder Check", group = "Test")
public class TurretEncoderCheck extends LinearOpMode {

    @Override
    public void runOpMode() {
        DcMotorEx turret = hardwareMap.get(DcMotorEx.class, "turret");
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        turret.setPower(0);

        // Same names and directions as Constants.drivetrainConfig
        DcMotorEx fl = hardwareMap.get(DcMotorEx.class, "FLW");
        DcMotorEx fr = hardwareMap.get(DcMotorEx.class, "FRW");
        DcMotorEx bl = hardwareMap.get(DcMotorEx.class, "BLW");
        DcMotorEx br = hardwareMap.get(DcMotorEx.class, "BRW");
        fl.setDirection(DcMotorSimple.Direction.FORWARD);
        fr.setDirection(DcMotorSimple.Direction.REVERSE);
        bl.setDirection(DcMotorSimple.Direction.FORWARD);
        br.setDirection(DcMotorSimple.Direction.REVERSE);
        for (DcMotorEx m : new DcMotorEx[]{fl, fr, bl, br}) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        telemetry.addLine("Robot on a stand, wheels off the ground!");
        telemetry.addLine("Tape a mark on the turret. Turret motor stays unpowered.");
        telemetry.update();
        waitForStart();

        ElapsedTime pulse = new ElapsedTime();
        int minTicks = turret.getCurrentPosition();
        int maxTicks = minTicks;

        while (opModeIsActive()) {
            double drive = -gamepad1.left_stick_y;
            double turn = gamepad1.right_stick_x;
            if (gamepad1.a) {
                // square wave between full forward and full reverse
                drive = ((int) (pulse.seconds() / 0.2)) % 2 == 0 ? 1 : -1;
                turn = 0;
            }
            fl.setPower(drive + turn);
            bl.setPower(drive + turn);
            fr.setPower(drive - turn);
            br.setPower(drive - turn);
            turret.setPower(0);

            if (gamepad1.y) {
                turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            }
            int ticks = turret.getCurrentPosition();
            if (gamepad1.b || gamepad1.y) {
                minTicks = ticks;
                maxTicks = ticks;
            }
            minTicks = Math.min(minTicks, ticks);
            maxTicks = Math.max(maxTicks, ticks);

            telemetry.addData("turret ticks", ticks);
            telemetry.addData("turret angle", "%.1f°", ticks / (1345.75 / 360.0));
            telemetry.addData("min / max ticks", "%d / %d  (spread %d)", minTicks, maxTicks, maxTicks - minTicks);
            telemetry.addData("drive power", "%.2f  turn %.2f", drive, turn);
            telemetry.addData("FL current", "%.2f A",
                    fl.getCurrent(org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit.AMPS));
            telemetry.addLine("Ticks should not change while the turret stays on its mark.");
            telemetry.update();
        }
    }
}
