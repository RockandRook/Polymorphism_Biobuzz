package org.firstinspires.ftc.teamcode.OpModes.TeleOp;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

import org.firstinspires.ftc.teamcode.PedroPathing.Constants;

@TeleOp(name = "Pinpoint Testing", group = "Test")
public class PinpointTesting extends LinearOpMode {
    @Override
    public void runOpMode() {
        // Don't call Constants.create() here; it would override the scalar
        GoBildaPinpointDriver pinpoint =
                hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setYawScalar(Constants.FACTORY_YAW * Constants.YAW_CORRECTION);
        telemetry.addData("Yaw scalar", "%.6f", pinpoint.getYawScalar());
        telemetry.addLine("Power-cycle first for the true factory value");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // A = zero heading + recalibrate IMU (robot must be still)
            if (gamepad1.a) {
                pinpoint.resetPosAndIMU();
                sleep(500);
            }

            pinpoint.update();
            double heading = pinpoint.getHeading(UnnormalizedAngleUnit.RADIANS);

            telemetry.addData("Yaw scalar", "%.6f", pinpoint.getYawScalar());
            telemetry.addData("Heading (rad, unwrapped)", "%.4f", heading);
            telemetry.addData("Rotations", "%.4f", heading / (2 * Math.PI));
            telemetry.addLine("A = reset (keep robot still)");
            telemetry.update();
        }
    }
}
