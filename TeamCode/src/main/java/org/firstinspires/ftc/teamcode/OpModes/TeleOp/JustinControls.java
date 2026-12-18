package org.firstinspires.ftc.teamcode.OpModes.TeleOp;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

@TeleOp
public class JustinControls extends MainTeleOp{

    @Override
    public boolean intakeToggle() {
        return gamepad1.circleWasPressed();
    }

    @Override
    public boolean launcherToggle() {
        return gamepad1.triangleWasPressed();
    }

    @Override
    public boolean flowerRamp() {
        return gamepad1.leftBumperWasPressed();
    }

    @Override
    public boolean localizationButton() {
        return false;
    }

    @Override
    public boolean shoot() {
        return gamepad1.right_trigger > 0.5;
    }
}
