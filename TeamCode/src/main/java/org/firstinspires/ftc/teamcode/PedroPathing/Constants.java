package org.firstinspires.ftc.teamcode.PedroPathing;

import com.pedropathing.follower.Follower;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Constants {
    public static Follower create(HardwareMap h) {
        // return new Follower(Drivetrain, Localizer, Foresight);
        return null;
    }
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("FLW");
        c.frontRightName.set("FRW");
        c.backLeftName.set("BLW");
        c.backRightName.set("BRW");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.manualBrakeMode.set(true);
    });
    //Side to side
    public static final double width = 16.220;
    //Front to back
    public static final double length = 15.673;
    public static final double halfWidth = width/2;
    public static final double halfLength = length/2;
    public static final double fieldLength = 141.5;
}