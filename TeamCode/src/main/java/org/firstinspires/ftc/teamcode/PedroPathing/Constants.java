package org.firstinspires.ftc.teamcode.PedroPathing;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Other.Alliances;

public class Constants {
    // Read once with getYawScalar() before any override, then paste it here
    public static final double FACTORY_YAW = 1.003744;
    public static final double YAW_CORRECTION = 0.99583;

    public static Follower create(HardwareMap h) {
        PinpointLocalizer localizer = new PinpointLocalizer(h, localizerConfig);

        // Must be resent every power cycle; set after the localizer's IMU calibration
        GoBildaPinpointDriver pinpoint = h.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.setYawScalar(FACTORY_YAW * YAW_CORRECTION);

        return new Follower(
                localizer,
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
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

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-4.863163505013534);
        c.yPodOffset.set(0.9654787018543154);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.26537315339445705);
                Controller secondaryTranslationalForward = Controller.proportional(0.09804828927799816);
                Controller primaryTranslationalLateral = Controller.proportional(0.3934449656976084);
                Controller secondaryTranslationalLateral = Controller.proportional(0.1453674017821614);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01174273741807198));
                c.brake.set(Controller.proportionalFeedforward(0.009981326805361183));

                c.headingFeedback.set(Controller.proportional(4.181610985193517));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.06357001710967757, 0.004067490573478541));

                c.linearBrakeCoefficients.set(Matrix.diag(0.13569792245592677, 0.05662138189222913));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0010899443156461152, 0.0020090631811924497));

                c.maxAchievableForwardVelocity.set(81.2230967056722);
                c.maxAchievableStrafeVelocity.set(68.29067995985312);
                c.naturalForwardDeceleration.set(24.09733597365618);
                c.naturalStrafeDeceleration.set(53.382553328400846);
            }
    );
    //Side to side
    public static final double width = 16.54; //measured from cad
    //Front to back
    public static final double length = 12.91; //measured from cad, does not include intake
    public static final double frontExtra = 2.7; //measured from cad also, from front of wheels (halfLength) to intake front
    public static final double halfWidth = width/2.0;
    public static final double halfLength = length/2.0;
    public static final double fieldLength = 141.5;
    public static Alliances alliance = Alliances.BLUE;
    public static double toTPS(double rpm){
        return rpm*28/60;
    }
}