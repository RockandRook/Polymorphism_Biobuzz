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

public class Constants {
    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h,localizerConfig),
                new Mecanum(h,drivetrainConfig),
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
        c.xPodOffset.set(-4.85);
        c.yPodOffset.set(1.03125);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.23328544754615063);
                Controller secondaryTranslationalForward = Controller.proportional(0.08619273936634016);
                Controller primaryTranslationalLateral = Controller.proportional(0.27167347462156444);
                Controller secondaryTranslationalLateral = Controller.proportional(0.10037608962373067);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.010592675856788317));
                c.brake.set(Controller.proportionalFeedforward(0.009003774478270068));

                c.headingFeedback.set(Controller.proportional(3.527778313827944));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.050781901175307446, 0.005541463656623083));

                c.linearBrakeCoefficients.set(Matrix.diag(0.10411409203808071, 0.05746601509357191));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.001376416012059925, 0.0018918059935971482));

                c.maxAchievableForwardVelocity.set(88.66473546751251);
                c.maxAchievableStrafeVelocity.set(75.3321894398151);
                c.naturalForwardDeceleration.set(25.59991406987221);
                c.naturalStrafeDeceleration.set(52.98683871384728);
            }
    );
    //Side to side
    public static final double width = 16.220;
    //Front to back
    public static final double length = 15.673;
    public static final double halfWidth = width/2;
    public static final double halfLength = length/2;
    public static final double fieldLength = 141.5;
}