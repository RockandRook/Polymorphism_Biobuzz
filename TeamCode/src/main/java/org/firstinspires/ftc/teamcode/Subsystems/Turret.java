package org.firstinspires.ftc.teamcode.Subsystems;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
public class Turret {
    private final DcMotorEx turretMotor;
    //private final PIDFCoefficients pidf;
    private double targetAngleDeg;
    private static final double TICKS_PER_DEGREE = 672.0 / 180.0;
    private static final double MIN_ANGLE_DEG = -170;
    private static final double MAX_ANGLE_DEG = 170;

    // controller
    private static final double KP = 0.02;          // power per degree of error
    private static final double MAX_POWER = 0.7;
    private static final double TOLERANCE_DEG = 1.0;
    private final Telemetry telemetry;

    public Turret(HardwareMap hardwareMap, Telemetry telemetry){
        this.telemetry = telemetry;
        turretMotor = hardwareMap.get(DcMotorEx.class, "turret");
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
//h
    }

    public void aimAtFieldPoint(Pose robotPose, double targetX, double targetY){
        double dx = targetX - robotPose.x();
        double dy = targetY - robotPose.y();

        double fieldAngleRad = Math.atan2(dx, dy);
        double robotCentricRad = AngleUnit.normalizeRadians(fieldAngleRad - robotPose.heading());

        double desiredDeg = Math.toDegrees(robotCentricRad);
        setTargetAngle(desiredDeg);

    }
    public void setTargetAngle(double degrees) {
        targetAngleDeg = Range.clip(degrees, MIN_ANGLE_DEG, MAX_ANGLE_DEG);
    }

    public void update() {
        double error = targetAngleDeg - getCurrentAngle();
        double power = Math.abs(error) < TOLERANCE_DEG ? 0 : Range.clip(KP * error, -MAX_POWER, MAX_POWER);
        turretMotor.setPower(power);

        telemetry.addData("turret target", "%.1f°", targetAngleDeg);
        telemetry.addData("turret angle", "%.1f°", getCurrentAngle());
        telemetry.addData("turret power", "%.2f", power);
    }


    public boolean atTarget() {
        return Math.abs(targetAngleDeg - getCurrentAngle()) < TOLERANCE_DEG;
    }

    public double getCurrentAngle() {
        return turretMotor.getCurrentPosition() / TICKS_PER_DEGREE;
    }

    public int getCurrentPosition() {
        return turretMotor.getCurrentPosition();
    }

    public void stop() {
        turretMotor.setPower(0);
    }
}