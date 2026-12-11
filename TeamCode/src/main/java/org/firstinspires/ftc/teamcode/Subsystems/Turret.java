package org.firstinspires.ftc.teamcode.Subsystems;

import androidx.annotation.NonNull;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
public class Turret {
    private final DcMotorEx turretMotor;
    private double targetAngleDeg;
    private static final double TICKS_PER_DEGREE = 1345.75 / 360.0;
    private static final double MIN_ANGLE_DEG = -165;
    private static final double MAX_ANGLE_DEG = 200;

    // controller
    private static final double KP = 0.02;          // power per degree of error
    private static final double MAX_POWER = 0.7;
    private static final double TOLERANCE_DEG = 0.5;
    private final Telemetry telemetry;
    private Follower follower;

    public Turret(HardwareMap hardwareMap, Telemetry telemetry, Follower follower){
        this.telemetry = telemetry;
        turretMotor = hardwareMap.get(DcMotorEx.class, "turret");
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        this.follower = follower;
    }

    public void aimAtFieldPoint(double targetX, double targetY){
        double dx = targetX - follower.pose().x();
        double dy = targetY - follower.pose().y();

        double fieldAngleRad = Math.atan2(dy, dx);
        telemetry.addData("Desired angle",Math.toDegrees(fieldAngleRad));
        double robotCentricRad = AngleUnit.normalizeRadians(fieldAngleRad - follower.pose().heading());
        double desiredDeg = Math.toDegrees(robotCentricRad);   // (-180, 180]

        double current = getCurrentAngle();
        double best = targetAngleDeg;       // fallback: keep the old target
        double bestDist = Double.MAX_VALUE;

        // same direction, shifted by whole turns
        for (int k = -1; k <= 1; k++) {
            double candidate = desiredDeg + 360.0 * k;
            if (candidate < MIN_ANGLE_DEG || candidate > MAX_ANGLE_DEG) continue;

            double dist = Math.abs(candidate - current);
            if (dist < bestDist) {
                bestDist = dist;
                best = candidate;
            }
        }
        telemetry.addData("Target angle",best);
        setTargetAngle(best);
    }

    public void aimAtFieldPoint(Pose pose){
        aimAtFieldPoint(pose.x(),pose.y());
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