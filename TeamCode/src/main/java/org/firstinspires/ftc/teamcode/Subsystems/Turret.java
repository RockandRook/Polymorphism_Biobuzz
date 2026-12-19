package org.firstinspires.ftc.teamcode.Subsystems;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
public class Turret {
    private final DcMotorEx turretMotor;
    private double targetAngleDeg;
    // 13.7:1 motor (384.5 ticks/rev) * 3.5:1 external reduction
    private static final double TICKS_PER_DEGREE = ((77.0/33.0)*4096.0) / 360.0;
    private static final double MIN_ANGLE_DEG = -165;
    private static final double MAX_ANGLE_DEG = 200;

    // Turret pivot relative to the robot's center of rotation, in the robot frame (inches).
    // x = forward (+) / back (-), y = left (+) / right (-).
    public static final double PIVOT_OFFSET_X_IN = -43.7 / 25.4;   // 43.7 mm behind center
    public static final double PIVOT_OFFSET_Y_IN = 0;

    // ---- PIDF gains (public static so a tuning OpMode can change them live) ----
    public static double kP = 0.009;      // power per degree of error
    public static double kI = 0.0001;      // power per (degree * second) of accumulated error
    public static double kD = 0.001;    // power per degree/second of turret speed (damping)
    public static double kS = 0.04;      // static friction: minimum power to get the turret moving
    public static double kV = 0.0013;    // power per degree/second of target speed
                                         // (~1 / free speed: 435 rpm / 3.5 = ~745 deg/s)

    public static double I_ZONE_DEG = 10;      // only integrate when this close to target
    public static double MAX_I_POWER = 0.15;   // cap on the integral term's contribution
    public static double MAX_POWER = 0.9;
    public static double TOLERANCE_DEG = 1.0;
    // Target jumps bigger than this in one loop are a wrap/new command, not motion to follow
    private static final double MAX_TARGET_STEP_DEG = 45;
    private static final double TARGET_VEL_SMOOTHING = 0.5; // 0 = no smoothing, closer to 1 = more

    private final Telemetry telemetry;
    private Follower follower;

    // controller state
    private double integral = 0;          // degree-seconds
    private double lastError = 0;
    private double lastTargetDeg = 0;
    private double targetVelDegPerSec = 0;
    private long lastTimeNanos = 0;

    // Added to the encoder angle so the turret can be told where it is (see setAngleDegrees)
    private double angleOffsetDeg = 0;

    // debug: the field point we were last told to aim at
    private boolean hasAimPoint = false;
    private double aimX, aimY;

    public Turret(HardwareMap hardwareMap, Telemetry telemetry, Follower follower){
        this.telemetry = telemetry;
        turretMotor = hardwareMap.get(DcMotorEx.class, "turret");
        turretMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        turretMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        this.follower = follower;
    }

    public void aimAtFieldPoint(double targetX, double targetY){
        hasAimPoint = true;
        aimX = targetX;
        aimY = targetY;
        Pose robot = follower.pose();
        double heading = robot.heading();

        // Field position of the turret pivot: rotate the robot-frame offset by the heading
        double cos = Math.cos(heading);
        double sin = Math.sin(heading);
        double pivotX = robot.x() + PIVOT_OFFSET_X_IN * cos - PIVOT_OFFSET_Y_IN * sin;
        double pivotY = robot.y() + PIVOT_OFFSET_X_IN * sin + PIVOT_OFFSET_Y_IN * cos;

        double dx = targetX - pivotX;
        double dy = targetY - pivotY;

        double fieldAngleRad = Math.atan2(dy, dx);
        telemetry.addData("Desired angle",Math.toDegrees(fieldAngleRad));
        double robotCentricRad = AngleUnit.normalizeRadians(fieldAngleRad - heading);
        double desiredDeg = Math.toDegrees(robotCentricRad);   // (-180, 180]
        telemetry.addData("Robot angle",follower.pose().heading());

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
        long now = System.nanoTime();
        int ticks = turretMotor.getCurrentPosition();
        double current = ticks / TICKS_PER_DEGREE + angleOffsetDeg;
        double error = targetAngleDeg - current;
        double turretVelDegPerSec = turretMotor.getVelocity() / TICKS_PER_DEGREE;
        double p = 0, i = 0, d = 0, s = 0;   // kept out here so telemetry can show each term

        // First call (or after reset): no valid dt yet, just seed the state
        if (lastTimeNanos == 0) {
            lastTimeNanos = now;
            lastTargetDeg = targetAngleDeg;
            lastError = error;
        }
        double dt = (now - lastTimeNanos) / 1e9;
        lastTimeNanos = now;

        // ---- F: feedforward on how fast the target is moving (robot turning/driving) ----
        double targetStep = targetAngleDeg - lastTargetDeg;
        lastTargetDeg = targetAngleDeg;
        if (dt > 0) {
            double rawTargetVel = Math.abs(targetStep) > MAX_TARGET_STEP_DEG ? 0 : targetStep / dt;
            targetVelDegPerSec = TARGET_VEL_SMOOTHING * targetVelDegPerSec
                    + (1 - TARGET_VEL_SMOOTHING) * rawTargetVel;
        }
        double ff = kV * targetVelDegPerSec;

        double power;
        if (Math.abs(error) < TOLERANCE_DEG) {
            // On target: hold with feedforward only, and stop integrating
            integral = 0;
            power = ff;
        } else {
            // ---- I: only near the target, reset when we cross it, capped ----
            if (Math.signum(error) != Math.signum(lastError)) integral = 0;
            if (Math.abs(error) < I_ZONE_DEG && dt > 0) integral += error * dt;
            else integral = 0;
            if (kI != 0) {
                double maxIntegral = MAX_I_POWER / kI;
                integral = Range.clip(integral, -maxIntegral, maxIntegral);
            }

            // ---- D: on measured turret speed (no kick when the target jumps) ----
            p = kP * error;
            i = kI * integral;
            d = -kD * turretVelDegPerSec;
            s = kS * Math.signum(error);

            power = p + i + d + s + ff;
        }
        lastError = error;

        power = Range.clip(power, -MAX_POWER, MAX_POWER);
        turretMotor.setPower(power);

        telemetry.addData("turret target", "%.1f°", targetAngleDeg);
        telemetry.addData("turret angle", "%.1f°", current);
        telemetry.addData("turret error", "%.2f°", error);
        telemetry.addData("turret target vel", "%.1f°/s", targetVelDegPerSec);
        telemetry.addData("turret power", "%.2f", power);

        // ---- debug telemetry ----
        String state;
        if (Math.abs(error) < TOLERANCE_DEG) state = "ON TARGET";
        else if (Math.abs(turretVelDegPerSec) < 2) state = "STALLED (has error, not moving)";
        else state = "moving";
        telemetry.addData("turret state", state);
        telemetry.addData("turret ticks", ticks);
        telemetry.addData("turret vel", "%.1f°/s", turretVelDegPerSec);
        telemetry.addData("turret P/I/D/S/FF", "%.3f / %.3f / %.3f / %.3f / %.3f", p, i, d, s, ff);
        telemetry.addData("turret current", "%.2f A", turretMotor.getCurrent(CurrentUnit.AMPS));
        if (hasAimPoint && follower != null) {
            // Where the encoder says the turret is pointing, compared with the aim point.
            // If this reads ~0 but the turret is visibly off, the encoder and the turret disagree.
            Pose robot = follower.pose();
            double heading = robot.heading();
            double pivotX = robot.x() + PIVOT_OFFSET_X_IN * Math.cos(heading) - PIVOT_OFFSET_Y_IN * Math.sin(heading);
            double pivotY = robot.y() + PIVOT_OFFSET_X_IN * Math.sin(heading) + PIVOT_OFFSET_Y_IN * Math.cos(heading);
            double pointing = heading + Math.toRadians(current);
            double gx = aimX - pivotX;
            double gy = aimY - pivotY;
            double missIn = gx * Math.sin(pointing) - gy * Math.cos(pointing);   // + = pointing left of the goal
            telemetry.addData("turret miss by encoder", "%.1f in %s of goal", Math.abs(missIn), missIn > 0 ? "left" : "right");
            telemetry.addData("turret pointing (field)", "%.1f°", Math.toDegrees(AngleUnit.normalizeRadians(pointing)));
        }
    }

    /** Clears the integral and timing state, e.g. after the turret has been disabled. */
    public void resetController() {
        integral = 0;
        targetVelDegPerSec = 0;
        lastTimeNanos = 0;
    }

    public boolean atTarget() {
        return Math.abs(targetAngleDeg - getCurrentAngle()) < TOLERANCE_DEG;
    }

    public double getCurrentAngle() {
        return turretMotor.getCurrentPosition() / TICKS_PER_DEGREE + angleOffsetDeg;
    }

    public int getCurrentPosition() {
        return turretMotor.getCurrentPosition();
    }

    public void stop() {
        turretMotor.setPower(0);
        resetController();
    }
    /**
     * Tells the turret that it is currently pointing at newAngle (degrees, 0 = straight forward,
     * + = left), without moving it. Use it to carry the turret angle from auto into teleop, or to
     * re-zero mid-match (point the turret forward, then call setAngleDegrees(0)).
     * The turret holds its current position until it gets a new target.
     */
    public void setAngleDegrees(double newAngle){
        angleOffsetDeg = newAngle - turretMotor.getCurrentPosition() / TICKS_PER_DEGREE;
        targetAngleDeg = Range.clip(newAngle, MIN_ANGLE_DEG, MAX_ANGLE_DEG);
        lastError = 0;
        resetController();
    }
}
