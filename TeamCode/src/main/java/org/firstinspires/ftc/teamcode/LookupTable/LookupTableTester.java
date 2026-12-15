package org.firstinspires.ftc.teamcode.LookupTable;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.OpModes.TeleOp.MainTeleOp;
import org.firstinspires.ftc.teamcode.Subsystems.Intake;
import org.firstinspires.ftc.teamcode.Subsystems.Transfer;
import org.firstinspires.ftc.teamcode.Subsystems.Turret;

import java.util.Locale;
//2500, 28 in, 0.19 hood angle
//2500, 40 in, 0.15 hood angle
/**
 * Fill the hood lookup table: distance x flywheel RPM -> hood position.
 *
 * gamepad1 (driver):
 *   sticks           drive (same as MainTeleOp)
 *   circle           intake on/off
 *   right trigger    shoot (only when flywheel is at speed)
 *
 * gamepad2 (tuner):
 *   bumpers          choose distance (row)
 *   dpad left/right  choose RPM (column)
 *   dpad up/down     hood angle up/down (inverted servo handled)
 *   A save cell      Y print grid (Logcat tag "LookupTable")
 *
 * Drive until "distance to goal" matches the row, then tune each RPM.
 */
@TeleOp(name = "LookupTableTesting")
public class LookupTableTester extends MainTeleOp {

    private static final double[] DIST = {28, 40, 62, 91};       // inches (turret pivot to goal)
    private static final double[] RPM  = {2250 ,2500, 2750, 3000};     // flywheel RPM

    // Hood: inverted, 0.55 = lowest angle, 0.15 = highest
    private static final double HOOD_LOW_ANGLE  = 0.55;
    private static final double HOOD_HIGH_ANGLE = 0.15;

    // Flywheel: encoder ticks per ONE WHEEL TURN
    private static final double FLYWHEEL_TICKS_PER_REV = 28;     // CHECK: bare motor = 28
    private static final double READY_TOLERANCE = 0.03;// within 3% = ready
    // 0 = use the motor's default settings (what was overshooting).
    private static final double MAX_TICKS_PER_SEC = 0;
    // If it still settles high, lower this (e.g. 0.9). If low, raise it (e.g. 1.1).
    private static final double F_SCALE = 1.0;

    private final double[][] hoodValues = new double[DIST.length][RPM.length];
    private final boolean[][] saved = new boolean[DIST.length][RPM.length];

    private boolean prevA, prevY, prevLB, prevRB, prevUp, prevDown, prevLeft, prevRight;

    @Override
    public void runOpMode() {
        //  same setup as MainTeleOp (follower, turret, transfer, intake)
        initDrive();
        turret = new Turret(hardwareMap, telemetry, follower);
        transfer = new Transfer(hardwareMap, telemetry);
        intake = new Intake(hardwareMap, telemetry);

        // flywheel and hood, controlled directly while tuning
        DcMotorEx flywheel = hardwareMap.get(DcMotorEx.class, "launcher");
        flywheel.setDirection(DcMotor.Direction.REVERSE);   // uncomment if RPM reads negative
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        if (MAX_TICKS_PER_SEC > 0) {
            double f = 32767.0 / MAX_TICKS_PER_SEC * F_SCALE;
            double p = 0.1 * f;
            double i = 0.1 * p;
            flywheel.setVelocityPIDFCoefficients(p, i, 0, f);
        }
        Servo hood = hardwareMap.get(Servo.class, "hood");

        int row = 0, col = 0;
        double hoodPos = (HOOD_LOW_ANGLE + HOOD_HIGH_ANGLE) / 2;   // start in the middle
        double maxSeen = 0;
        boolean measuring = false;
        String status = "Drive to the row's distance, tune, press A";
        telemetry.addLine("Turret facing forward? Press START.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            //  drive (gamepad1)
            driveWithGamepad1();
            if (intakeToggle()) intake.toggle();

            //  choose cell (gamepad2)
            if (pressed(gamepad2.left_bumper, prevLB))   row = Math.max(0, row - 1);
            if (pressed(gamepad2.right_bumper, prevRB))  row = Math.min(DIST.length - 1, row + 1);
            if (pressed(gamepad2.dpad_left, prevLeft))   col = Math.max(0, col - 1);
            if (pressed(gamepad2.dpad_right, prevRight)) col = Math.min(RPM.length - 1, col + 1);

            //  hood: up = higher angle = SMALLER number
            if (pressed(gamepad2.dpad_up, prevUp))     hoodPos = Math.max(HOOD_HIGH_ANGLE, hoodPos - 0.01);
            if (pressed(gamepad2.dpad_down, prevDown)) hoodPos = Math.min(HOOD_LOW_ANGLE, hoodPos + 0.01);

            //  save / print
            if (pressed(gamepad2.a, prevA)) {
                hoodValues[row][col] = hoodPos;
                saved[row][col] = true;
                status = String.format(Locale.US, "Saved %.0f in @ %.0f rpm: hood %.2f",
                        DIST[row], RPM[col], hoodPos);
            }
            if (pressed(gamepad2.y, prevY)) {
                RobotLog.ii("LookupTable", "\n" + gridAsJava());
                status = allSaved() ? "Printed grid (Logcat tag LookupTable)"
                        : "Printed - some cells NOT saved yet";
            }
            prevA = gamepad2.a; prevY = gamepad2.y;
            prevLB = gamepad2.left_bumper; prevRB = gamepad2.right_bumper;
            prevUp = gamepad2.dpad_up; prevDown = gamepad2.dpad_down;
            prevLeft = gamepad2.dpad_left; prevRight = gamepad2.dpad_right;

            // flywheel
            boolean ready = false;
            double actualRpm;
            if (gamepad2.x) {
                // MEASURE: full power, no speed control
                if (!measuring) {
                    flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                    measuring = true;
                }
                flywheel.setPower(1.0);
                maxSeen = Math.max(maxSeen, Math.abs(flywheel.getVelocity()));
                actualRpm = flywheel.getVelocity() * 60.0 / FLYWHEEL_TICKS_PER_REV;
            } else {
                // NORMAL: hold the selected RPM
                if (measuring) {
                    flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                    measuring = false;
                }
                double targetTicks = RPM[col] * FLYWHEEL_TICKS_PER_REV / 60.0;
                flywheel.setVelocity(targetTicks);
                actualRpm = flywheel.getVelocity() * 60.0 / FLYWHEEL_TICKS_PER_REV;
                ready = Math.abs(actualRpm - RPM[col]) <= RPM[col] * READY_TOLERANCE;
            }

            //  aim, hood, shoot
            Pose goal = closestGoal();
            turret.aimAtFieldPoint(goal);
            hood.setPosition(hoodPos);
            if (shoot() && ready) transfer.startMotor(); else transfer.stopMotor();

            //  distance from the turret pivot to the goal (same as TeleOp should use)
            Pose r = follower.pose();
            double pivotX = r.x() + Turret.PIVOT_OFFSET_X_IN * Math.cos(r.heading())
                    - Turret.PIVOT_OFFSET_Y_IN * Math.sin(r.heading());
            double pivotY = r.y() + Turret.PIVOT_OFFSET_X_IN * Math.sin(r.heading())
                    + Turret.PIVOT_OFFSET_Y_IN * Math.cos(r.heading());
            double distance = Math.hypot(goal.x() - pivotX, goal.y() - pivotY);

            turret.update();
            follower.update();

            //  show
            telemetry.addLine(status);
            telemetry.addData("distance to goal", "%.1f in  (row wants %.0f, %+.1f)",
                    distance, DIST[row], distance - DIST[row]);
            telemetry.addData("CELL", "%.0f in  x  %.0f rpm", DIST[row], RPM[col]);
            telemetry.addData("hood", "%.2f", hoodPos);
            telemetry.addData("flywheel", "%.0f / %.0f rpm %s", actualRpm, RPM[col], ready ? "READY" : "");
            telemetry.addLine("--- grid (* = saved) ---");
            for (int i = 0; i < DIST.length; i++) {
                StringBuilder line = new StringBuilder(String.format(Locale.US, "%3.0f in:", DIST[i]));
                for (int j = 0; j < RPM.length; j++)
                    line.append(String.format(Locale.US, "  %.2f%s", hoodValues[i][j], saved[i][j] ? "*" : " "));
                telemetry.addLine(line.toString());
            }
            telemetry.update();
        }
        flywheel.setVelocity(0);
        transfer.stopMotor();
        turret.stop();
    }

    /** Grid as Java, ready to paste into new LookupTable(DIST, RPM, ...). */
    private String gridAsJava() {
        StringBuilder sb = new StringBuilder("new double[][] {\n");
        for (int i = 0; i < DIST.length; i++) {
            sb.append("    {");
            for (int j = 0; j < RPM.length; j++) {
                sb.append(String.format(Locale.US, "%.3f", hoodValues[i][j]));
                if (j < RPM.length - 1) sb.append(", ");
            }
            sb.append(String.format(Locale.US, "},   // %.0f in\n", DIST[i]));
        }
        return sb.append("}").toString();
    }

    private boolean allSaved() {
        for (boolean[] r : saved) for (boolean s : r) if (!s) return false;
        return true;
    }

    /** True only on the loop the button goes from up to down. */
    private static boolean pressed(boolean now, boolean before) {
        return now && !before;
    }

    //  buttons MainTeleOp asks for (gamepad1 = driver)
    @Override public boolean intakeToggle()       { return gamepad1.circleWasPressed(); }
    @Override public boolean launcherToggle()     { return false; }   // flywheel is controlled above
    @Override public boolean flowerRamp()         { return false; }
    @Override public boolean localizationButton() { return false; }
    @Override public boolean shoot()              { return gamepad1.right_trigger > 0.5; }
}