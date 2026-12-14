package org.firstinspires.ftc.teamcode.LookupTable;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.OpModes.TeleOp.MainTeleOp;
import org.firstinspires.ftc.teamcode.Subsystems.Turret;

import java.util.Locale;

/**
 * Fill the hood lookup table: distance x flywheel RPM -> hood position.
 *
 * For each distance (row): park the robot that far from the goal, robot facing it.
 * For each RPM (column): adjust hood until 3 shots in a row score, press A.
 * Press Y to print the grid (Driver Hub + Logcat tag "LookupTable").
 *
 * gamepad1:
 *   bumpers          choose distance (row)
 *   dpad left/right  choose RPM (column)
 *   dpad up/down     hood angle up/down (inverted servo handled)
 *   right trigger    shoot (only when flywheel is at speed)
 *   A save cell      Y print grid
 */
@TeleOp(name = "LookupTableTesting")
public class LookupTableTester extends MainTeleOp {


    private static final double[] DIST = {36, 60, 84};          // inches
    private static final double[] RPM  = {3000, 3500, 4000};    // flywheel RPM

    // Hood: inverted, 0.55 = lowest angle, 0.15 = highest
    private static final double HOOD_LOW_ANGLE  = 0.55;
    private static final double HOOD_HIGH_ANGLE = 0.15;

    // Flywheel
    private static final double FLYWHEEL_TICKS_PER_REV = 1345.75 / 360.0;    // encoder ticks per wheel turn
    private static final double READY_TOLERANCE = 0.03;         // within 3% = ready

    private final double[][] hoodValues = new double[DIST.length][RPM.length];
    private final boolean[][] saved = new boolean[DIST.length][RPM.length];

    private boolean prevA, prevY, prevLB, prevRB, prevUp, prevDown, prevLeft, prevRight;

    @Override
    public void runOpMode() {
        // Hardware
        DcMotorEx flywheel = hardwareMap.get(DcMotorEx.class, "launcher");
        //flywheel.setDirection(DcMotor.Direction.REVERSE);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        Servo hood = hardwareMap.get(Servo.class, "hood");
        CRServo intake = hardwareMap.get(CRServo.class, "intake");
        Turret turret = new Turret(hardwareMap, telemetry, null); // no follower needed to hold 0°

        int row = 0, col = 0;
        double hoodPos = (HOOD_LOW_ANGLE + HOOD_HIGH_ANGLE) / 2;   // start in the middle
        String status = "Pick a cell, tune, press A";

        telemetry.addLine("Turret facing forward? Press START.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            // choose cell
            if (pressed(gamepad2.left_bumper, prevLB))   row = Math.max(0, row - 1);
            if (pressed(gamepad2.right_bumper, prevRB))  row = Math.min(DIST.length - 1, row + 1);
            if (pressed(gamepad2.dpad_left, prevLeft))   col = Math.max(0, col - 1);
            if (pressed(gamepad2.dpad_right, prevRight)) col = Math.min(RPM.length - 1, col + 1);

            // hood
            if (pressed(gamepad2.dpad_up, prevUp))     hoodPos = Math.max(HOOD_HIGH_ANGLE, hoodPos - 0.01);
            if (pressed(gamepad2.dpad_down, prevDown)) hoodPos = Math.min(HOOD_LOW_ANGLE, hoodPos + 0.01);

            // save / print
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
            double targetTicks = RPM[col] * FLYWHEEL_TICKS_PER_REV / 60.0;
            flywheel.setVelocity(targetTicks);
            double actualRpm = flywheel.getVelocity() * 60.0 / FLYWHEEL_TICKS_PER_REV;
            boolean ready = Math.abs(actualRpm - RPM[col]) <= RPM[col] * READY_TOLERANCE;

            //hood, turret, intake
            hood.setPosition(hoodPos);
            turret.setTargetAngle(0);
            turret.update();
            intake.setPower(gamepad2.right_trigger > 0.5 && ready ? 1.0 : 0.0);

            // show
            telemetry.addLine(status);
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
        intake.setPower(0);
        turret.stop();
    }

    // grid as java ready to paste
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

    // True only on the loop the button goes from up to down.
    private static boolean pressed(boolean now, boolean before) {
        return now && !before;
    }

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
        return gamepad2.circleWasPressed();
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