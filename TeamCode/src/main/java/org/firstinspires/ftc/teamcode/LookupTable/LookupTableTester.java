/*package org.firstinspires.ftc.teamcode.LookupTable;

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
 *   dpad left/right  RPM -/+ 25
 *   triggers         RPM -/+ 100
 *   dpad up/down     hood angle up/down
 *   A save RPM + hood for this distance      Y print arrays
 *
 * Drive until "distance to goal" matches the row, then tune each RPM.
 */
/*
@TeleOp(name = "LookupTableTesting")
public class LookupTableTester extends MainTeleOp {

    private static final double[] DIST = {28, 36, 46, 60, 75, 80};       // inches (turret pivot to goal)
    private static final double START_RPM = 2500;
    private static final double MIN_RPM = 1000, MAX_RPM = 6000;

    // Hood: inverted, 0.55 = lowest angle, 0.15 = highest
    private static final double HOOD_LOW_ANGLE  = 0.55;
    private static final double HOOD_HIGH_ANGLE = 0.15;

    // Flywheel: encoder ticks per ONE WHEEL TURN
    private static final double FLYWHEEL_TICKS_PER_REV = 28;
    private static final double READY_TOLERANCE = 0.03;// within 3% = ready
    // 0 = use the motor's default settings (what was overshooting)

    private final double[] bestRpm = new double[DIST.length]; // now we only record the best hood angle & rpm
                                                              // we will lerp between those later
    private final double[] bestHood = new double[DIST.length];
    private final boolean[] saved = new boolean[DIST.length];

    // previous button states to tell if another has been "pressed"
    private boolean prevA, prevY, prevLB, prevRB, prevUp, prevDown, prevLeft, prevRight, prevLT, prevRT;

    @Override
    public void runOpMode() {
        //  same setup as MainTeleOp (follower, turret, transfer, intake)
        initDrive();
        turret = new Turret(hardwareMap, telemetry, follower);
        transfer = new Transfer(hardwareMap, telemetry);
        intake = new Intake(hardwareMap, telemetry);

        // flywheel and hood, controlled directly while tuning
        DcMotorEx flywheel = hardwareMap.get(DcMotorEx.class, "launcher");
        flywheel.setDirection(DcMotor.Direction.REVERSE);   //the motor is reversed
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        Servo hood = hardwareMap.get(Servo.class, "hood");

        int row = 0;
        double rpm = START_RPM;
        double hoodPos = HOOD_LOW_ANGLE;   // start at the bottom angle
        String status = "Drive to the row's distance, tune, press A";
        telemetry.addLine("Press START.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            //  drive (gamepad1)
            driveWithGamepad1();
            if (intakeToggle()) intake.toggle();

            //  choose cell (gamepad2)
            boolean rowChanged = false;
            if (pressed(gamepad2.left_bumper, prevLB))  { row = Math.max(0, row - 1); rowChanged = true; }
            if (pressed(gamepad2.right_bumper, prevRB)) { row = Math.min(DIST.length - 1, row + 1); rowChanged = true; }
            if (rowChanged && saved[row]) { rpm = bestRpm[row]; hoodPos = bestHood[row]; } // reload settings

            boolean lt = gamepad2.left_trigger > 0.5, rt = gamepad2.right_trigger > 0.5; // trigger check
            if (pressed(gamepad2.dpad_left, prevLeft))   rpm -= 25; // dpad check
            if (pressed(gamepad2.dpad_right, prevRight)) rpm += 25;
            if (pressed(lt, prevLT)) rpm -= 100;
            if (pressed(rt, prevRT)) rpm += 100;
            rpm = Math.max(MIN_RPM, Math.min(MAX_RPM, rpm)); // rpm safety

            // hood: up = higher angle = SMALLER number bc reversed
            if (pressed(gamepad2.dpad_up, prevUp))     hoodPos = Math.max(HOOD_HIGH_ANGLE, hoodPos - 0.01);
            if (pressed(gamepad2.dpad_down, prevDown)) hoodPos = Math.min(HOOD_LOW_ANGLE, hoodPos + 0.01);

            //save and print
            if (pressed(gamepad2.a, prevA)) {
                bestRpm[row] = rpm;
                bestHood[row] = hoodPos;
                saved[row] = true;
                boolean atLimit = hoodPos <= HOOD_HIGH_ANGLE + 1e-6 || hoodPos >= HOOD_LOW_ANGLE - 1e-6;
                status = String.format(Locale.US, "Saved %.0f in: %.0f rpm, hood %.2f%s",
                        DIST[row], rpm, hoodPos, atLimit ? "  (hood at LIMIT: change RPM instead)" : "");
            }
            if (pressed(gamepad2.y, prevY)) { // printing as java code to directly paste into our LookupTable
                RobotLog.ii("LookupTable", "\n" + arraysAsJava());
                status = allSaved() ? "Printed grid (Logcat tag LookupTable)"
                        : "Printed - some cells NOT saved yet";
            }
            //set prev states for next loop
            prevA = gamepad2.a; prevY = gamepad2.y;
            prevLB = gamepad2.left_bumper; prevRB = gamepad2.right_bumper;
            prevUp = gamepad2.dpad_up; prevDown = gamepad2.dpad_down;
            prevLeft = gamepad2.dpad_left; prevRight = gamepad2.dpad_right;
            prevLT = lt; prevRT = rt;

            // flywheel
            flywheel.setVelocity(rpm * FLYWHEEL_TICKS_PER_REV / 60.0);
            double actualRpm = flywheel.getVelocity() * 60.0 / FLYWHEEL_TICKS_PER_REV;
            boolean ready = Math.abs(actualRpm - rpm) <= rpm * READY_TOLERANCE;

            //aim, hood, shoot
            Pose goal = closestGoal();
            turret.aimAtFieldPoint(goal);
            hood.setPosition(hoodPos); // aiming at our closest goal (in MainTeleOp)
            if (shoot() && ready) transfer.startMotor(); else transfer.stopMotor();

            // distance from the turret pivot to the goal calculations
            Pose r = follower.pose();
            double pivotX = r.x() + Turret.PIVOT_OFFSET_X_IN * Math.cos(r.heading())
                    - Turret.PIVOT_OFFSET_Y_IN * Math.sin(r.heading());
            double pivotY = r.y() + Turret.PIVOT_OFFSET_X_IN * Math.sin(r.heading())
                    + Turret.PIVOT_OFFSET_Y_IN * Math.cos(r.heading());
            double distance = Math.hypot(goal.x() - pivotX, goal.y() - pivotY);

            turret.update();
            follower.update();

            // print
            telemetry.addLine(status);
            telemetry.addData("distance to goal", "%.1f in  (row wants %.0f, %+.1f)",
                    distance, DIST[row], distance - DIST[row]);
            telemetry.addData("ROW", "%.0f in", DIST[row]);
            telemetry.addData("rpm", "%.0f", rpm);
            telemetry.addData("hood", "%.2f", hoodPos);
            telemetry.addData("flywheel", "%.0f / %.0f rpm %s", actualRpm, rpm, ready ? "READY" : "");
            telemetry.addLine("--- saved (* = done) ---");
            for (int i = 0; i < DIST.length; i++) {
                telemetry.addLine(saved[i]
                        ? String.format(Locale.US, "%3.0f in: %5.0f rpm  hood %.2f *", DIST[i], bestRpm[i], bestHood[i])
                        : String.format(Locale.US, "%3.0f in:   ---", DIST[i]));
            }
            telemetry.update();
        }
        flywheel.setVelocity(0);
        transfer.stopMotor();
        turret.stop();
    }

    /** Grid as Java, ready to paste into new LookupTable(DIST, RPM, ...). */

/*
    private String arraysAsJava() { // just make saved data print as java code for lazy copy paste into LookupTable
        StringBuilder d = new StringBuilder("double[] DIST     = {");
        StringBuilder r = new StringBuilder("double[] BEST_RPM = {");
        StringBuilder h = new StringBuilder("double[] HOOD     = {");
        for (int i = 0; i < DIST.length; i++) {
            String sep = (i < DIST.length - 1) ? ", " : "";
            d.append(String.format(Locale.US, "%.0f", DIST[i])).append(sep);
            r.append(String.format(Locale.US, "%.0f", bestRpm[i])).append(sep);
            h.append(String.format(Locale.US, "%.3f", bestHood[i])).append(sep);
        }
        return d.append("};\n").append(r).append("};\n").append(h).append("};").toString();
    }

    private boolean allSaved() {
        for (boolean s : saved) if (!s) return false;
        return true;
    }

    /** True only on the loop the button goes from up to down. */

/*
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
*/