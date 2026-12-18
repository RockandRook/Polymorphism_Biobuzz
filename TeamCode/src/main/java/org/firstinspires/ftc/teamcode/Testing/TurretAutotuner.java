package org.firstinspires.ftc.teamcode.Testing;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.Subsystems.Turret;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Turret PIDF autotuner. Finds kS, kV, kP, kI and kD for {@link Turret}.
 *
 * SETUP: point the turret straight forward before INIT (that becomes 0°). The robot stays still;
 * the turret swings up to ±110°, so keep hands and wires clear. Use a charged battery.
 *
 * What it does (about 3 minutes):
 *   1. Resistance map: at 11 angles from -100° to +100°, slowly ramps power each way until the
 *      turret starts moving. Finds the normal friction and any stiff section (like the cable
 *      spring), and warns if that section needs more power than the controller can give.
 *   2. Speed vs power: runs across the range at several powers, fits power = kS + kV * speed
 *      (ignoring readings taken in a stiff section).
 *   3. Relay test: bang-bang oscillation around 0° (or the nearest normal spot) gives the ultimate
 *      gain and period, turned into starting PID gains (Ziegler-Nichols "no overshoot").
 *   4. Step tests with the real Turret controller: adjusts kP / kD / kI over a few rounds,
 *      keeping the best set (fast settling, little overshoot).
 *   5. Tracking test: follows a moving target and corrects kV so the turret doesn't lag.
 *
 * At the end the results show on the Driver Station and in Logcat (tag "TurretTuner"), ready to
 * paste into Turret.java. The tuned gains stay active so you can try them with the D-pad;
 * the original gains are restored when you press STOP. Nothing is saved automatically.
 */
@TeleOp(name = "Turret PIDF Autotuner", group = "Test")
@Disabled
public class TurretAutotuner extends LinearOpMode {

    private static final double SAFE_DEG = 110;      // tests stay inside ±this
    private static final double ABORT_DEG = 150;     // past this, power is cut (Turret limits: -165..200)
    private static final double MAX_TEST_POWER = 0.6;
    // Every target jump in the step tests is bigger than Turret's MAX_TARGET_STEP_DEG (45°), because
    // Turret treats smaller jumps as target motion and adds a feedforward kick that would skew the test.
    private static final double[] STEP_TARGETS = {60, -60, 30, -40, 20};
    private static final double SETTLE_BAND_DEG = 1.0;

    private Turret turret;
    private DcMotorEx motor;
    private VoltageSensor battery;
    private final ElapsedTime clock = new ElapsedTime();
    private final List<String> results = new ArrayList<>();
    private String phase = "Starting";
    private String status = "";
    private double lastAngle = 0;
    private double lastVel = 0;          // deg/s, from successive angle() readings
    private double prevAngleT = -1;
    private double brakeSecs = 0.15;     // stopping distance ~ speed * brakeSecs, learned during tests
    private double moveMinPower = 0.08;  // minimum power used when repositioning
    private final List<Double> stiffSpots = new ArrayList<>();   // angles with extra resistance
    private static final double STIFF_MARGIN_DEG = 15;           // treat this close to a stiff spot as stiff

    private double origP, origI, origD, origS, origV;

    private static class Abort extends RuntimeException {
        Abort(String msg) { super(msg); }
    }

    @Override
    public void runOpMode() {
        turret = new Turret(hardwareMap, telemetry, null);   // zeroes the encoder: turret must face forward
        motor = hardwareMap.get(DcMotorEx.class, "turret");  // same motor object Turret uses
        battery = hardwareMap.voltageSensor.iterator().next();
        origP = Turret.kP; origI = Turret.kI; origD = Turret.kD; origS = Turret.kS; origV = Turret.kV;

        telemetry.addLine("TURRET PIDF AUTOTUNER");
        telemetry.addLine("1. Turret must point straight forward NOW (this is 0°).");
        telemetry.addLine("2. Robot still, nothing near the turret. It swings up to ±110°.");
        telemetry.addLine("3. Charged battery. Takes about 2 minutes.");
        telemetry.addLine("Press STOP at any time to cut power.");
        telemetry.update();
        waitForStart();
        clock.reset();

        try {
            double volts = battery.getVoltage();
            results.add(String.format(Locale.US, "Battery: %.2f V", volts));

            double[] ff = measureFeedforward();   // {kS, kV}
            double kS = ff[0], kV = ff[1];

            double[] relay = relayTest(kS);       // {Ku, Tu}
            double ku = relay[0], tu = relay[1];
            double[] gains = {0.2 * ku, 0.4 * ku / tu, 0.0667 * ku * tu, kS, kV};
            results.add(String.format(Locale.US, "Start PID: P %.4f  I %.4f  D %.5f", gains[0], gains[1], gains[2]));

            gains = refineWithSteps(gains);
            gains = tuneKvByTracking(gains);
            report(gains, volts);
            manualCheck(gains);
        } catch (Abort a) {
            motor.setPower(0);
            phase = "STOPPED";
            status = a.getMessage();
            while (opModeIsActive()) {
                show();
                sleep(50);
            }
        } finally {
            motor.setPower(0);
            Turret.kP = origP; Turret.kI = origI; Turret.kD = origD; Turret.kS = origS; Turret.kV = origV;
        }
    }

    // ------------------------------------------------------------------ phase 1 and 2: kS, kV

    private double[] measureFeedforward() {
        phase = "1/5 Resistance map (breakaway power)";
        double[] spots = {-100, -80, -60, -40, -20, 0, 20, 40, 60, 80, 100};
        double[] left = new double[spots.length];
        double[] right = new double[spots.length];
        double[] all = new double[2 * spots.length];
        for (int i = 0; i < spots.length; i++) {
            moveTo(spots[i]);
            left[i] = breakaway(1);
            right[i] = breakaway(-1);
            all[2 * i] = left[i];
            all[2 * i + 1] = right[i];
            moveMinPower = Range.clip(median(all, 2 * i + 2) * 1.1, 0.05, 0.35);
        }
        double breakaway = median(all, all.length);   // normal friction, unaffected by a stiff section
        moveMinPower = Range.clip(breakaway * 1.1, 0.05, 0.35);
        results.add(String.format(Locale.US, "Normal breakaway: %.3f", breakaway));

        double stiffThreshold = Math.max(0.04, 0.3 * breakaway);
        double maxExtra = 0;
        StringBuilder where = new StringBuilder();
        for (int i = 0; i < spots.length; i++) {
            double extraLeft = left[i] - breakaway;
            double extraRight = right[i] - breakaway;
            double extra = Math.max(extraLeft, extraRight);
            if (extra > stiffThreshold) {
                stiffSpots.add(spots[i]);
                maxExtra = Math.max(maxExtra, extra);
                where.append(String.format(Locale.US, " %.0f°(%s +%.2f)", spots[i],
                        extraLeft > extraRight ? "turning left" : "turning right", extra));
            }
        }
        if (stiffSpots.isEmpty()) {
            results.add("No stiff section found from -100° to +100°.");
        } else {
            results.add("Stiff at:" + where);
            if (maxExtra > 0.8 * Turret.MAX_I_POWER) {
                results.add(String.format(Locale.US,
                        "WARNING: needs +%.2f power, near/over the integral cap MAX_I_POWER %.2f.",
                        maxExtra, Turret.MAX_I_POWER));
                results.add("The turret may stop short there. Raise MAX_I_POWER above that.");
            } else {
                results.add(String.format(Locale.US, "Extra +%.2f is within the integral cap (MAX_I_POWER %.2f).",
                        maxExtra, Turret.MAX_I_POWER));
            }
        }

        phase = "2/5 Speed vs power (kS, kV)";
        double[] extra = {0.05, 0.10, 0.18, 0.28, 0.40};
        List<double[]> points = new ArrayList<>();   // {speed deg/s, power}
        for (double e : extra) {
            double p = Math.min(breakaway + e, MAX_TEST_POWER);
            for (int dir : new int[]{1, -1}) {
                double speed = speedRun(p, dir);
                if (speed > 0) points.add(new double[]{speed, p});
            }
        }
        if (points.size() < 4) throw new Abort("Not enough good speed runs to fit kV.");

        // least squares: power = intercept + slope * speed
        int n = points.size();
        double sx = 0, sy = 0, sxx = 0, sxy = 0, syy = 0;
        for (double[] pt : points) {
            sx += pt[0]; sy += pt[1]; sxx += pt[0] * pt[0]; sxy += pt[0] * pt[1]; syy += pt[1] * pt[1];
        }
        double slope = (n * sxy - sx * sy) / (n * sxx - sx * sx);
        double intercept = (sy - slope * sx) / n;
        double r = (n * sxy - sx * sy) / Math.sqrt((n * sxx - sx * sx) * (n * syy - sy * sy));
        if (!(slope > 0)) throw new Abort("Speed didn't rise with power. Check the turret motor.");
        double kS = Range.clip(intercept, 0.6 * breakaway, breakaway);
        results.add(String.format(Locale.US, "Fit: power = %.3f + %.6f x speed (R² %.3f)", intercept, slope, r * r));
        results.add(String.format(Locale.US, "kS %.4f  kV %.6f", kS, slope));
        return new double[]{kS, slope};
    }

    /** Ramps power slowly until the turret moves 1°. Returns that power. */
    private double breakaway(int dir) {
        settle();
        double start = angle();
        double t0 = now();
        while (true) {
            double a = angle();
            check(a);
            double p = 0.08 * (now() - t0);   // 0.08 power per second
            if (p > 0.5) {
                motor.setPower(0);
                throw new Abort("Turret didn't move at 0.5 power. Is it jammed?");
            }
            double moved = (a - start) * dir;
            if (moved < -1.5) {
                motor.setPower(0);
                throw new Abort("Turret turned the wrong way: positive power must turn it LEFT (angle increasing).");
            }
            if (moved > 1.0) {
                motor.setPower(0);
                settle();
                return p;
            }
            motor.setPower(dir * p);
            status = String.format(Locale.US, "Ramping %s: power %.3f", dir > 0 ? "left" : "right", p);
            show();
        }
    }

    /** Runs across the range at constant power. Returns steady speed in deg/s, or -1 if unusable. */
    private double speedRun(double power, int dir) {
        moveTo(-dir * (SAFE_DEG - 10));
        settle();
        List<double[]> samples = new ArrayList<>();   // {t, angle}
        double t0 = now();
        double cutAngle, cutSpeed;
        motor.setPower(dir * power);
        while (true) {
            double a = angle();
            check(a);
            double v = velocity();
            double t = now() - t0;
            samples.add(new double[]{t, a});
            double stopAt = SAFE_DEG - Math.abs(v) * brakeSecs;
            if (a * dir >= stopAt || t > 8) {
                cutAngle = a;
                cutSpeed = Math.abs(v);
                break;
            }
            status = String.format(Locale.US, "Power %.2f %s: %.0f°/s", power, dir > 0 ? "left" : "right", Math.abs(v));
            show();
        }
        motor.setPower(0);
        settle();
        double stopDist = (angle() - cutAngle) * dir;
        if (cutSpeed > 30) brakeSecs = Math.max(brakeSecs, 1.3 * stopDist / cutSpeed);

        // steady speed = slope of angle vs time over the last 40% of the run (after accelerating),
        // skipping readings in a stiff section; if that leaves too few, use them all
        double tEnd = samples.get(samples.size() - 1)[0];
        int n = 0;
        double sx = 0, sy = 0, sxx = 0, sxy = 0;
        for (int pass = 0; pass < 2 && n < 4; pass++) {
            n = 0; sx = 0; sy = 0; sxx = 0; sxy = 0;
            for (double[] s : samples) {
                if (s[0] < 0.6 * tEnd) continue;
                if (pass == 0 && nearStiff(s[1])) continue;
                n++; sx += s[0]; sy += s[1]; sxx += s[0] * s[0]; sxy += s[0] * s[1];
            }
        }
        if (n < 4) return -1;
        double speed = Math.abs((n * sxy - sx * sy) / (n * sxx - sx * sx));
        status = String.format(Locale.US, "Power %.2f %s: steady %.0f°/s", power, dir > 0 ? "left" : "right", speed);
        return speed;
    }

    // ------------------------------------------------------------------ phase 3: relay test

    private double[] relayTest(double kS) {
        phase = "3/5 Relay oscillation (starting PID)";
        double h = 0.6;   // hysteresis in degrees, above encoder resolution
        double d = 0.05;  // relay power on top of kS
        double center = 0;   // nearest normal spot to 0°, so the spring doesn't skew the test
        for (double c : new double[]{0, -20, 20, -40, 40, -60, 60}) {
            if (!nearStiff(c)) { center = c; break; }
        }
        if (center != 0) results.add(String.format(Locale.US, "Relay test moved to %.0f° (0° is stiff)", center));
        for (int attempt = 0; attempt < 6; attempt++) {
            moveTo(center);
            settle();
            double[] r = relay(kS, d, h, center);   // {amplitude, period}, or null if no oscillation
            if (r == null) { d *= 1.8; continue; }
            if (r[0] > 15) { d *= 0.5; continue; }
            if (r[0] < 1.5) { d *= 1.8; continue; }
            double a = r[0];
            double ku = 4 * d / (Math.PI * Math.sqrt(Math.max(a * a - h * h, 0.25)));
            results.add(String.format(Locale.US, "Relay: amplitude %.2f°, period %.3f s, Ku %.4f", a, r[1], ku));
            return new double[]{ku, r[1]};
        }
        throw new Abort("Relay test never gave a clean oscillation.");
    }

    private double[] relay(double kS, double d, double h, double center) {
        int state = 1;
        int switches = 0;
        List<Double> upTimes = new ArrayList<>();
        List<Double> amps = new ArrayList<>();
        double hi = -1e9, lo = 1e9;
        double t0 = now();
        while (switches < 16) {
            double abs = angle();
            check(abs);
            double a = abs - center;
            if (Math.abs(a) > 40) {   // oscillation too big: back off
                motor.setPower(0);
                settle();
                return new double[]{99, 0};
            }
            if (now() - t0 > 6) {
                motor.setPower(0);
                settle();
                return null;
            }
            hi = Math.max(hi, a);
            lo = Math.min(lo, a);
            if (state > 0 && a > h) {
                state = -1;
                switches++;
            } else if (state < 0 && a < -h) {
                state = 1;
                switches++;
                if (switches >= 6) {   // skip the start-up cycles
                    upTimes.add(now());
                    amps.add((hi - lo) / 2);
                }
                hi = -1e9;
                lo = 1e9;
            }
            motor.setPower(state * (kS + d));
            status = String.format(Locale.US, "Relay power ±%.3f, switches %d", kS + d, switches);
            show();
        }
        motor.setPower(0);
        settle();
        if (upTimes.size() < 3) return null;
        double period = (upTimes.get(upTimes.size() - 1) - upTimes.get(0)) / (upTimes.size() - 1);
        double amp = 0;
        for (double x : amps) amp += x;
        amp /= amps.size();
        return new double[]{amp, period};
    }

    // ------------------------------------------------------------------ phase 4: step tests

    private double[] refineWithSteps(double[] start) {
        phase = "4/5 Step tests (refining PID)";
        double[] g = start.clone();
        double[] best = start.clone();
        double bestScore = Double.MAX_VALUE;
        int worseInARow = 0;
        for (int round = 1; round <= 6; round++) {
            apply(g);
            double[] m = stepRound(round);   // {score, maxOvershoot, unsettled, maxFinalErr, avgSettle}
            results.add(String.format(Locale.US, "R%d P%.4f I%.4f D%.5f: settle %.2fs over %.1f° miss %d",
                    round, g[0], g[1], g[2], m[4], m[1], (int) m[2]));
            if (m[0] < bestScore) {
                bestScore = m[0];
                best = g.clone();
                worseInARow = 0;
            } else if (++worseInARow >= 2) {
                break;
            }
            g = g.clone();
            if (m[1] > 1.5) {                    // overshooting: less P, more damping
                g[0] *= 0.8;
                g[2] *= 1.2;
            } else if (m[2] > 0 || m[3] > SETTLE_BAND_DEG) {   // stopping short: more I
                g[1] = g[1] <= 0 ? 0.005 : g[1] * 1.6;
            } else {                             // clean: try faster
                g[0] *= 1.2;
            }
        }
        results.add(String.format(Locale.US, "Best PID: P %.4f  I %.4f  D %.5f", best[0], best[1], best[2]));
        return best;
    }

    private double[] stepRound(int round) {
        moveTo(0);
        settle();
        turret.setTargetAngle(0);
        turret.resetController();
        turret.update();
        double prev = 0, settleSum = 0, maxOver = 0, unsettled = 0, maxFinal = 0;
        for (double target : STEP_TARGETS) {
            status = String.format(Locale.US, "Round %d: step %.0f° -> %.0f°", round, prev, target);
            double[] r = stepTest(prev, target);   // {overshoot, settleTime or -1, finalErr}
            maxOver = Math.max(maxOver, r[0]);
            maxFinal = Math.max(maxFinal, r[2]);
            if (r[1] < 0) {
                unsettled++;
                settleSum += 2.0;
            } else {
                settleSum += r[1];
            }
            prev = target;
        }
        motor.setPower(0);
        double avgSettle = settleSum / STEP_TARGETS.length;
        double score = avgSettle + 0.15 * maxOver + 1.0 * unsettled;
        return new double[]{score, maxOver, unsettled, maxFinal, avgSettle};
    }

    private double[] stepTest(double from, double to) {
        turret.setTargetAngle(to);
        double dir = Math.signum(to - from);
        double t0 = now(), inBandSince = -1, maxOver = 0, settleTime = -1;
        while (true) {
            turret.update();
            double a = angle();
            check(a);
            double t = now() - t0;
            maxOver = Math.max(maxOver, (a - to) * dir);
            if (Math.abs(to - a) < SETTLE_BAND_DEG) {
                if (inBandSince < 0) inBandSince = t;
                if (t - inBandSince > 0.4) {
                    settleTime = inBandSince;
                    break;
                }
            } else {
                inBandSince = -1;
            }
            if (t > 2.0) break;
            show();
        }
        return new double[]{maxOver, settleTime, Math.abs(to - lastAngle)};
    }

    // ------------------------------------------------------------------ phase 5: kV by tracking

    private double[] tuneKvByTracking(double[] g) {
        phase = "5/5 Tracking a moving target (kV)";
        double[] out = g.clone();
        double fitted = g[4];
        for (int iter = 1; iter <= 2; iter++) {
            double[] noI = out.clone();
            noI[1] = 0;   // so the integral doesn't hide the lag we're measuring
            apply(noI);
            double sum = 0;
            int n = 0;
            double worstLag = 0;
            for (double speed : new double[]{120, 240}) {
                for (int dir : new int[]{1, -1}) {
                    double lag = ramp(-dir * 80, dir * 80, speed);   // + = turret behind the target
                    sum += out[0] * lag / speed;
                    n++;
                    worstLag = Math.max(worstLag, Math.abs(lag));
                }
            }
            out[4] = Range.clip(out[4] + sum / n, 0.5 * fitted, 2.0 * fitted);
            results.add(String.format(Locale.US, "Track %d: worst lag %.2f°, kV -> %.6f", iter, worstLag, out[4]));
        }
        motor.setPower(0);
        return out;
    }

    /** Follows a target moving from 'from' to 'to' at 'speed'. Returns mean lag (deg) mid-ramp. */
    private double ramp(double from, double to, double speed) {
        moveTo(from);
        settle();
        turret.setTargetAngle(from);
        turret.resetController();
        turret.update();
        double dir = Math.signum(to - from);
        double duration = Math.abs(to - from) / speed;
        double t0 = now(), sum = 0;
        int n = 0;
        while (true) {
            double t = now() - t0;
            if (t > duration) break;
            double target = from + dir * speed * t;
            turret.setTargetAngle(target);
            turret.update();
            double a = angle();
            check(a);
            if (t > 0.3 * duration && t < 0.9 * duration) {
                sum += (target - a) * dir;
                n++;
            }
            status = String.format(Locale.US, "Ramp %.0f°/s %s", speed, dir > 0 ? "left" : "right");
            show();
        }
        motor.setPower(0);
        return n == 0 ? 0 : sum / n;
    }

    // ------------------------------------------------------------------ results

    private void report(double[] g, double volts) {
        String code = String.format(Locale.US,
                "    public static double kP = %.5f;\n" +
                "    public static double kI = %.5f;\n" +
                "    public static double kD = %.6f;\n" +
                "    public static double kS = %.4f;\n" +
                "    public static double kV = %.6f;",
                g[0], g[1], g[2], g[3], g[4]);
        RobotLog.ii("TurretTuner", "%s", "Tuned at " + String.format(Locale.US, "%.2f", volts) + " V\n" + code);
        results.add("RESULT (paste into Turret.java; also in Logcat tag TurretTuner):");
        for (String line : code.split("\n")) results.add(line.trim());
        results.add(String.format(Locale.US, "Old: kP %.4f kI %.4f kD %.5f kS %.3f kV %.5f",
                origP, origI, origD, origS, origV));
    }

    /** Tuned gains stay active here so they can be tried by hand. Restored on STOP. */
    private void manualCheck(double[] g) {
        apply(g);
        phase = "DONE: try the tuned gains (restored on STOP)";
        status = "D-pad: up 0°, left 90°, right -90°. Right stick X: nudge.";
        turret.resetController();
        double target = 0;
        while (opModeIsActive()) {
            if (gamepad1.dpad_up) target = 0;
            if (gamepad1.dpad_left) target = 90;
            if (gamepad1.dpad_right) target = -90;
            target = Range.clip(target - gamepad1.right_stick_x * 2, -SAFE_DEG, SAFE_DEG);
            turret.setTargetAngle(target);
            turret.update();
            double a = angle();
            check(a);
            show();
        }
    }

    // ------------------------------------------------------------------ helpers

    private void apply(double[] g) {
        Turret.kP = g[0];
        Turret.kI = g[1];
        Turret.kD = g[2];
        Turret.kS = g[3];
        Turret.kV = g[4];
    }

    /** Simple positioning loop (not the tuned controller), used between tests. */
    private void moveTo(double target) {
        double minP = moveMinPower;
        double t0 = now(), lastProgressT = t0, settledSince = -1;
        double lastA = angle();
        while (true) {
            double a = angle();
            check(a);
            double v = velocity();
            double e = target - a;
            double t = now();
            if (Math.abs(e) < 2 && Math.abs(v) < 10) {
                motor.setPower(0);
                if (settledSince < 0) settledSince = t;
                if (t - settledSince > 0.2) return;
            } else {
                settledSince = -1;
                double p = Range.clip(0.012 * e - 0.0006 * v, -0.35, 0.35) + Math.signum(e) * minP;
                motor.setPower(Range.clip(p, -0.5, 0.5));
                if (Math.abs(a - lastA) > 1) {
                    lastA = a;
                    lastProgressT = t;
                } else if (t - lastProgressT > 0.3) {   // stuck: push harder
                    minP = Math.min(minP + 0.02, 0.35);
                    lastProgressT = t;
                }
            }
            if (t - t0 > 6) {
                motor.setPower(0);
                throw new Abort(String.format(Locale.US, "Couldn't move the turret to %.0f°.", target));
            }
            show();
        }
    }

    private void settle() {
        motor.setPower(0);
        double t0 = now(), still = -1;
        while (now() - t0 < 1.5) {
            double a = angle();
            check(a);
            if (Math.abs(velocity()) < 3) {
                if (still < 0) still = now();
                if (now() - still > 0.15) return;
            } else {
                still = -1;
            }
            show();
        }
    }

    private void check(double a) {
        if (!opModeIsActive()) {
            motor.setPower(0);
            throw new Abort("Stopped.");
        }
        if (Math.abs(a) > ABORT_DEG) {
            motor.setPower(0);
            throw new Abort(String.format(Locale.US,
                    "Turret reached %.0f°, past the ±%.0f° safety limit. Power cut.", a, ABORT_DEG));
        }
    }

    private void show() {
        telemetry.addLine("Phase: " + phase);
        if (!status.isEmpty()) telemetry.addLine(status);
        telemetry.addData("Turret angle", "%.1f°", lastAngle);
        for (String r : results) telemetry.addLine(r);
        telemetry.update();
    }

    /** Reads the turret angle (through Turret, so it always uses Turret's encoder scaling). */
    private double angle() {
        double a = turret.getCurrentAngle();
        double t = now();
        if (prevAngleT >= 0 && t - prevAngleT > 0.003) {
            double v = (a - lastAngle) / (t - prevAngleT);
            lastVel = 0.5 * lastVel + 0.5 * v;   // light smoothing
            prevAngleT = t;
            lastAngle = a;
        } else if (prevAngleT < 0) {
            prevAngleT = t;
            lastAngle = a;
        }
        return a;
    }

    /** Turret speed in deg/s, updated by angle(). Call angle() first in each loop. */
    private double velocity() {
        return lastVel;
    }

    private double now() {
        return clock.seconds();
    }

    private boolean nearStiff(double angleDeg) {
        for (double s : stiffSpots) if (Math.abs(angleDeg - s) < STIFF_MARGIN_DEG) return true;
        return false;
    }

    /** Median of the first n values. */
    private static double median(double[] x, int n) {
        double[] c = java.util.Arrays.copyOf(x, n);
        java.util.Arrays.sort(c);
        return n % 2 == 1 ? c[n / 2] : 0.5 * (c[n / 2 - 1] + c[n / 2]);
    }
}
