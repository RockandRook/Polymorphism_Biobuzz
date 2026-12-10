package org.firstinspires.ftc.teamcode.OpModes.TeleOp;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.PedroPathing.Constants;

/**
 * Field-centric drive test using Pedro 3's follower.
 * Angles are field angles, CCW positive (Pedro convention).
 * Robot starts at (0, 0) facing 90 deg; the driver faces 180 deg.
 *
 * Left stick  = translate (relative to the driver)
 * Right stick = turn
 * Y           = re-zero: point the robot directly away from you (facing 180) and press
 */
@TeleOp(name = "Field Centric Test", group = "Test")
public class FieldCentricTest extends OpMode {

    private static final double START_HEADING = Math.toRadians(90);
    private static final double DRIVER_HEADING = Math.toRadians(180);

    private Follower follower;
    private GoBildaPinpointDriver pinpoint; // only for yaw scalar telemetry

    @Override
    public void init() {
        // create() builds the localizer (IMU calibration) and applies the yaw scalar.
        // Keep the robot still during init.
        follower = Constants.create(hardwareMap);
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        telemetry.addLine("Ready. Robot should be facing 90 deg.");
        telemetry.update();
    }

    @Override
    public void start() {
        follower.setPose(new Pose(0, 0, START_HEADING));
        follower.update();
    }

    @Override
    public void loop() {
        // Y: re-zero heading. Point the robot directly away from you, then press.
        if (gamepad1.yWasPressed()) {
            Pose p = follower.pose();
            follower.setPose(new Pose(p.x(), p.y(), DRIVER_HEADING));
        }

        double heading = follower.pose().heading();

        // fieldCentric() treats heading 0 as "away from the driver",
        // so pass the robot's heading relative to the driver's facing direction.
        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x,
                heading - DRIVER_HEADING
        );

        ManualDrive.driveOrHold(follower, powers);
        follower.update();

        Pose pose = follower.pose();
        telemetry.addData("X (in)", "%.2f", pose.x());
        telemetry.addData("Y (in)", "%.2f", pose.y());
        telemetry.addData("Heading (deg)", "%.2f", Math.toDegrees(pose.heading()));
        telemetry.addData("Yaw scalar", "%.6f", pinpoint.getYawScalar());
        telemetry.addLine("Y = re-zero (point robot away from you first)");
        telemetry.update();
    }
}