package org.firstinspires.ftc.teamcode.Subsystems;

import android.graphics.Interpolator;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Robot {
    private HardwareMap hardwareMap;
    private Telemetry telemetry;
    private Follower follower;
    public Launcher launcher;
    public Intake intake;
    public Transfer transfer;
    public Turret turret;
    public FlowerRamp flowerRamp;
    public Indicators indicators;

    public Robot(HardwareMap hardwareMap, Telemetry telemetry, Follower follower){
        this.hardwareMap = hardwareMap;
        this.telemetry = telemetry;
        this.follower = follower;
        launcher = new Launcher(hardwareMap,telemetry,follower);
        intake = new Intake(hardwareMap,telemetry);
        transfer = new Transfer(hardwareMap,telemetry);
        turret = new Turret(hardwareMap, telemetry, follower);
        flowerRamp = new FlowerRamp(hardwareMap, telemetry);
        indicators = new Indicators(hardwareMap, telemetry);
    }
}
