package org.firstinspires.ftc.teamcode.Subsystems;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class FlowerRamp {
    private Telemetry telemetry;
    private HardwareMap hardwareMap;
    private Servo servo;
    private double downPos;
    private double upPos;
    private boolean up;
    public FlowerRamp(HardwareMap hardwareMap,Telemetry telemetry){
        this.hardwareMap = hardwareMap;
        this.telemetry = telemetry;
    }
    public void up(){
        servo.setPosition(upPos);
        up = true;
    }
    public void down(){
        servo.setPosition(downPos);
        up = false;
    }
    public void toggle(){
        if(up){
            down();
        }else{
            up();
        }
    }
}
