package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Indicators {
    private Telemetry telemetry;
    private HardwareMap hardwareMap;
    private Servo INDR;
    private Servo INDL;
    public static final double RED = 0.277;
    public static final double BLUE = 0.611;
    public static final double VIOLET = 0.722;
    public static final double WHITE = 0.8;
    public static final double OFF = 0.1;
    public Indicators(HardwareMap hardwareMap, Telemetry telemetry){
        this.hardwareMap = hardwareMap;
        this.telemetry = telemetry;
        INDR = hardwareMap.get(Servo.class, "INDR");
        INDL = hardwareMap.get(Servo.class, "INDL");
        setColor(this.OFF);
    }
    public void setColor(double color){
        INDR.setPosition(color);
        INDL.setPosition(color);
    }
}
