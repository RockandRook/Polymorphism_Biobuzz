package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Intake {
    private HardwareMap hardwareMap;
    private Telemetry telemetry;

    private CRServo intakeMotor1;
    private boolean running;
    public Intake(HardwareMap hardwareMap, Telemetry telemetry){
        this.hardwareMap = hardwareMap;
        this.telemetry = telemetry;
        running = false;
        intakeMotor1 = hardwareMap.get(CRServo.class,"intake");
    }

    public void startMotor(){
        intakeMotor1.setPower(1);
        running = true;
    }
    public void stopMotor(){
        intakeMotor1.setPower(0);
        running = false;
    }
    public boolean running(){
        return running;
    }
    public void toggle(){
        if(!running){ startMotor();}
        else stopMotor();
        telemetry.addLine("Toggled");
    }
}