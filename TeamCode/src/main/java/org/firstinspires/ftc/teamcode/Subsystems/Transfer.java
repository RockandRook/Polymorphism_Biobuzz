package org.firstinspires.ftc.teamcode.Subsystems;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Transfer {
    private HardwareMap hardwareMap;
    private Telemetry telemetry;
    private DcMotor intakeMotor1;
    public Transfer(HardwareMap hardwareMap, Telemetry telemetry){
        this.hardwareMap = hardwareMap;
        this.telemetry = telemetry;
        intakeMotor1 = hardwareMap.get(DcMotor.class,"transfer");
    }

    public void setPower(double power) {
        intakeMotor1.setPower(power);
    }

    public void startMotor(){
        intakeMotor1.setPower(1);
    }
    public void startMotor(double vel){
        intakeMotor1.setPower(vel);
    }
    public void stopMotor(){
        intakeMotor1.setPower(0);
    }
    public void toggle(){
        if(intakeMotor1.getPower() == 0) startMotor();
        else stopMotor();
    }
    public Command run(long millis){
        return sequential(
                instant(this::startMotor),
                waitMs(millis),
                instant(this::stopMotor)
                );
    }
}
