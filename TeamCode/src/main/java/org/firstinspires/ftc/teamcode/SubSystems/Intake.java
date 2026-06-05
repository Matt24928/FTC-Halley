package org.firstinspires.ftc.teamcode.SubSystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.bylazar.field.PanelsField;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Intake extends SubsystemBase {
    private DcMotorEx intakeF,intakeS;
    public Intake(HardwareMap hw){
        intakeF = hw.get(DcMotorEx.class,"intakeF");
        intakeS = hw.get(DcMotorEx.class,"intakeS");
        intakeF.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeS.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeS.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeF.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeF.setDirection(DcMotorSimple.Direction.REVERSE);
    }
    public void Eat(){
        intakeF.setPower(1);
        intakeS.setPower(1);
    }
    public void Stop(){
        intakeF.setPower(0);
        intakeS.setPower(0);
    }
}
