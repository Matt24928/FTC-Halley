package org.firstinspires.ftc.teamcode.TeleOps;


import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.SubSystems.Holonomic;


@TeleOp(name = "TeleOp Harambe")
public class TeleOpHarambeCareMerge extends LinearOpMode {
    Holonomic holonomic = null;
    public void runOpMode(){
        holonomic = Holonomic.getInstance(hardwareMap,gamepad1,gamepad2);
        if(!holonomic.getStatus()){
            holonomic.start();
        }


    }

}
