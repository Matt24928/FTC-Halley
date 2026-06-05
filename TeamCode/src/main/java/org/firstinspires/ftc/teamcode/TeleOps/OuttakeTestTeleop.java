package org.firstinspires.ftc.teamcode.TeleOps;

import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.button.GamepadButton;
import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.SubSystems.Intake;
import org.firstinspires.ftc.teamcode.SubSystems.Outtake;

@Configurable
@TeleOp(name = "Outtake Test", group = "Test")
public class OuttakeTestTeleop extends CommandOpMode {
    private Outtake outtake;
    private Intake intake;
    GamepadEx driver;
    public static double velocity = 0;

    @Override
    public void initialize() {
        reset();
        enable();

        outtake = new Outtake(hardwareMap);
        intake = new Intake(hardwareMap);
        driver = new GamepadEx(gamepad1);
        outtake.Angler_Init();

        new GamepadButton(driver, GamepadKeys.Button.A).whenPressed(() -> outtake.SetVelocity(velocity));
        new GamepadButton(driver, GamepadKeys.Button.BACK).whenPressed(outtake::Stop);
        new GamepadButton(driver, GamepadKeys.Button.DPAD_UP).whenPressed(() -> velocity += 50);
        new GamepadButton(driver, GamepadKeys.Button.DPAD_DOWN).whenPressed(() -> velocity -= 50);
        new GamepadButton(driver, GamepadKeys.Button.DPAD_RIGHT).whenPressed(() -> velocity += 10);
        new GamepadButton(driver, GamepadKeys.Button.DPAD_LEFT).whenPressed(() -> velocity -= 10);
        new GamepadButton(driver, GamepadKeys.Button.B).whenPressed(outtake::MoveAlittleA1);
        new GamepadButton(driver, GamepadKeys.Button.X).whenPressed(outtake::MoveAlittleA2);
    }

    @Override
    public void run(){
        super.run();
        if(gamepad1.right_trigger>0.2){
            intake.Eat();
        }else{
            intake.Stop();
        }

        if(gamepad1.left_trigger>0.2){
            outtake.Clapita_Sus();
        }
        else{
            outtake.Clapita_Jos();
        }
        telemetry.addLine("A: apply velocity | Back: stop");
        telemetry.addLine("Dpad up/down: +/-50 | Dpad right/left: +/-10");
        telemetry.addData("Selected Velocity", "%.1f ticks/s", velocity);
        telemetry.addData("Clapita", outtake.Clapita_Pose());
        telemetry.addData("Angler", outtake.Angler_Pose());
        outtake.OuttakeData(telemetry);
        telemetry.update();
    }
}
