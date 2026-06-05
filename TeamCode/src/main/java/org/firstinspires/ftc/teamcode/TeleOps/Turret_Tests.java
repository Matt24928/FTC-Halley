package org.firstinspires.ftc.teamcode.TeleOps;

import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.RunCommand;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.SubSystems.Turret;

@TeleOp(name = "Turret Tests", group = "Testing")
public class Turret_Tests extends CommandOpMode {

    private Turret turret;

    private boolean pidMode = false;
    private double robotHeading = 0;

    private double target = 0;

    @Override
    public void initialize() {

        turret = new Turret(hardwareMap);

        telemetry.addLine("Turret Command Test Ready");
        telemetry.addLine("LB = manual mode");
        telemetry.addLine("Left stick X = manual turret movement");
        telemetry.addLine("RB = PID mode");
        telemetry.addLine("A = 0 deg");
        telemetry.addLine("B = +45 deg");
        telemetry.addLine("X = -45 deg");
        telemetry.addLine("Dpad Right = +90 deg");
        telemetry.addLine("Dpad Left = -90 deg");
        telemetry.addLine("Dpad Up = +180 deg");
        telemetry.addLine("Dpad Down = -180 deg");
        telemetry.update();

        schedule(new RunCommand(() -> {
            turret.maxPower = 0.25;

            if (gamepad1.left_bumper) {
                pidMode = false;
            }

            if (gamepad1.right_bumper) {
                pidMode = true;
                turret.stopManual();
            }

            if (gamepad1.a) {
                target = 0;
                pidMode = true;
                turret.stopManual();
            }

            if (gamepad1.b) {
                target = 45;
                pidMode = true;
                turret.stopManual();
            }

            if (gamepad1.x) {
                target = -45;
                pidMode = true;
                turret.stopManual();
            }

            if (gamepad1.dpad_right) {
                target = 90;
                pidMode = true;
                turret.stopManual();
            }

            if (gamepad1.dpad_left) {
                target = -90;
                pidMode = true;
                turret.stopManual();
            }

            if (gamepad1.dpad_up) {
                target = 180;
                pidMode = true;
                turret.stopManual();
            }

            if (gamepad1.dpad_down) {
                target = -180;
                pidMode = true;
                turret.stopManual();
            }

            if (pidMode) {
                turret.setFieldTarget(target);
                turret.update(robotHeading);
            } else {
                double manualPower = gamepad1.left_stick_x * 0.2;

                turret.setManualPower(manualPower);
                turret.updateTrackingOnly();
            }

            telemetry.addLine("==== TEST CONTROLS ====");
            telemetry.addData("Mode", pidMode ? "PID" : "MANUAL");
            telemetry.addData("Target", target);
            telemetry.addData("At Target", turret.atTarget());
            telemetry.addData("Manual Stick X", gamepad1.left_stick_x);

            turret.telemetry(telemetry, robotHeading);

            telemetry.update();

        }));
    }
}