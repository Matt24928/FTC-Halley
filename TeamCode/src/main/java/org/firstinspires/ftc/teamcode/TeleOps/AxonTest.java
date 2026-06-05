package org.firstinspires.ftc.teamcode.TeleOps;

import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.RunCommand;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;

import org.firstinspires.ftc.teamcode.SubSystems.RTPAxon;

@TeleOp(name = "Full Axon Test", group = "Testing")
public class AxonTest extends CommandOpMode {

    private RTPAxon axon1;
    private RTPAxon axon2;

    private AnalogInput analog1;
    private AnalogInput analog2;

    private boolean pidMode = false;

    private double target = 0;

    private boolean previousA = false;
    private boolean previousB = false;
    private boolean previousY = false;
    private boolean previousDpadUp = false;
    private boolean previousDpadDown = false;
    private boolean previousDpadLeft = false;
    private boolean previousDpadRight = false;

    private final double gearRatio = 2.6666667;

    @Override
    public void initialize() {

        CRServo servo1 = hardwareMap.get(CRServo.class, "servo1");
        CRServo servo2 = hardwareMap.get(CRServo.class, "servo2");

        analog1 = hardwareMap.get(AnalogInput.class, "analog1");
        analog2 = hardwareMap.get(AnalogInput.class, "analog2");

        double encoderOffset1 = 207.7941; //36.84;
        double encoderOffset2 = 100.1845;//151.57;

        double analog1MinVoltage = 0.004;
        double analog1MaxVoltage = 3.2680;

        double analog2MinVoltage = 0.0190;
        double analog2MaxVoltage = 3.2710;

        double encoderScale1 = 1.025;
        double encoderScale2 = 1.0051;

        axon1 = new RTPAxon(
                servo1,
                analog1,
                encoderOffset1,
                analog1MinVoltage,
                analog1MaxVoltage
        );

        axon2 = new RTPAxon(
                servo2,
                analog2,
                encoderOffset2,
                analog2MinVoltage,
                analog2MaxVoltage
        );

        axon1.reverseServo(false);
        axon2.reverseServo(false);

        axon1.setEncoderScale(encoderScale1);
        axon2.setEncoderScale(encoderScale2);

        axon1.setPID(0.003, 0.0, 0.00008);
        axon2.setPID(0.003, 0.0, 0.00008);

        axon1.setMaxPower(0.2);
        axon2.setMaxPower(0.2);

        axon1.setTolerance(3);
        axon2.setTolerance(3);

        telemetry.addLine("Full Axon Test Ready");
        telemetry.addLine("LB = manual mode");
        telemetry.addLine("RB = PID mode");
        telemetry.addLine("A = servo1 only +");
        telemetry.addLine("B = servo2 only +");
        telemetry.addLine("Y = both +");
        telemetry.addLine("X = both -");
        telemetry.addLine("Dpad Right = PID +45 turret deg");
        telemetry.addLine("Dpad Left = PID -45 turret deg");
        telemetry.addLine("Dpad Up = PID +90 turret deg");
        telemetry.addLine("Dpad Down = PID -90 turret deg");
        telemetry.update();

        schedule(new RunCommand(() -> {

            double testPower = 0.5;

            if (gamepad1.left_bumper) {
                pidMode = false;
                axon1.setRtpEnabled(false);
                axon2.setRtpEnabled(false);
            }

            if (gamepad1.right_bumper) {
                pidMode = true;
                axon1.setRtpEnabled(true);
                axon2.setRtpEnabled(true);
            }

//            boolean dpadRightPressed = gamepad1.dpad_right && !previousDpadRight;
//            boolean dpadLeftPressed = gamepad1.dpad_left && !previousDpadLeft;
//            boolean dpadUpPressed = gamepad1.dpad_up && !previousDpadUp;
//            boolean dpadDownPressed = gamepad1.dpad_down && !previousDpadDown;

            if (gamepad1.dpad_right) {
                target = 45 * gearRatio;
                pidMode = true;
                axon1.setRtpEnabled(true);
                axon2.setRtpEnabled(true);
            }

            if (gamepad1.dpad_left) {
                target = 180 * gearRatio;
                pidMode = true;
                axon1.setRtpEnabled(true);
                axon2.setRtpEnabled(true);
            }

            if (gamepad1.dpad_up) {
                target = 90 * gearRatio;
                pidMode = true;
                axon1.setRtpEnabled(true);
                axon2.setRtpEnabled(true);
            }

            if (gamepad1.dpad_down) {
                target = -90 * gearRatio;
                pidMode = true;
                axon1.setRtpEnabled(true);
                axon2.setRtpEnabled(true);
            }


            if (pidMode) {

                axon1.setTargetRotation(target);
                axon2.setTargetRotation(target);

                axon1.update();
                axon2.update();

            } else {

                double power1 = 0;
                double power2 = 0;

                if (gamepad1.a) {
                    power1 = testPower;
                }

                if (gamepad1.b) {
                    power2 = testPower;
                }

                if (gamepad1.y) {
                    power1 = testPower;
                    power2 = testPower;
                }

                if (gamepad1.x) {
                    power1 = -testPower;
                    power2 = -testPower;
                }

                if(gamepad1.right_stick_button) {
                    power1 = 0;
                    power2 = 0;
                }

                axon1.setPower(power1);
                axon2.setPower(power2);

                axon1.update();
                axon2.update();
            }

            double axon1TurretAngle = axon1.getPosition() / gearRatio;
            double axon2TurretAngle = axon2.getPosition() / gearRatio;

            double rawDifference = axon2TurretAngle - axon1TurretAngle;
            double wrappedDifference = wrap(rawDifference);

            telemetry.addLine("==== FULL AXON TEST ====");
            telemetry.addData("Mode", pidMode ? "PID" : "MANUAL");

            telemetry.addLine("---- Analog Voltages ----");
            telemetry.addData("Analog1 Voltage", analog1.getVoltage());
            telemetry.addData("Analog2 Voltage", analog2.getVoltage());

            telemetry.addLine("---- Encoder Angles ----");
            telemetry.addData("Axon1 Encoder Angle", axon1.getEncoderAngle());
            telemetry.addData("Axon2 Encoder Angle", axon2.getEncoderAngle());

            telemetry.addLine("---- Continuous Position ----");
            telemetry.addData("Axon1 Position", axon1.getPosition());
            telemetry.addData("Axon2 Position", axon2.getPosition());

            telemetry.addLine("---- Turret Angles ----");
            telemetry.addData("Axon1 Turret Angle", axon1TurretAngle);
            telemetry.addData("Axon2 Turret Angle", axon2TurretAngle);
            telemetry.addData("Raw Difference", rawDifference);
            telemetry.addData("Wrapped Difference", wrappedDifference);
            telemetry.addData("Abs Wrapped Difference", Math.abs(wrappedDifference));

            telemetry.addLine("---- PID ----");
            telemetry.addData("Target Servo Deg", target);
            telemetry.addData("Target Turret Deg", target / gearRatio);
            telemetry.addData("Axon1 Error", target - axon1.getPosition());
            telemetry.addData("Axon2 Error", target - axon2.getPosition());
            telemetry.addData("Axon1 At Target", axon1.atTarget());
            telemetry.addData("Axon2 At Target", axon2.atTarget());

            telemetry.addLine("---- Power ----");
            telemetry.addData("Axon1 Power", axon1.getPower());
            telemetry.addData("Axon2 Power", axon2.getPower());

            telemetry.addData("Raw Dpad Right", gamepad1.dpad_right);
            telemetry.addData("Raw Dpad Left", gamepad1.dpad_left);
            telemetry.addData("Raw Dpad Up", gamepad1.dpad_up);
            telemetry.addData("Raw Dpad Down", gamepad1.dpad_down);

            telemetry.update();

            previousA = gamepad1.a;
            previousB = gamepad1.b;
            previousY = gamepad1.y;
            previousDpadUp = gamepad1.dpad_up;
            previousDpadDown = gamepad1.dpad_down;
            previousDpadLeft = gamepad1.dpad_left;
            previousDpadRight = gamepad1.dpad_right;
        }));
    }

    private double wrap(double angle) {
        while (angle > 180) {
            angle -= 360;
        }

        while (angle < -180) {
            angle += 360;
        }

        return angle;
    }
}