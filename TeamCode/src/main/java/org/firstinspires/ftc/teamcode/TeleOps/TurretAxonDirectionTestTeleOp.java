package org.firstinspires.ftc.teamcode.TeleOps;

import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.RunCommand;
import com.arcrobotics.ftclib.command.button.GamepadButton;
import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;

@Configurable
@TeleOp(name = "Turret Axon Direction Test", group = "Test")
public class TurretAxonDirectionTestTeleOp extends CommandOpMode {
    private CRServo servo1;
    private CRServo servo2;
    private AnalogInput analog1;
    private AnalogInput analog2;
    private GamepadEx driver;

    public static double analog1MinVoltage = 0.0040;
    public static double analog1MaxVoltage = 3.2680;
    public static double analog2MinVoltage = 0.0190;
    public static double analog2MaxVoltage = 3.2710;
    public static double testPower = 0.06;
    public static double maxSingleAxonDelta = 3.0;
    public static double maxAxonDifference = 8.0;
    public static boolean reverseServo1 = false;
    public static boolean reverseServo2 = false;

    private int selectedAxon = 0;
    private double startAngle1;
    private double startAngle2;

    @Override
    public void initialize() {
        reset();
        enable();

        servo1 = hardwareMap.get(CRServo.class, "servo1");
        servo2 = hardwareMap.get(CRServo.class, "servo2");
        analog1 = hardwareMap.get(AnalogInput.class, "analog1");
        analog2 = hardwareMap.get(AnalogInput.class, "analog2");
        driver = new GamepadEx(gamepad1);

        holdNeutral();
        resetStartAngles();

        new GamepadButton(driver, GamepadKeys.Button.DPAD_LEFT).whenPressed(() -> selectedAxon = 1);
        new GamepadButton(driver, GamepadKeys.Button.DPAD_RIGHT).whenPressed(() -> selectedAxon = 2);
        new GamepadButton(driver, GamepadKeys.Button.DPAD_UP).whenPressed(() -> selectedAxon = 0);
        new GamepadButton(driver, GamepadKeys.Button.A).whenPressed(this::resetStartAngles);

        schedule(new RunCommand(this::runDirectionTest));

        telemetry.addLine("Turret Axon Direction Test initialized.");
        telemetry.addLine("Dpad up: both axons. Dpad left/right: single axon.");
        telemetry.addLine("Hold right trigger for +power, left trigger for -power.");
        telemetry.addLine("Single-axon mode auto-stops after a small delta to avoid binding.");
        telemetry.update();
    }

    private void runDirectionTest() {
        double command = 0.0;
        if (gamepad1.right_trigger > 0.1) {
            command = testPower;
        } else if (gamepad1.left_trigger > 0.1) {
            command = -testPower;
        }

        setSelectedPower(command);

        double angle1 = getAnalog1Angle();
        double angle2 = getAnalog2Angle();
        double delta1 = wrap(angle1 - startAngle1);
        double delta2 = wrap(angle2 - startAngle2);
        double axonDifference = wrap(delta2 - delta1);
        boolean stoppedBySafety = shouldStopForSafety(delta1, delta2, axonDifference);

        if (stoppedBySafety) {
            command = 0.0;
            holdNeutral();
        } else {
            setSelectedPower(command);
        }

        telemetry.addLine("==== TURRET AXON DIRECTION TEST ====");
        telemetry.addData("Selected Mode", getSelectedModeName());
        telemetry.addData("Commanded Power", "%.2f", command);
        telemetry.addData("Actual Servo1 Power", "%.2f", getServo1Power(command));
        telemetry.addData("Actual Servo2 Power", "%.2f", getServo2Power(command));
        telemetry.addData("Test Power", "%.2f", testPower);
        telemetry.addData("Stopped By Safety", stoppedBySafety);
        telemetry.addData("Max Single Axon Delta", "%.2f deg", maxSingleAxonDelta);
        telemetry.addData("Max Axon Difference", "%.2f deg", maxAxonDifference);
        telemetry.addLine("");
        telemetry.addData("Analog1 Voltage", "%.4f V", analog1.getVoltage());
        telemetry.addData("Analog2 Voltage", "%.4f V", analog2.getVoltage());
        telemetry.addData("Analog1 Angle", "%.2f deg", angle1);
        telemetry.addData("Analog2 Angle", "%.2f deg", angle2);
        telemetry.addData("Analog1 Delta From A", "%.2f deg", delta1);
        telemetry.addData("Analog2 Delta From A", "%.2f deg", delta2);
        telemetry.addData("Delta Difference", "%.2f deg", axonDifference);
        telemetry.addLine("");
        telemetry.addLine("For single-axon mode, tap trigger briefly and only read the sign of the delta.");
        telemetry.addLine("A: reset delta | Dpad up: both | Dpad left: axon1 | Dpad right: axon2");
        telemetry.update();
    }

    private void setSelectedPower(double power) {
        servo1.setPower(getServo1Power(power));
        servo2.setPower(getServo2Power(power));
    }

    private boolean shouldStopForSafety(double delta1, double delta2, double axonDifference) {
        if (selectedAxon == 1 && Math.abs(delta1) > maxSingleAxonDelta) {
            return true;
        }

        if (selectedAxon == 2 && Math.abs(delta2) > maxSingleAxonDelta) {
            return true;
        }

        return Math.abs(axonDifference) > maxAxonDifference;
    }

    private double getServo1Power(double command) {
        if (selectedAxon == 2) {
            return 0;
        }

        return applyReverse(command, reverseServo1);
    }

    private double getServo2Power(double command) {
        if (selectedAxon == 1) {
            return 0;
        }

        return applyReverse(command, reverseServo2);
    }

    private String getSelectedModeName() {
        if (selectedAxon == 1) {
            return "Axon 1 only";
        }

        if (selectedAxon == 2) {
            return "Axon 2 only";
        }

        return "Both axons";
    }

    private void holdNeutral() {
        if (servo1 != null) {
            servo1.setPower(0);
        }
        if (servo2 != null) {
            servo2.setPower(0);
        }
    }

    private void resetStartAngles() {
        startAngle1 = getAnalog1Angle();
        startAngle2 = getAnalog2Angle();
    }

    private double getAnalog1Angle() {
        return voltageToAngle(analog1.getVoltage(), analog1MinVoltage, analog1MaxVoltage);
    }

    private double getAnalog2Angle() {
        return voltageToAngle(analog2.getVoltage(), analog2MinVoltage, analog2MaxVoltage);
    }

    private double applyReverse(double power, boolean reverse) {
        return reverse ? -power : power;
    }

    private double voltageToAngle(double voltage, double minVoltage, double maxVoltage) {
        double clippedVoltage = clip(voltage, minVoltage, maxVoltage);
        return normalize(((clippedVoltage - minVoltage) / (maxVoltage - minVoltage)) * 360.0);
    }

    private double clip(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    private double normalize(double angle) {
        angle %= 360.0;
        if (angle < 0) {
            angle += 360.0;
        }
        return angle;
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
