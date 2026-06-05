package org.firstinspires.ftc.teamcode.TeleOps;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;

import java.util.ArrayList;
import java.util.List;
import java.util.Set;

@TeleOp(name = "Axon Analog Calibration", group = "Test")
public class AxonAnalogCalibrationTeleOp extends LinearOpMode {
    private final List<AnalogInput> analogInputs = new ArrayList<>();
    private final List<String> analogNames = new ArrayList<>();
    private final List<CRServo> neutralServos = new ArrayList<>();
    private final List<String> neutralServoNames = new ArrayList<>();

    @Override
    public void runOpMode() {
        addNeutralServoIfPresent("servo1");
        addNeutralServoIfPresent("servo2");
        holdServosNeutral();

        for (AnalogInput input : hardwareMap.getAll(AnalogInput.class)) {
            analogInputs.add(input);
            analogNames.add(getDisplayName(input));
        }

        if (analogInputs.isEmpty()) {
            telemetry.addLine("No AnalogInput devices found in the active config.");
            telemetry.addLine("Add the Axon feedback wire as an Analog Input, then rerun.");
            telemetry.update();
            waitForStart();
            return;
        }

        int selectedIndex = 0;
        double minVoltage = Double.POSITIVE_INFINITY;
        double maxVoltage = Double.NEGATIVE_INFINITY;
        boolean previousDpadLeft = false;
        boolean previousDpadRight = false;
        boolean previousA = false;

        telemetry.addLine("Rotate the Axon by hand. Press A to reset min/max.");
        telemetry.addLine("Use dpad left/right if there is more than one analog input.");
        telemetry.addData("Neutral CRServos", neutralServoNames.isEmpty() ? "none" : neutralServoNames);
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            holdServosNeutral();

            boolean dpadLeft = gamepad1.dpad_left;
            boolean dpadRight = gamepad1.dpad_right;
            boolean a = gamepad1.a;

            if (dpadLeft && !previousDpadLeft) {
                selectedIndex = (selectedIndex - 1 + analogInputs.size()) % analogInputs.size();
                minVoltage = Double.POSITIVE_INFINITY;
                maxVoltage = Double.NEGATIVE_INFINITY;
            }
            if (dpadRight && !previousDpadRight) {
                selectedIndex = (selectedIndex + 1) % analogInputs.size();
                minVoltage = Double.POSITIVE_INFINITY;
                maxVoltage = Double.NEGATIVE_INFINITY;
            }
            if (a && !previousA) {
                minVoltage = Double.POSITIVE_INFINITY;
                maxVoltage = Double.NEGATIVE_INFINITY;
            }

            AnalogInput input = analogInputs.get(selectedIndex);
            double voltage = input.getVoltage();
            double controllerMaxVoltage = input.getMaxVoltage();

            minVoltage = Math.min(minVoltage, voltage);
            maxVoltage = Math.max(maxVoltage, voltage);

            telemetry.addData("Analog input", "%d/%d %s",
                    selectedIndex + 1, analogInputs.size(), analogNames.get(selectedIndex));
            telemetry.addData("Voltage", "%.4f V", voltage);
            telemetry.addData("Observed min", "%.4f V", minVoltage);
            telemetry.addData("Observed max", "%.4f V", maxVoltage);
            telemetry.addData("Controller max", "%.4f V", controllerMaxVoltage);
            telemetry.addData("Percent of controller max", "%.2f%%",
                    safePercent(voltage, controllerMaxVoltage));
            telemetry.addData("Percent of observed max", "%.2f%%",
                    safePercent(voltage, maxVoltage));
            telemetry.addData("Degrees using controller max", "%.1f deg",
                    safeDegrees(voltage, controllerMaxVoltage));
            telemetry.addData("Degrees using observed max", "%.1f deg",
                    safeDegrees(voltage, maxVoltage));
            telemetry.addData("Neutral CRServos", neutralServoNames.isEmpty() ? "none" : neutralServoNames);
            telemetry.addLine("servo1/servo2 are held at power 0 if present.");
            telemetry.addLine("A: reset min/max | dpad left/right: select analog input");
            telemetry.update();

            previousDpadLeft = dpadLeft;
            previousDpadRight = dpadRight;
            previousA = a;
        }
    }

    private void addNeutralServoIfPresent(String name) {
        try {
            CRServo servo = hardwareMap.get(CRServo.class, name);
            servo.setPower(0);
            neutralServos.add(servo);
            neutralServoNames.add(name);
        } catch (Exception ignored) {
        }
    }

    private void holdServosNeutral() {
        for (CRServo servo : neutralServos) {
            servo.setPower(0);
        }
    }

    private String getDisplayName(AnalogInput input) {
        Set<String> names = hardwareMap.getNamesOf(input);
        if (names.isEmpty()) {
            return "(unnamed)";
        }
        return names.iterator().next();
    }

    private double safePercent(double voltage, double maxVoltage) {
        if (maxVoltage <= 0.0 || Double.isInfinite(maxVoltage)) {
            return 0.0;
        }
        return 100.0 * voltage / maxVoltage;
    }

    private double safeDegrees(double voltage, double maxVoltage) {
        if (maxVoltage <= 0.0 || Double.isInfinite(maxVoltage)) {
            return 0.0;
        }
        return 360.0 * voltage / maxVoltage;
    }
}
