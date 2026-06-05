package org.firstinspires.ftc.teamcode.TeleOps;

import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.RunCommand;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;

@Configurable
@TeleOp(name = "Turret Offset Calibration", group = "Test")
public class TurretOffsetCalibrationTeleOp extends CommandOpMode {
    private AnalogInput analog1;
    private AnalogInput analog2;
    private CRServo servo1;
    private CRServo servo2;

    public static double analog1MinVoltage = 0.0040;
    public static double analog1MaxVoltage = 3.2670;
    public static double analog2MinVoltage = 0.0010;
    public static double analog2MaxVoltage = 3.2690;

    @Override
    public void initialize() {
        reset();
        enable();

        servo1 = hardwareMap.get(CRServo.class, "servo1");
        servo2 = hardwareMap.get(CRServo.class, "servo2");
        holdServosNeutral();

        analog1 = hardwareMap.get(AnalogInput.class, "analog1");
        analog2 = hardwareMap.get(AnalogInput.class, "analog2");

        schedule(new RunCommand(this::showOffsets));

        telemetry.addLine("Turret Offset Calibration initialized.");
        telemetry.addLine("servo1/servo2 are initialized and held at neutral power 0.");
        telemetry.addLine("Put turret physically forward/0 deg, then copy the offset values.");
        telemetry.update();
    }

    private void showOffsets() {
        holdServosNeutral();

        double voltage1 = analog1.getVoltage();
        double voltage2 = analog2.getVoltage();
        double encoderAngle1 = voltageToAngle(voltage1, analog1MinVoltage, analog1MaxVoltage);
        double encoderAngle2 = voltageToAngle(voltage2, analog2MinVoltage, analog2MaxVoltage);

        telemetry.addLine("==== TURRET OFFSET CALIBRATION ====");
        telemetry.addLine("servo1/servo2 power is forced to 0 every loop.");
        telemetry.addData("Analog1 Voltage", "%.4f V", voltage1);
        telemetry.addData("Analog2 Voltage", "%.4f V", voltage2);
        telemetry.addData("Analog1 Encoder Angle", "%.4f deg", encoderAngle1);
        telemetry.addData("Analog2 Encoder Angle", "%.4f deg", encoderAngle2);
        telemetry.addLine("");
        telemetry.addLine("COPY THESE INTO Turret.java if turret is physically at 0:");
        telemetry.addData("encoderOffset1", "%.4f", encoderAngle1);
        telemetry.addData("encoderOffset2", "%.4f", encoderAngle2);
        telemetry.addLine("");
        telemetry.addData("Analog1 Range", "%.4f - %.4f V", analog1MinVoltage, analog1MaxVoltage);
        telemetry.addData("Analog2 Range", "%.4f - %.4f V", analog2MinVoltage, analog2MaxVoltage);
        telemetry.update();
    }

    private double voltageToAngle(double voltage, double minVoltage, double maxVoltage) {
        double clippedVoltage = clip(voltage, minVoltage, maxVoltage);
        return normalize(((clippedVoltage - minVoltage) / (maxVoltage - minVoltage)) * 360.0);
    }

    private void holdServosNeutral() {
        if (servo1 != null) {
            servo1.setPower(0);
        }

        if (servo2 != null) {
            servo2.setPower(0);
        }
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
}
