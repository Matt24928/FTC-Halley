package org.firstinspires.ftc.teamcode.SubSystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

@Configurable
public class Turret extends SubsystemBase {

    private final CRServo servo1;
    private final CRServo servo2;
    private final AnalogInput analog1;
    private final AnalogInput analog2;
    private final ElapsedTime timer = new ElapsedTime();

    public static int primaryAnalog = 2;

    public static double gearRatio = 2.6666;
    public static double minRelativeAngle = -180;
    public static double maxRelativeAngle = 170;

    public static double analog1MinVoltage = 0.0030;
    public static double analog1MaxVoltage = 3.2780;
    public static double analog2MinVoltage = 0.0030;
    public static double analog2MaxVoltage = 3.2630;

    public static double encoderOffset1 = 59.1176;
    public static double encoderOffset2 = 311.2915;
    public static double encoderScale1 = 1.03;
    public static double encoderScale2 = 1.03;

    public static boolean encoder1Reversed = false;
    public static boolean encoder2Reversed = false;
    public static boolean servo1Reversed = true;
    public static boolean servo2Reversed = true;
    public static boolean pidOutputReversed = true;

    public static double tolerance = 1.5;
    public static double integralLimit = 100.0;
    public static double analogDifferenceWarning = 20.0;
    public static boolean stopOnAnalogDifference = false;

    public double p = 0.007;
    public double i = 0.0;
    public double d = 0.00009;
    public double maxPower = 0.9;

    private double fieldTarget = 0;
    private double relativeTarget = 0;
    private double targetServoRotation = 0;

    private double currentAngle1 = 0;
    private double previousAngle1 = 0;
    private double totalRotation1 = 0;

    private double currentAngle2 = 0;
    private double previousAngle2 = 0;
    private double totalRotation2 = 0;

    private double power = 0;
    private double integralSum = 0;
    private double lastError = 0;

    public Turret(HardwareMap hw) {
        servo1 = hw.get(CRServo.class, "servo1");
        servo2 = hw.get(CRServo.class, "servo2");
        analog1 = hw.get(AnalogInput.class, "analog1");
        analog2 = hw.get(AnalogInput.class, "analog2");

        currentAngle1 = readAnalog1Angle();
        previousAngle1 = currentAngle1;
        totalRotation1 = wrap(currentAngle1) * encoderScale1;

        currentAngle2 = readAnalog2Angle();
        previousAngle2 = currentAngle2;
        totalRotation2 = wrap(currentAngle2) * encoderScale2;

        targetServoRotation = getPrimaryServoRotation();

        setDrivePower(0);
        timer.reset();
    }

    public double getRelativeAngle() {
        return getPrimaryServoRotation() / gearRatio;
    }

    public double getFieldAngle(double robotHeading) {
        return normalize(robotHeading + getRelativeAngle());
    }

    public void setFieldTarget(double angle) {
        fieldTarget = normalize(angle);
    }

    public double getFieldTarget() {
        return fieldTarget;
    }

    public void update(double robotHeading) {
        updateTracking();

        if (stopOnAnalogDifference && Math.abs(getAxonTurretAngleDifference()) > analogDifferenceWarning) {
            setDrivePower(0);
            resetPID();
            return;
        }

        relativeTarget = nearestBoundedEquivalent(
                wrap(fieldTarget - robotHeading),
                getRelativeAngle()
        );
        targetServoRotation = relativeTarget * gearRatio;

        double dt = timer.seconds();
        timer.reset();
        if (dt <= 0 || dt > 0.5) {
            setDrivePower(0);
            return;
        }

        double error = targetServoRotation - getPrimaryServoRotation();
        if (Math.abs(error) < tolerance * gearRatio) {
            setDrivePower(0);
            integralSum *= 0.9;
            lastError = error;
            return;
        }

        integralSum += error * dt;
        integralSum = clip(integralSum, -integralLimit, integralLimit);

        double derivative = (error - lastError) / dt;
        lastError = error;

        double output = p * error + i * integralSum + d * derivative;
        if (pidOutputReversed) {
            output = -output;
        }

        setDrivePower(output);
    }

    public void updateTrackingOnly() {
        updateTracking();
    }

    public void setManualPower(double manualPower) {
        resetPID();
        setDrivePower(manualPower);
    }

    public void stopManual() {
        resetPID();
        setDrivePower(0);
    }

    public boolean atTarget() {
        return Math.abs(targetServoRotation - getPrimaryServoRotation()) < tolerance * gearRatio;
    }

    public double getPower() {
        return power;
    }

    public double getAxonTurretAngleDifference() {
        return (totalRotation1 - totalRotation2) / gearRatio;
    }

    private void updateTracking() {
        currentAngle1 = readAnalog1Angle();
        double delta1 = wrap(currentAngle1 - previousAngle1);
        totalRotation1 += delta1 * encoderScale1;
        previousAngle1 = currentAngle1;

        currentAngle2 = readAnalog2Angle();
        double delta2 = wrap(currentAngle2 - previousAngle2);
        totalRotation2 += delta2 * encoderScale2;
        previousAngle2 = currentAngle2;
    }

    private double getPrimaryServoRotation() {
        return primaryAnalog == 2 ? totalRotation2 : totalRotation1;
    }

    private double readAnalog1Angle() {
        return readAngle(
                analog1,
                analog1MinVoltage,
                analog1MaxVoltage,
                encoderOffset1,
                encoder1Reversed
        );
    }

    private double readAnalog2Angle() {
        return readAngle(
                analog2,
                analog2MinVoltage,
                analog2MaxVoltage,
                encoderOffset2,
                encoder2Reversed
        );
    }

    private double readAngle(
            AnalogInput analog,
            double minVoltage,
            double maxVoltage,
            double offset,
            boolean reversed
    ) {
        double voltage = clip(analog.getVoltage(), minVoltage, maxVoltage);
        double angle = ((voltage - minVoltage) / (maxVoltage - minVoltage)) * 360.0;

        if (reversed) {
            angle = 360.0 - angle;
        }

        return normalize(angle - offset);
    }

    private double readOffsetIfForward(
            AnalogInput analog,
            double minVoltage,
            double maxVoltage,
            boolean reversed
    ) {
        double voltage = clip(analog.getVoltage(), minVoltage, maxVoltage);
        double angle = ((voltage - minVoltage) / (maxVoltage - minVoltage)) * 360.0;

        if (reversed) {
            angle = 360.0 - angle;
        }

        return normalize(angle);
    }

    private void setDrivePower(double requestedPower) {
        power = clip(requestedPower, -maxPower, maxPower);

        if (Math.abs(power) < 0.04) {
            power = 0;
        }

        servo1.setPower(servo1Reversed ? -power : power);
        servo2.setPower(servo2Reversed ? -power : power);
    }

    private void resetPID() {
        integralSum = 0;
        lastError = 0;
        timer.reset();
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

    private double clip(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    private double nearestBoundedEquivalent(double target, double reference) {
        double best = clip(target, minRelativeAngle, maxRelativeAngle);
        double bestDistance = Math.abs(best - reference);

        for (int turns = -1; turns <= 1; turns++) {
            double candidate = target + 360 * turns;
            if (candidate < minRelativeAngle || candidate > maxRelativeAngle) {
                continue;
            }

            double distance = Math.abs(candidate - reference);
            if (distance < bestDistance) {
                best = candidate;
                bestDistance = distance;
            }
        }

        return best;
    }

    public void telemetry(Telemetry tel, double robotHeading) {
        tel.addLine("==== TURRET ====");
        tel.addData("Primary Analog", primaryAnalog);
        tel.addData("Robot Heading", robotHeading);
        tel.addData("Turret Relative", getRelativeAngle());
        tel.addData("Turret Field", getFieldAngle(robotHeading));
        tel.addData("Field Target", fieldTarget);
        tel.addData("Relative Target", relativeTarget);
        tel.addData("Relative Limits", "%.1f to %.1f deg", minRelativeAngle, maxRelativeAngle);
        tel.addData("Field Error", wrap(fieldTarget - getFieldAngle(robotHeading)));
        tel.addData("Servo Error", targetServoRotation - getPrimaryServoRotation());
        tel.addData("Analog Difference", getAxonTurretAngleDifference());
        tel.addData("Analog Difference High", Math.abs(getAxonTurretAngleDifference()) > analogDifferenceWarning);
        tel.addData("Analog1 Voltage", analog1.getVoltage());
        tel.addData("Analog2 Voltage", analog2.getVoltage());
        tel.addData("Analog1 Angle", currentAngle1);
        tel.addData("Analog2 Angle", currentAngle2);
        tel.addData("Zero Offset1 If Turret Forward", readOffsetIfForward(analog1, analog1MinVoltage, analog1MaxVoltage, encoder1Reversed));
        tel.addData("Zero Offset2 If Turret Forward", readOffsetIfForward(analog2, analog2MinVoltage, analog2MaxVoltage, encoder2Reversed));
        tel.addData("Total Rotation1", totalRotation1);
        tel.addData("Total Rotation2", totalRotation2);
        tel.addData("Target Servo Rotation", targetServoRotation);
        tel.addData("Encoder1 Reversed", encoder1Reversed);
        tel.addData("Encoder2 Reversed", encoder2Reversed);
        tel.addData("PID Output Reversed", pidOutputReversed);
        tel.addData("Servo1 Reversed", servo1Reversed);
        tel.addData("Servo2 Reversed", servo2Reversed);
        tel.addData("Power", power);
    }
}
