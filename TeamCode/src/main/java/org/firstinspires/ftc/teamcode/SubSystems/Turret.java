package org.firstinspires.ftc.teamcode.SubSystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;


public class Turret extends SubsystemBase {

    private final CRServo servo1;
    private final CRServo servo2;
    private final AnalogInput analog1;
    private final AnalogInput analog2;
    private final HardwareMap hardwareMap;
    private DcMotorEx throughBoreEncoder;
    private final ElapsedTime timer = new ElapsedTime();

    public static int primaryAnalog = 2;
    public static boolean useThroughBoreEncoder = false;
    public static String throughBoreEncoderName = "intakeF";
    public static boolean resetThroughBoreEncoderOnInit = false;
    public static double throughBoreTicksPerRevolution = 8192.0;
    public static double throughBoreEncoderRevolutionsPerTurretRevolution = 1.0;
    public static double throughBoreEncoderGearTeeth = 87;
    public static double throughBoreTurretGearTeeth = 200;
    public static boolean throughBoreEncoderReversed = true;
    public static boolean compensateThroughBoreMotorDirection = true;
    public static int THROUGH_BORE_START_FROM_ANALOG = 0;
    public static int THROUGH_BORE_START_FROM_MANUAL_ANGLE = 1;
    public static int THROUGH_BORE_START_FROM_ZERO = 2;
    public static int throughBoreStartReferenceMode = THROUGH_BORE_START_FROM_ANALOG;
    public static double throughBoreManualStartTurretAngle = 0.0;

    public static boolean useAutoToTeleOpHandoff = true;
    public static double handoffMaxAgeSeconds = 30.0;
    public static double handoffMaxAnalogDisagreementDegrees = 25.0;

    public static double gearRatio = 2.6666;
    public static double minRelativeAngle = -160;
    public static double maxRelativeAngle = 160;

    public static double analog1MinVoltage = 0.0030;
    public static double analog1MaxVoltage = 3.2780;
    public static double analog2MinVoltage = 0.0030;
    public static double analog2MaxVoltage = 3.2630;

    public static double encoderOffset1 = 11.6519;//43.2;//96.9527
    public static double encoderOffset2 = 41.1902;//40.0859;//73.1043
    public static double encoderScale1 = 1.03;
    public static double encoderScale2 = 1.03;

    public static boolean encoder1Reversed = false;
    public static boolean encoder2Reversed = false;
    public static boolean servo1Reversed = true;
    public static boolean servo2Reversed = true;
    public static boolean pidOutputReversed = true;

    public static double tolerance = 0.7;
    public static double integralLimit = 100.0;
    public static double analogDifferenceWarning = 20.0;
    public static boolean stopOnAnalogDifference = false;
    public static boolean stopOnRelativeTargetOutOfRange = false;
    public static double relativeTargetOutOfRangeTolerance = 2.0;
    public static double outOfRangeHoldTolerance = 4.0;
    public static double outOfRangeMaxPower = 0.25;

    public double p = 0.004;//0.006
    public double i = 0.00001;
    public double d = 0.0001;// 0.0002

    public double kS = 0.03;
    public double smallKS = 0.015;

    public static boolean useSmallErrorPID = true;
    public static double smallErrorThresholdDegrees = 2.5;
    public double smallP = 0.0003;
    public double smallI = 0.0;
    public double smallD = 0.00003;
    public double maxPower = 1;

    private double fieldTarget = 0;
    private boolean useFixedRelativeTarget = false;
    private double fixedRelativeTarget = 0;
    private double requestedRelativeTarget = 0;
    private double relativeTarget = 0;
    private double targetServoRotation = 0;
    private boolean relativeTargetOutOfRange = false;
    private boolean fieldTargetMovementLimited = false;
    private double movementLimitBaseFieldTarget = 0;
    private double movementLimitRequestedFieldTarget = 0;
    private double movementLimitBaseRelativeTarget = 0;
    private double movementLimitRequestedRelativeTarget = 0;
    private double movementLimitFinalRelativeTarget = 0;
    private double movementLimitMaxDegrees = 0;

    private double currentAngle1 = 0;
    private double previousAngle1 = 0;
    private double totalRotation1 = 0;

    private double currentAngle2 = 0;
    private double previousAngle2 = 0;
    private double totalRotation2 = 0;

    private boolean throughBoreAvailable = false;
    private int throughBoreStartTicks = 0;
    private int throughBoreCurrentTicks = 0;
    private double throughBoreStartTurretAngle = 0;
    private double throughBoreTurretAngle = 0;
    private boolean usedHandoffAtInit = false;
    private double analogStartupTurretAngle = 0;

    private static boolean handoffValid = false;
    private static double handoffRelativeAngle = 0;
    private static double handoffFieldAngle = 0;
    private static long handoffTimeMillis = 0;

    private double power = 0;
    private double integralSum = 0;
    private double lastError = 0;
    private boolean usingSmallErrorPID = false;
    private double lastAllowedServoError = 0;
    private double lastServoError = 0;
    private double lastDerivative = 0;
    private double lastPidOutput = 0;

    public Turret(HardwareMap hw) {
        hardwareMap = hw;
        servo1 = hw.get(CRServo.class, "servo1");
        servo2 = hw.get(CRServo.class, "servo2");
        analog1 = hw.get(AnalogInput.class, "analog1");
        analog2 = hw.get(AnalogInput.class, "analog2");
        throughBoreEncoder = getOptionalThroughBoreEncoder(hw);

        currentAngle1 = readAnalog1Angle();
        previousAngle1 = currentAngle1;
        totalRotation1 = wrap(currentAngle1) * encoderScale1;

        currentAngle2 = readAnalog2Angle();
        previousAngle2 = currentAngle2;
        totalRotation2 = wrap(currentAngle2) * encoderScale2;

        initializeThroughBoreTracking(true);
        targetServoRotation = getPrimaryServoRotation();

        setDrivePower(0);
        timer.reset();
    }

    public double getRelativeAngle() {
        return getTrackedTurretAngle();
    }
    public double getFieldAngle(double robotHeading) {
        return normalize(robotHeading + getRelativeAngle()); //Maybe a math problem due to CCW or a sign error
    }

    public static void clearHandoff() {
        handoffValid = false;
        handoffRelativeAngle = 0;
        handoffFieldAngle = 0;
        handoffTimeMillis = 0;
    }

    public void saveHandoff(double robotHeading) {
        handoffRelativeAngle = getRelativeAngle();
        handoffFieldAngle = getFieldAngle(robotHeading);
        handoffTimeMillis = System.currentTimeMillis();
        handoffValid = true;
    }

    public void resyncThroughBoreFromAnalog() {
        throughBoreEncoder = getOptionalThroughBoreEncoder(hardwareMap);
        initializeThroughBoreTracking(false, true);
        resetPID();
    }

    public void resetAnalogZeroHere() {
        currentAngle1 = readAnalog1Angle();
        previousAngle1 = currentAngle1;
        totalRotation1 = 0;

        currentAngle2 = readAnalog2Angle();
        previousAngle2 = currentAngle2;
        totalRotation2 = 0;

        if (useThroughBoreEncoder) {
            initializeThroughBoreTracking(false, true);
        }

        targetServoRotation = getPrimaryServoRotation();
        resetPID();
    }

    public void setFieldTarget(double angle) {
        fieldTarget = normalize(angle);
        useFixedRelativeTarget = false;
        fieldTargetMovementLimited = false;
    }

    public void setRelativeTarget(double angle) {
        fixedRelativeTarget = wrap(angle);
        useFixedRelativeTarget = true;
        fieldTargetMovementLimited = false;
    }

    public double getFieldTarget() {
        return fieldTarget;
    }

    public double getFixedRelativeTarget() {
        return fixedRelativeTarget;
    }

    public boolean isUsingFixedRelativeTarget() {
        return useFixedRelativeTarget;
    }

    public void setFieldTargetWithMovementLimit(
            double requestedFieldTarget,
            double baseFieldTarget,
            double robotHeading,
            double maxMovementDegrees
    ) {
        if (Double.isNaN(maxMovementDegrees) || Double.isInfinite(maxMovementDegrees)) {
            setFieldTarget(requestedFieldTarget);
            return;
        }

        double safeMaxMovement = Math.max(0.0, maxMovementDegrees);
        double baseRelativeTarget = wrap(normalize(baseFieldTarget) - robotHeading);
        double requestedRelativeTarget = nearestEquivalent(
                wrap(normalize(requestedFieldTarget) - robotHeading),
                baseRelativeTarget
        );
        double finalRelativeTarget = clip(
                requestedRelativeTarget,
                baseRelativeTarget - safeMaxMovement,
                baseRelativeTarget + safeMaxMovement
        );

        fieldTarget = normalize(robotHeading + finalRelativeTarget);
        fieldTargetMovementLimited = Math.abs(wrap(finalRelativeTarget - requestedRelativeTarget)) > 0.01;
        movementLimitBaseFieldTarget = normalize(baseFieldTarget);
        movementLimitRequestedFieldTarget = normalize(requestedFieldTarget);
        movementLimitBaseRelativeTarget = baseRelativeTarget;
        movementLimitRequestedRelativeTarget = requestedRelativeTarget;
        movementLimitFinalRelativeTarget = finalRelativeTarget;
        movementLimitMaxDegrees = safeMaxMovement;
    }

    public void updateWithFieldTargetMovementLimit(
            double requestedFieldTarget,
            double baseFieldTarget,
            double robotHeading,
            double maxMovementDegrees
    ) {
        setFieldTargetWithMovementLimit(
                requestedFieldTarget,
                baseFieldTarget,
                robotHeading,
                maxMovementDegrees
        );
        update(robotHeading);
    }

    public boolean isRelativeTargetOutOfRange() {
        return relativeTargetOutOfRange;
    }

    public double getRequestedRelativeTarget() {
        return requestedRelativeTarget;
    }

    public double getRelativeTarget() {
        return relativeTarget;
    }

    public void update(double robotHeading) {
        updateTracking();

        if (stopOnAnalogDifference && Math.abs(getAxonTurretAngleDifference()) > analogDifferenceWarning) {
            setDrivePower(0);
            resetPID();
            return;
        }

        if (useFixedRelativeTarget) {
            requestedRelativeTarget = nearestEquivalent(
                    fixedRelativeTarget,
                    getRelativeAngle()
            );
            fieldTarget = normalize(robotHeading + fixedRelativeTarget);
        } else {
            requestedRelativeTarget = nearestEquivalent(
                    wrap(fieldTarget - robotHeading),
                    getRelativeAngle()
            );
        }

        relativeTargetOutOfRange =
                requestedRelativeTarget < minRelativeAngle - relativeTargetOutOfRangeTolerance
                        || requestedRelativeTarget > maxRelativeAngle + relativeTargetOutOfRangeTolerance;

        relativeTarget = clip(requestedRelativeTarget, minRelativeAngle, maxRelativeAngle);
        targetServoRotation = relativeTarget * gearRatio;

        if (relativeTargetOutOfRange && stopOnRelativeTargetOutOfRange) {
            setDrivePower(0);
            resetPID();
            return;
        }

        double dt = timer.seconds();
        timer.reset();
        if (dt <= 0 || dt > 0.5) {
            setDrivePower(0);
            return;
        }

        double allowedError = tolerance * gearRatio;
        if (relativeTargetOutOfRange) {
            allowedError = Math.max(allowedError, outOfRangeHoldTolerance * gearRatio);
        }
        lastAllowedServoError = allowedError;

        double error = targetServoRotation - getPrimaryServoRotation();
        lastServoError = error;

        usingSmallErrorPID = useSmallErrorPID
                && Math.abs(error / gearRatio) <= smallErrorThresholdDegrees;

        if (Math.abs(error) < allowedError) {
            setDrivePower(0);
            integralSum *= 0.9;
            lastError = error;
            lastDerivative = 0;
            lastPidOutput = 0;
            return;
        }

        integralSum += error * dt;
        integralSum = clip(integralSum, -integralLimit, integralLimit);

        double derivative = (error - lastError) / dt;
        lastError = error;
        lastDerivative = derivative;

        double activeP = usingSmallErrorPID ? smallP : p;
        double activeI = usingSmallErrorPID ? smallI : i;
        double activeD = usingSmallErrorPID ? smallD : d;
        double activeKS = usingSmallErrorPID ? smallKS : kS;

        double output =
                activeP * error
                        + activeI * integralSum
                        + activeD * derivative;

        output += Math.signum(error) * activeKS;

        if (pidOutputReversed) {
            output = -output;
        }

        if (relativeTargetOutOfRange) {
            output = clip(output, -outOfRangeMaxPower, outOfRangeMaxPower);
        }

        lastPidOutput = output;
        setDrivePower(output);
    }

    public void updateTrackingOnly() {
        updateTracking();
    }

    public void setManualPower(double manualPower) {
        updateTracking();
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

    public double getServoError() {
        return targetServoRotation - getPrimaryServoRotation();
    }

    public double getTurretAngleError() {
        return getServoError() / gearRatio;
    }

    public double getFieldError(double robotHeading) {
        return wrap(fieldTarget - getFieldAngle(robotHeading));
    }

    public double getTargetServoRotation() {
        return targetServoRotation;
    }

    public double getAllowedTurretError() {
        return lastAllowedServoError / gearRatio;
    }

    public boolean isUsingSmallErrorPID() {
        return usingSmallErrorPID;
    }

    public double getLastDerivative() {
        return lastDerivative;
    }

    public double getLastPidOutput() {
        return lastPidOutput;
    }

    public double getAxonTurretAngleDifference() {
        return (totalRotation1 - totalRotation2) / gearRatio;
    }

    private void updateTracking() {
        updateAnalogTracking();
        updateThroughBoreTracking();
    }

    private void updateAnalogTracking() {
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
        return getTrackedTurretAngle() * gearRatio;
    }

    private double getTrackedTurretAngle() {
        if (useThroughBoreEncoder && throughBoreAvailable) {
            return throughBoreTurretAngle;
        }

        return getAnalogTurretAngle();
    }

    private double getAnalogTurretAngle() {
        return getAnalogPrimaryServoRotation() / gearRatio;
    }

    private double getAnalogPrimaryServoRotation() {
        return primaryAnalog == 2 ? totalRotation2 : totalRotation1;
    }

    private DcMotorEx getOptionalThroughBoreEncoder(HardwareMap hw) {
        try {
            return hw.get(DcMotorEx.class, throughBoreEncoderName);
        } catch (Exception ignored) {
            return null;
        }
    }

    private void initializeThroughBoreTracking(boolean allowHandoff) {
        initializeThroughBoreTracking(allowHandoff, false);
    }

    private void initializeThroughBoreTracking(boolean allowHandoff, boolean forceAnalogStart) {
        throughBoreEncoder = getOptionalThroughBoreEncoder(hardwareMap);
        throughBoreAvailable = throughBoreEncoder != null;
        updateAnalogTracking();
        analogStartupTurretAngle = getAnalogTurretAngle();
        throughBoreStartTurretAngle = forceAnalogStart
                ? analogStartupTurretAngle
                : getStartupTurretAngleReference(analogStartupTurretAngle, allowHandoff);
        throughBoreTurretAngle = throughBoreStartTurretAngle;

        if (throughBoreEncoder == null) {
            return;
        }

        if (resetThroughBoreEncoderOnInit) {
            throughBoreEncoder.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        }

        throughBoreStartTicks = throughBoreEncoder.getCurrentPosition();
        throughBoreCurrentTicks = throughBoreStartTicks;
    }

    private double getStartupTurretAngleReference(double analogTurretAngle, boolean allowHandoff) {
        usedHandoffAtInit = false;
        double configuredStartAngle = getConfiguredThroughBoreStartAngle(analogTurretAngle);

        if (!allowHandoff || !useAutoToTeleOpHandoff || !handoffValid) {
            return configuredStartAngle;
        }

        double ageSeconds = (System.currentTimeMillis() - handoffTimeMillis) / 1000.0;
        if (ageSeconds > handoffMaxAgeSeconds) {
            return configuredStartAngle;
        }

        double disagreement = Math.abs(wrap(handoffRelativeAngle - configuredStartAngle));
        if (disagreement > handoffMaxAnalogDisagreementDegrees) {
            return configuredStartAngle;
        }

        usedHandoffAtInit = true;
        return handoffRelativeAngle;
    }

    private double getConfiguredThroughBoreStartAngle(double analogTurretAngle) {
        if (throughBoreStartReferenceMode == THROUGH_BORE_START_FROM_MANUAL_ANGLE) {
            return throughBoreManualStartTurretAngle;
        }

        if (throughBoreStartReferenceMode == THROUGH_BORE_START_FROM_ZERO) {
            return 0.0;
        }

        return analogTurretAngle;
    }

    private void updateThroughBoreTracking() {
        if (!throughBoreAvailable || throughBoreEncoder == null) {
            return;
        }

        throughBoreCurrentTicks = throughBoreEncoder.getCurrentPosition();
        int deltaTicks = getSignedThroughBoreDeltaTicks();

        double encoderRevolutions = deltaTicks / throughBoreTicksPerRevolution;
        double turretRevolutions =
                encoderRevolutions / getThroughBoreEncoderRevolutionsPerTurretRevolution();
        throughBoreTurretAngle = throughBoreStartTurretAngle + turretRevolutions * 360.0;
    }

    private double getThroughBoreDeltaTurretAngle() {
        if (!throughBoreAvailable || throughBoreEncoder == null) {
            return 0;
        }

        int deltaTicks = getSignedThroughBoreDeltaTicks();

        double encoderRevolutions = deltaTicks / throughBoreTicksPerRevolution;
        double turretRevolutions =
                encoderRevolutions / getThroughBoreEncoderRevolutionsPerTurretRevolution();
        return turretRevolutions * 360.0;
    }

    private int getSignedThroughBoreDeltaTicks() {
        if (!throughBoreAvailable || throughBoreEncoder == null) {
            return 0;
        }

        int deltaTicks = throughBoreCurrentTicks - throughBoreStartTicks;
        if (compensateThroughBoreMotorDirection
                && throughBoreEncoder.getDirection() == DcMotorSimple.Direction.REVERSE) {
            deltaTicks = -deltaTicks;
        }

        if (throughBoreEncoderReversed) {
            deltaTicks = -deltaTicks;
        }

        return deltaTicks;
    }

    private double getThroughBoreEncoderRevolutionsPerTurretRevolution() {
        double safeEncoderGearTeeth = Math.max(1e-6, throughBoreEncoderGearTeeth);
        double safeTurretGearTeeth = Math.max(1e-6, throughBoreTurretGearTeeth);
        double gearEncoderRevsPerTurretRev = safeTurretGearTeeth / safeEncoderGearTeeth;

        return Math.max(
                1e-6,
                gearEncoderRevsPerTurretRev * throughBoreEncoderRevolutionsPerTurretRevolution
        );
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

    private double nearestEquivalent(double target, double reference) {
        double best = target;
        double bestDistance = Math.abs(best - reference);

        for (int turns = -1; turns <= 1; turns++) {
            double candidate = target + 360 * turns;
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
        tel.addData("Field Target Movement Limited", fieldTargetMovementLimited);
        tel.addData("Movement Limit Max", "%.2f deg", movementLimitMaxDegrees);
        tel.addData("Movement Limit Base Field", "%.2f deg", movementLimitBaseFieldTarget);
        tel.addData("Movement Limit Requested Field", "%.2f deg", movementLimitRequestedFieldTarget);
        tel.addData("Movement Limit Base Relative", "%.2f deg", movementLimitBaseRelativeTarget);
        tel.addData("Movement Limit Requested Relative", "%.2f deg", movementLimitRequestedRelativeTarget);
        tel.addData("Movement Limit Final Relative", "%.2f deg", movementLimitFinalRelativeTarget);
        tel.addData("Requested Relative Target", requestedRelativeTarget);
        tel.addData("Relative Target", relativeTarget);
        tel.addData("Relative Target Out Of Range", relativeTargetOutOfRange);
        tel.addData("Relative Limits", "%.1f to %.1f deg", minRelativeAngle, maxRelativeAngle);
        tel.addData("Field Error", wrap(fieldTarget - getFieldAngle(robotHeading)));
        tel.addData("Servo Error", targetServoRotation - getPrimaryServoRotation());
        tel.addData("Turret Error", "%.2f deg", getTurretAngleError());
        tel.addData("Allowed Error", "%.2f deg", getAllowedTurretError());
        tel.addData("Active PID", usingSmallErrorPID ? "SMALL" : "MAIN");
        tel.addData("Use Small PID", useSmallErrorPID);
        tel.addData("Small PID Threshold", "%.2f deg", smallErrorThresholdDegrees);
        tel.addData("kS", "%.4f", kS);
        tel.addData("Small PID", "%.5f, %.6f, %.6f", smallP, smallI, smallD);
        tel.addData("Small kS", "%.4f", smallKS);
        tel.addData("Last PID Output", "%.3f", lastPidOutput);
        tel.addData("Last Derivative", "%.2f", lastDerivative);
        tel.addData("Tracking Source", useThroughBoreEncoder && throughBoreAvailable ? "REV Through Bore" : "Analog");
        tel.addData("Use Through Bore Enabled", useThroughBoreEncoder);
        tel.addData("Through Bore Name", throughBoreEncoderName);
        tel.addData("Through Bore Available", throughBoreAvailable);
        tel.addData("Through Bore Ticks", throughBoreCurrentTicks);
        tel.addData("Through Bore Start Ticks", throughBoreStartTicks);
        tel.addData("Analog Turret Angle", "%.2f deg", getAnalogTurretAngle());
        tel.addData("REV Delta Turret", "%.2f deg", getThroughBoreDeltaTurretAngle());
        tel.addData("Fused Turret Angle", "%.2f deg", getTrackedTurretAngle());
        tel.addData("Fused Formula", "%.2f + %.2f", throughBoreStartTurretAngle, getThroughBoreDeltaTurretAngle());
        tel.addData("Fused Minus Analog", "%.2f deg", wrap(getTrackedTurretAngle() - getAnalogTurretAngle()));
        tel.addData("Through Bore Start Mode", throughBoreStartReferenceMode);
        tel.addData("Through Bore Manual Start", "%.2f deg", throughBoreManualStartTurretAngle);
        tel.addData("Through Bore Start Turret", "%.2f deg", throughBoreStartTurretAngle);
        tel.addData("Through Bore Turret", "%.2f deg", throughBoreTurretAngle);
        tel.addData("Analog Startup Turret", "%.2f deg", analogStartupTurretAngle);
        tel.addData("Used Auto Handoff", usedHandoffAtInit);
        tel.addData("Handoff Valid", handoffValid);
        tel.addData("Handoff Relative", "%.2f deg", handoffRelativeAngle);
        tel.addData("Handoff Field", "%.2f deg", handoffFieldAngle);
        tel.addData("Handoff Age", "%.2f s", (System.currentTimeMillis() - handoffTimeMillis) / 1000.0);
        tel.addData("Through Bore Gear Teeth", "%.1f encoder / %.1f turret", throughBoreEncoderGearTeeth, throughBoreTurretGearTeeth);
        tel.addData("Through Bore Revs/Turret Rev", "%.4f", getThroughBoreEncoderRevolutionsPerTurretRevolution());
        tel.addData("Through Bore Motor Direction", throughBoreEncoder == null ? "missing" : throughBoreEncoder.getDirection());
        tel.addData("Compensate Through Bore Direction", compensateThroughBoreMotorDirection);
        tel.addData("Through Bore Reversed", throughBoreEncoderReversed);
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
