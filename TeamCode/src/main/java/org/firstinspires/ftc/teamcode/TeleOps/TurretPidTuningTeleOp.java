package org.firstinspires.ftc.teamcode.TeleOps;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.SubSystems.Turret;
@TeleOp(name = "Turret PID Tuning", group = "Tuning")
public class TurretPidTuningTeleOp extends OpMode {

    private Turret turret;

    private double targetAngle = 0.0;
    private double robotHeading = 0.0;
    private boolean pidEnabled = false;
    private double stepStartTime = 0.0;
    private double peakAbsFieldError = 0.0;
    private double timeToTolerance = -1.0;

    private static final double TARGET_STEP_DEGREES = 15.0;
    private static final double FINE_TARGET_STEP_DEGREES = 1.0;
    private static final double P_STEP = 0.001;
    private static final double I_STEP = 0.00001;
    private static final double D_STEP = 0.00001;
    private static final double KS_STEP = 0.005;
    private static final double SMALL_P_STEP = 0.001;
    private static final double SMALL_I_STEP = 0.00001;
    private static final double SMALL_D_STEP = 0.00001;
    private static final double SMALL_KS_STEP = 0.005;
    private static final double SMALL_THRESHOLD_STEP = 0.25;
    private static final double TOLERANCE_STEP = 0.1;
    private static final double MANUAL_POWER = 0.35;

    private boolean lastDpadLeft;
    private boolean lastDpadRight;
    private boolean lastDpadUp;
    private boolean lastDpadDown;
    private boolean lastA;
    private boolean lastB;
    private boolean lastX;
    private boolean lastY;
    private boolean lastLeftBumper;
    private boolean lastRightBumper;
    private boolean lastLeftStickButton;
    private boolean lastRightStickButton;
    private boolean lastBack;
    private boolean lastStart;
    private boolean lastGamepad2DpadUp;
    private boolean lastGamepad2DpadDown;
    private boolean lastGamepad2A;
    private boolean lastGamepad2B;
    private boolean lastGamepad2X;
    private boolean lastGamepad2Y;
    private boolean lastGamepad2LeftBumper;
    private boolean lastGamepad2RightBumper;
    private boolean lastGamepad2LeftStickButton;
    private boolean lastGamepad2RightStickButton;
    private boolean lastGamepad2DpadLeft;
    private boolean lastGamepad2DpadRight;

    @Override
    public void init() {
        Turret.clearHandoff();
        turret = new Turret(hardwareMap);

        turret.p = 0.002;
        turret.i = 0.0;
        turret.d = 0.00006;
        turret.kS = 0.03;
        turret.smallP = 0.006;
        turret.smallI = 0.0;
        turret.smallD = 0.00004;
        turret.smallKS = 0.015;
        turret.maxPower = 0.9;
        Turret.tolerance = 0.5;
        Turret.useSmallErrorPID = false;
        Turret.smallErrorThresholdDegrees = 4.0;
        targetAngle = turret.getFieldAngle(robotHeading);
        resetStepMetrics();
        pidEnabled = false;

        telemetry.addLine("Turret PID Tuning ready");
        telemetry.update();
    }

    @Override
    public void loop() {
        handleTargetControls();
        handlePidControls();
        handleSmallPidControls();

        double manual = gamepad1.left_stick_x;
        if (Math.abs(manual) > 0.12) {
            pidEnabled = false;
            turret.setManualPower(manual * MANUAL_POWER);
            targetAngle = turret.getFieldAngle(robotHeading);
            resetStepMetrics();
        } else if (pidEnabled) {
            turret.setFieldTarget(targetAngle);
            turret.update(robotHeading);
        } else {
            turret.updateTrackingOnly();
            turret.stopManual();
            targetAngle = turret.getFieldAngle(robotHeading);
            resetStepMetrics();
        }

        updateStepMetrics();
        sendTelemetry();
        saveButtons();
    }

    @Override
    public void stop() {
        if (turret != null) {
            turret.stopManual();
        }
    }

    private void handleTargetControls() {
        if (pressed(gamepad1.dpad_left, lastDpadLeft)) {
            commandTarget(targetAngle - getTargetStep());
        }

        if (pressed(gamepad1.dpad_right, lastDpadRight)) {
            commandTarget(targetAngle + getTargetStep());
        }

        if (pressed(gamepad1.dpad_up, lastDpadUp)) {
            commandTarget(0.0);
        }

        if (pressed(gamepad1.dpad_down, lastDpadDown)) {
            commandTarget(90.0);
        }

        if (pressed(gamepad1.start, lastStart)) {
            targetAngle = turret.getFieldAngle(robotHeading);
            pidEnabled = false;
            resetStepMetrics();
        }

        targetAngle = normalize(targetAngle);
    }

    private void handlePidControls() {
        if (pressed(gamepad1.a, lastA)) {
            turret.p = Math.max(0.0, turret.p - P_STEP);
        }

        if (pressed(gamepad1.b, lastB)) {
            turret.p += P_STEP;
        }

        if (pressed(gamepad1.x, lastX)) {
            turret.d = Math.max(0.0, turret.d - D_STEP);
        }

        if (pressed(gamepad1.y, lastY)) {
            turret.d += D_STEP;
        }

        if (pressed(gamepad1.left_bumper, lastLeftBumper)) {
            Turret.clearHandoff();
            targetAngle = turret.getFieldAngle(robotHeading);
            pidEnabled = false;
        }

        if (pressed(gamepad1.right_bumper, lastRightBumper)) {
            turret.resyncThroughBoreFromAnalog();
            targetAngle = turret.getFieldAngle(robotHeading);
            pidEnabled = false;
        }

        if (pressed(gamepad1.left_stick_button, lastLeftStickButton)) {
            turret.i = Math.max(0.0, turret.i - I_STEP);
        }

        if (pressed(gamepad1.right_stick_button, lastRightStickButton)) {
            turret.i += I_STEP;
        }

        if (pressed(gamepad1.back, lastBack)) {
            Turret.useSmallErrorPID = !Turret.useSmallErrorPID;
        }

        boolean targetDpadHeld =
                gamepad1.dpad_left || gamepad1.dpad_right || gamepad1.dpad_up || gamepad1.dpad_down;

        if (!targetDpadHeld && gamepad1.left_trigger > 0.5) {
            turret.maxPower = Math.max(0.1, turret.maxPower - 0.005);
        }

        if (!targetDpadHeld && gamepad1.right_trigger > 0.5) {
            turret.maxPower = Math.min(1.0, turret.maxPower + 0.005);
        }
    }

    private void handleSmallPidControls() {
        if (pressed(gamepad2.a, lastGamepad2A)) {
            turret.smallP = Math.max(0.0, turret.smallP - SMALL_P_STEP);
        }

        if (pressed(gamepad2.b, lastGamepad2B)) {
            turret.smallP += SMALL_P_STEP;
        }

        if (pressed(gamepad2.x, lastGamepad2X)) {
            turret.smallD = Math.max(0.0, turret.smallD - SMALL_D_STEP);
        }

        if (pressed(gamepad2.y, lastGamepad2Y)) {
            turret.smallD += SMALL_D_STEP;
        }

        if (pressed(gamepad2.left_stick_button, lastGamepad2LeftStickButton)) {
            turret.smallI = Math.max(0.0, turret.smallI - SMALL_I_STEP);
        }

        if (pressed(gamepad2.right_stick_button, lastGamepad2RightStickButton)) {
            turret.smallI += SMALL_I_STEP;
        }

        if (pressed(gamepad2.dpad_down, lastGamepad2DpadDown)) {
            Turret.smallErrorThresholdDegrees = Math.max(
                    0.25,
                    Turret.smallErrorThresholdDegrees - SMALL_THRESHOLD_STEP
            );
        }

        if (pressed(gamepad2.dpad_up, lastGamepad2DpadUp)) {
            Turret.smallErrorThresholdDegrees += SMALL_THRESHOLD_STEP;
        }

        if (pressed(gamepad2.dpad_left, lastGamepad2DpadLeft)) {
            turret.smallKS = Math.max(0.0, turret.smallKS - SMALL_KS_STEP);
        }

        if (pressed(gamepad2.dpad_right, lastGamepad2DpadRight)) {
            turret.smallKS += SMALL_KS_STEP;
        }

        if (gamepad2.left_trigger > 0.5) {
            turret.kS = Math.max(0.0, turret.kS - KS_STEP);
        }

        if (gamepad2.right_trigger > 0.5) {
            turret.kS += KS_STEP;
        }

        if (pressed(gamepad2.left_bumper, lastGamepad2LeftBumper)) {
            Turret.tolerance = Math.max(0.05, Turret.tolerance - TOLERANCE_STEP);
        }

        if (pressed(gamepad2.right_bumper, lastGamepad2RightBumper)) {
            Turret.tolerance += TOLERANCE_STEP;
        }
    }

    private double getTargetStep() {
        return gamepad1.left_trigger > 0.5 ? FINE_TARGET_STEP_DEGREES : TARGET_STEP_DEGREES;
    }

    private void commandTarget(double newTargetAngle) {
        targetAngle = normalize(newTargetAngle);
        pidEnabled = true;
        resetStepMetrics();
    }

    private void resetStepMetrics() {
        stepStartTime = getRuntime();
        peakAbsFieldError = Math.abs(
                turret == null ? 0.0 : wrap(targetAngle - turret.getFieldAngle(robotHeading))
        );
        timeToTolerance = -1.0;
    }

    private void updateStepMetrics() {
        if (!pidEnabled) {
            return;
        }

        double absFieldError = Math.abs(turret.getFieldError(robotHeading));
        peakAbsFieldError = Math.max(peakAbsFieldError, absFieldError);

        if (timeToTolerance < 0.0 && absFieldError <= Turret.tolerance) {
            timeToTolerance = getRuntime() - stepStartTime;
        }
    }

    private void sendTelemetry() {
        telemetry.addLine("==== CONTROLS ====");
        telemetry.addLine("Dpad L/R: target -/+ 15 deg; hold LT for -/+ 1 deg");
        telemetry.addLine("Dpad Up: 0 deg, Dpad Down: 90 deg");
        telemetry.addLine("LB: clear handoff, RB: resync REV from analog");
        telemetry.addLine("A/B: P -/+, X/Y: D -/+");
        telemetry.addLine("Back: toggle small-error PID, Start: disable PID");
        telemetry.addLine("Stick buttons: I -/+");
        telemetry.addLine("Triggers: max power -/+");
        telemetry.addLine("Left stick X: manual jog");
        telemetry.addLine("Gamepad2 A/B: small P -/+; X/Y: small D -/+");
        telemetry.addLine("Gamepad2 stick buttons: small I -/+");
        telemetry.addLine("Gamepad2 dpad up/down: small-error threshold +/-");
        telemetry.addLine("Gamepad2 dpad left/right: small kS -/+");
        telemetry.addLine("Gamepad2 triggers: kS -/+");
        telemetry.addLine("Gamepad2 bumpers: tolerance -/+");
        telemetry.addLine("PID starts disabled; press Dpad to command a target");

        telemetry.addLine("==== TUNING ====");
        telemetry.addData("PID Enabled", pidEnabled);
        telemetry.addData("Target Field Angle", "%.2f", targetAngle);
        telemetry.addData("Current Field Angle", "%.2f", turret.getFieldAngle(robotHeading));
        telemetry.addData("Robot Heading Used", "%.2f", robotHeading);
        telemetry.addData("Field Error", "%.2f", turret.getFieldError(robotHeading));
        telemetry.addData("Turret Angle Error", "%.2f", turret.getTurretAngleError());
        telemetry.addData("Servo Error", "%.2f", turret.getServoError());
        telemetry.addData("Allowed Error", "%.2f deg", turret.getAllowedTurretError());
        telemetry.addData("Power", "%.3f", turret.getPower());
        telemetry.addData("Last PID Output", "%.3f", turret.getLastPidOutput());
        telemetry.addData("Active PID", turret.isUsingSmallErrorPID() ? "SMALL" : "MAIN");
        telemetry.addData("P", "%.5f", turret.p);
        telemetry.addData("I", "%.6f", turret.i);
        telemetry.addData("D", "%.6f", turret.d);
        telemetry.addData("kS", "%.4f", turret.kS);
        telemetry.addData("Small PID Enabled", Turret.useSmallErrorPID);
        telemetry.addData("Small Threshold", "%.2f", Turret.smallErrorThresholdDegrees);
        telemetry.addData("Small P", "%.5f", turret.smallP);
        telemetry.addData("Small I", "%.6f", turret.smallI);
        telemetry.addData("Small D", "%.6f", turret.smallD);
        telemetry.addData("Small kS", "%.4f", turret.smallKS);
        telemetry.addData("Tolerance", "%.2f", Turret.tolerance);
        telemetry.addData("Max Power", "%.2f", turret.maxPower);
        telemetry.addData("At Target", turret.atTarget());
        telemetry.addLine("==== STEP RESPONSE ====");
        telemetry.addData("Step Time", "%.2f s", getRuntime() - stepStartTime);
        telemetry.addData("Peak Abs Field Error", "%.2f deg", peakAbsFieldError);
        telemetry.addData(
                "Time To Tolerance",
                timeToTolerance < 0.0 ? "not yet" : String.format("%.2f s", timeToTolerance)
        );

        turret.telemetry(telemetry, robotHeading);
        telemetry.update();
    }

    private boolean pressed(boolean current, boolean previous) {
        return current && !previous;
    }

    private void saveButtons() {
        lastDpadLeft = gamepad1.dpad_left;
        lastDpadRight = gamepad1.dpad_right;
        lastDpadUp = gamepad1.dpad_up;
        lastDpadDown = gamepad1.dpad_down;
        lastA = gamepad1.a;
        lastB = gamepad1.b;
        lastX = gamepad1.x;
        lastY = gamepad1.y;
        lastLeftBumper = gamepad1.left_bumper;
        lastRightBumper = gamepad1.right_bumper;
        lastLeftStickButton = gamepad1.left_stick_button;
        lastRightStickButton = gamepad1.right_stick_button;
        lastBack = gamepad1.back;
        lastStart = gamepad1.start;
        lastGamepad2DpadUp = gamepad2.dpad_up;
        lastGamepad2DpadDown = gamepad2.dpad_down;
        lastGamepad2DpadLeft = gamepad2.dpad_left;
        lastGamepad2DpadRight = gamepad2.dpad_right;
        lastGamepad2A = gamepad2.a;
        lastGamepad2B = gamepad2.b;
        lastGamepad2X = gamepad2.x;
        lastGamepad2Y = gamepad2.y;
        lastGamepad2LeftBumper = gamepad2.left_bumper;
        lastGamepad2RightBumper = gamepad2.right_bumper;
        lastGamepad2LeftStickButton = gamepad2.left_stick_button;
        lastGamepad2RightStickButton = gamepad2.right_stick_button;
    }

    private double normalize(double angle) {
        angle %= 360.0;
        if (angle < 0.0) {
            angle += 360.0;
        }
        return angle;
    }

    private double wrap(double angle) {
        while (angle > 180.0) {
            angle -= 360.0;
        }

        while (angle < -180.0) {
            angle += 360.0;
        }

        return angle;
    }
}
