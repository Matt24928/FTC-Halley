package org.firstinspires.ftc.teamcode.TeleOps;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.SubSystems.Turret;
@Configurable
@TeleOp(name = "Turret PID Tuning", group = "Tuning")
public class TurretPidTuningTeleOp extends OpMode {

    private Turret turret;

    private double targetAngle = 0.0;
    private double robotHeading = 0.0;
    private boolean pidEnabled = false;

    private static final double TARGET_STEP_DEGREES = 15.0;
    private static final double P_STEP = 0.001;
    private static final double I_STEP = 0.00001;
    private static final double D_STEP = 0.00001;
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

    @Override
    public void init() {
        Turret.clearHandoff();
        turret = new Turret(hardwareMap);

        turret.p = 0.005;
        turret.i = 0.0;
        turret.d = 0.0;
        turret.maxPower = 0.9;
        Turret.tolerance = 0.5;
        targetAngle = turret.getFieldAngle(robotHeading);
        pidEnabled = false;

        telemetry.addLine("Turret PID Tuning ready");
        telemetry.update();
    }

    @Override
    public void loop() {
        handleTargetControls();
        handlePidControls();

        double manual = gamepad1.left_stick_x;
        if (Math.abs(manual) > 0.12) {
            pidEnabled = false;
            turret.setManualPower(manual * MANUAL_POWER);
            targetAngle = turret.getFieldAngle(robotHeading);
        } else if (pidEnabled) {
            turret.setFieldTarget(targetAngle);
            turret.update(robotHeading);
        } else {
            turret.updateTrackingOnly();
            turret.stopManual();
            targetAngle = turret.getFieldAngle(robotHeading);
        }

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
            targetAngle -= TARGET_STEP_DEGREES;
            pidEnabled = true;
        }

        if (pressed(gamepad1.dpad_right, lastDpadRight)) {
            targetAngle += TARGET_STEP_DEGREES;
            pidEnabled = true;
        }

        if (pressed(gamepad1.dpad_up, lastDpadUp)) {
            targetAngle = 0.0;
            pidEnabled = true;
        }

        if (pressed(gamepad1.dpad_down, lastDpadDown)) {
            targetAngle = 90.0;
            pidEnabled = true;
        }

        if (pressed(gamepad1.start, lastStart)) {
            targetAngle = turret.getFieldAngle(robotHeading);
            pidEnabled = false;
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

        if (gamepad1.left_trigger > 0.5) {
            turret.maxPower = Math.max(0.1, turret.maxPower - 0.005);
        }

        if (gamepad1.right_trigger > 0.5) {
            turret.maxPower = Math.min(1.0, turret.maxPower + 0.005);
        }
    }

    private void sendTelemetry() {
        telemetry.addLine("==== CONTROLS ====");
        telemetry.addLine("Dpad L/R: target -/+ 15 deg");
        telemetry.addLine("Dpad Up: 0 deg, Dpad Down: 90 deg");
        telemetry.addLine("LB: clear handoff, RB: resync REV from analog");
        telemetry.addLine("A/B: P -/+, X/Y: D -/+");
        telemetry.addLine("Start: disable PID");
        telemetry.addLine("Stick buttons: I -/+");
        telemetry.addLine("Triggers: max power -/+");
        telemetry.addLine("Left stick X: manual jog");
        telemetry.addLine("PID starts disabled; press Dpad to command a target");

        telemetry.addLine("==== TUNING ====");
        telemetry.addData("PID Enabled", pidEnabled);
        telemetry.addData("Target Field Angle", "%.2f", targetAngle);
        telemetry.addData("Robot Heading Used", "%.2f", robotHeading);
        telemetry.addData("P", "%.5f", turret.p);
        telemetry.addData("I", "%.6f", turret.i);
        telemetry.addData("D", "%.6f", turret.d);
        telemetry.addData("Tolerance", "%.2f", Turret.tolerance);
        telemetry.addData("Max Power", "%.2f", turret.maxPower);
        telemetry.addData("At Target", turret.atTarget());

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
    }

    private double normalize(double angle) {
        angle %= 360.0;
        if (angle < 0.0) {
            angle += 360.0;
        }
        return angle;
    }
}
