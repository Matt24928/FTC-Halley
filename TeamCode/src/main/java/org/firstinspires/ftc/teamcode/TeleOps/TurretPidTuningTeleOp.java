package org.firstinspires.ftc.teamcode.TeleOps;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.SubSystems.Turret;

@Configurable
@TeleOp(name = "Turret PID Tuning", group = "Tuning")
public class TurretPidTuningTeleOp extends OpMode {

    private enum TunedValue {
        P,
        I,
        D,
        MAX_POWER
    }

    public static double p = 0.006;
    public static double i = 0.0;
    public static double d = 0.00005;
    public static double maxPower = 0.25;

    public static double pStep = 0.0005;
    public static double iStep = 0.00001;
    public static double dStep = 0.00001;
    public static double maxPowerStep = 0.01;

    public static double targetNudgeDegrees = 5;
    public static double manualPowerScale = 0.25;

    private Turret turret;
    private TunedValue selectedValue = TunedValue.P;

    private boolean pidArmed = false;
    private double robotHeadingDegrees = 0;

    private boolean lastA;
    private boolean lastB;
    private boolean lastX;
    private boolean lastY;
    private boolean lastBack;
    private boolean lastDpadUp;
    private boolean lastDpadRight;
    private boolean lastDpadDown;
    private boolean lastDpadLeft;
    private boolean lastLeftBumper;
    private boolean lastRightBumper;

    @Override
    public void init() {
        turret = new Turret(hardwareMap);
        applyTunedValues();

        turret.setManualPower(0);
        turret.updateTrackingOnly();
        turret.setFieldTarget(turret.getFieldAngle(robotHeadingDegrees));

        telemetry.addLine("Turret PID Tuning initialized.");
        telemetry.addLine("A/Y: arm hold current | B/Back: disarm");
        telemetry.addLine("Left stick X: manual turret");
        telemetry.addLine("Dpad: targets | LB/RB: nudge target");
        telemetry.addLine("X: select value | LT/RT: decrease/increase");
        telemetry.update();
    }

    @Override
    public void loop() {
        applyTunedValues();

        boolean aPressed = gamepad1.a && !lastA;
        boolean bPressed = gamepad1.b && !lastB;
        boolean xPressed = gamepad1.x && !lastX;
        boolean yPressed = gamepad1.y && !lastY;
        boolean backPressed = gamepad1.back && !lastBack;
        boolean dpadUpPressed = gamepad1.dpad_up && !lastDpadUp;
        boolean dpadRightPressed = gamepad1.dpad_right && !lastDpadRight;
        boolean dpadDownPressed = gamepad1.dpad_down && !lastDpadDown;
        boolean dpadLeftPressed = gamepad1.dpad_left && !lastDpadLeft;
        boolean leftBumperPressed = gamepad1.left_bumper && !lastLeftBumper;
        boolean rightBumperPressed = gamepad1.right_bumper && !lastRightBumper;

        if (xPressed) {
            cycleSelectedValue();
        }

        updateSelectedValue();
        updateFakeRobotHeading();

        if (aPressed || yPressed) {
            armPidAtCurrentAngle();
        }

        if (bPressed || backPressed) {
            disarmPid();
        }

        if (pidArmed) {
            if (dpadUpPressed) {
                turret.setFieldTarget(0);
            } else if (dpadRightPressed) {
                turret.setFieldTarget(90);
            } else if (dpadDownPressed) {
                turret.setFieldTarget(180);
            } else if (dpadLeftPressed) {
                turret.setFieldTarget(270);
            }

            if (leftBumperPressed) {
                turret.setFieldTarget(turret.getFieldTarget() - targetNudgeDegrees);
            }

            if (rightBumperPressed) {
                turret.setFieldTarget(turret.getFieldTarget() + targetNudgeDegrees);
            }
        }

        double manualPower = applyDeadband(gamepad1.left_stick_x, 0.05) * manualPowerScale;

        if (Math.abs(manualPower) > 0.0) {
            pidArmed = false;
            turret.setManualPower(manualPower);
            turret.updateTrackingOnly();
        } else if (pidArmed) {
            turret.update(robotHeadingDegrees);
        } else {
            turret.setManualPower(0);
            turret.updateTrackingOnly();
        }

        sendTelemetry(manualPower);
        saveButtonStates();
    }

    private void applyTunedValues() {
        turret.p = p;
        turret.i = i;
        turret.d = d;
        turret.maxPower = maxPower;
    }

    private void armPidAtCurrentAngle() {
        turret.updateTrackingOnly();
        turret.stopManual();
        turret.setFieldTarget(turret.getFieldAngle(robotHeadingDegrees));
        pidArmed = true;
    }

    private void disarmPid() {
        pidArmed = false;
        turret.setManualPower(0);
    }

    private void cycleSelectedValue() {
        TunedValue[] values = TunedValue.values();
        int nextIndex = (selectedValue.ordinal() + 1) % values.length;
        selectedValue = values[nextIndex];
    }

    private void updateSelectedValue() {
        double change = applyDeadband(gamepad1.right_trigger - gamepad1.left_trigger, 0.05);
        if (change == 0) {
            return;
        }

        switch (selectedValue) {
            case P:
                p = Math.max(0, p + change * pStep);
                break;
            case I:
                i = Math.max(0, i + change * iStep);
                break;
            case D:
                d = Math.max(0, d + change * dStep);
                break;
            case MAX_POWER:
                maxPower = clip(maxPower + change * maxPowerStep, 0.03, 1.0);
                break;
        }
    }

    private void updateFakeRobotHeading() {
        if (!gamepad1.right_stick_button) {
            return;
        }

        double headingChange = applyDeadband(gamepad1.right_stick_x, 0.05);
        robotHeadingDegrees = normalizeDegrees(robotHeadingDegrees + headingChange * 2.0);
    }

    private void sendTelemetry(double manualPower) {
        telemetry.addLine("==== TURRET PID TUNING ====");
        telemetry.addData("Mode", pidArmed ? "PID armed" : "Manual/disarmed");
        telemetry.addData("Selected", selectedValue);
        telemetry.addData("P", "%.6f", p);
        telemetry.addData("I", "%.6f", i);
        telemetry.addData("D", "%.6f", d);
        telemetry.addData("Max Power", "%.3f", maxPower);
        telemetry.addData("Manual Power", "%.3f", manualPower);
        telemetry.addData("At Target", turret.atTarget());
        telemetry.addData("Fake Robot Heading", "%.1f deg", robotHeadingDegrees);
        telemetry.addLine("A/Y: arm hold current | B/Back: disarm | X: select");
        telemetry.addLine("LT/RT: tune selected | Dpad: target | LB/RB: nudge");
        telemetry.addLine("Hold RS + RS X: fake heading");
        turret.telemetry(telemetry, robotHeadingDegrees);
        telemetry.update();
    }

    private double applyDeadband(double value, double deadband) {
        if (Math.abs(value) < deadband) {
            return 0;
        }
        return value;
    }

    private double clip(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    private double normalizeDegrees(double angle) {
        angle %= 360.0;
        if (angle < 0) {
            angle += 360.0;
        }
        return angle;
    }

    private void saveButtonStates() {
        lastA = gamepad1.a;
        lastB = gamepad1.b;
        lastX = gamepad1.x;
        lastY = gamepad1.y;
        lastBack = gamepad1.back;
        lastDpadUp = gamepad1.dpad_up;
        lastDpadRight = gamepad1.dpad_right;
        lastDpadDown = gamepad1.dpad_down;
        lastDpadLeft = gamepad1.dpad_left;
        lastLeftBumper = gamepad1.left_bumper;
        lastRightBumper = gamepad1.right_bumper;
    }
}
