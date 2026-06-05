package org.firstinspires.ftc.teamcode.TeleOps;

import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.RunCommand;
import com.arcrobotics.ftclib.command.button.GamepadButton;
import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.SubSystems.Turret;

@TeleOp(name = "Turret Command Test", group = "Test")
public class TurretCommandTestTeleOp extends CommandOpMode {
    private Turret turret;
    private GamepadEx driver;

    private double testRobotHeading = 0;
    private boolean manualActive = false;
    private boolean rtpArmed = false;
    private final double axonDifferenceWarning = 20.0;

    @Override
    public void initialize() {
        reset();
        enable();

        turret = new Turret(hardwareMap);
        driver = new GamepadEx(gamepad1);
        turret.setManualPower(0);
        turret.setFieldTarget(turret.getFieldAngle(testRobotHeading));
        register(turret);

        new GamepadButton(driver, GamepadKeys.Button.A).whenPressed(this::armRtp);
        new GamepadButton(driver, GamepadKeys.Button.BACK).whenPressed(this::disarmRtp);
        new GamepadButton(driver, GamepadKeys.Button.DPAD_UP).whenPressed(() -> setTargetIfArmed(0));
        new GamepadButton(driver, GamepadKeys.Button.DPAD_RIGHT).whenPressed(() -> setTargetIfArmed(90));
        new GamepadButton(driver, GamepadKeys.Button.DPAD_DOWN).whenPressed(() -> setTargetIfArmed(180));
        new GamepadButton(driver, GamepadKeys.Button.DPAD_LEFT).whenPressed(() -> setTargetIfArmed(270));
        new GamepadButton(driver, GamepadKeys.Button.LEFT_BUMPER)
                .whenPressed(() -> nudgeTargetIfArmed(-5));
        new GamepadButton(driver, GamepadKeys.Button.RIGHT_BUMPER)
                .whenPressed(() -> nudgeTargetIfArmed(5));
        new GamepadButton(driver, GamepadKeys.Button.Y).whenPressed(() -> testRobotHeading = 0);

        schedule(new RunCommand(this::runTurretTest, turret));

        telemetry.addLine("Turret Command Test initialized.");
        telemetry.addLine("Starts DISARMED: servo1/servo2 are held at power 0.");
        telemetry.addLine("Press A to arm RTP only after Axon angles look sane.");
        telemetry.addLine("Left stick X: manual turret power.");
        telemetry.addLine("When armed, dpad: 0/90/180/270 deg. Bumpers: +/- 5 deg.");
        telemetry.addLine("Hold right stick button + right stick X: fake robot heading. Y: reset heading.");
        telemetry.update();
    }

    private void runTurretTest() {
        double manualPower = applyDeadband(gamepad1.left_stick_x, 0.05) * 0.35;

        updateTestHeading();
        handleMaxPower();

        if (Math.abs(manualPower) > 0.0) {
            manualActive = true;
            rtpArmed = false;
            turret.setManualPower(manualPower);
            turret.updateTrackingOnly();
        } else {
            if (manualActive) {
                manualActive = false;
                armRtp();
            }

            if (rtpArmed) {
                turret.update(testRobotHeading);
            } else {
                turret.setManualPower(0);
                turret.updateTrackingOnly();
            }
        }

        telemetry.addLine("==== TURRET COMMAND TEST ====");
        telemetry.addData("Mode", manualActive ? "Manual" : (rtpArmed ? "RTP Armed" : "Disarmed"));
        telemetry.addData("Left Stick X", "%.2f", gamepad1.left_stick_x);
        telemetry.addData("Manual Power", "%.2f", manualPower);
        telemetry.addData("At Target", turret.atTarget());
        telemetry.addData("Max Power", "%.2f", turret.maxPower);
        telemetry.addData("Test Robot Heading", "%.1f deg", testRobotHeading);
        telemetry.addData("Axon Difference Warning", "%.1f deg", axonDifferenceWarning);
        telemetry.addData(
                "Axon Difference High",
                Math.abs(turret.getAxonTurretAngleDifference()) > axonDifferenceWarning
        );
        telemetry.addLine("A: arm RTP | Back: disarm/hold neutral");
        telemetry.addLine("When armed, dpad up/right/down/left: 0/90/180/270 target");
        telemetry.addLine("When armed, LB/RB: target -/+ 5 deg | LT/RT: maxPower -/+");
        telemetry.addLine("Hold RS + move RS X: edit heading | Y: reset heading");
        turret.telemetry(telemetry, testRobotHeading);
        telemetry.update();
    }

    private void armRtp() {
        turret.updateTrackingOnly();
        turret.stopManual();
        turret.setFieldTarget(turret.getFieldAngle(testRobotHeading));
        rtpArmed = true;
        manualActive = false;
    }

    private void disarmRtp() {
        rtpArmed = false;
        manualActive = false;
        turret.setManualPower(0);
    }

    private void setTargetIfArmed(double target) {
        if (rtpArmed) {
            turret.setFieldTarget(target);
        }
    }

    private void nudgeTargetIfArmed(double delta) {
        if (rtpArmed) {
            turret.setFieldTarget(turret.getFieldTarget() + delta);
        }
    }

    private void updateTestHeading() {
        if (!gamepad1.right_stick_button) {
            return;
        }

        double headingPower = applyDeadband(gamepad1.right_stick_x, 0.05);
        testRobotHeading = normalize(testRobotHeading + headingPower * 2.0);
    }

    private void handleMaxPower() {
        double change = gamepad1.right_trigger - gamepad1.left_trigger;
        if (Math.abs(change) > 0.05) {
            turret.maxPower = clip(turret.maxPower + change * 0.005, 0.05, 0.60);
        }
    }

    private double applyDeadband(double value, double deadband) {
        if (Math.abs(value) < deadband) {
            return 0.0;
        }
        return value;
    }

    private double clip(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    private double normalize(double angle) {
        angle %= 360;
        if (angle < 0) {
            angle += 360;
        }
        return angle;
    }
}
