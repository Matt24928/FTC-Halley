package org.firstinspires.ftc.teamcode.TeleOps;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.SubSystems.Intake;
import org.firstinspires.ftc.teamcode.SubSystems.Outtake;
import org.firstinspires.ftc.teamcode.SubSystems.OuttakeConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Configurable
@TeleOp(name = "Shooter Calibration TeleOp", group = "Calibration")
public class ShooterCalibrationTeleOp extends OpMode {

    public static String SHOOTER_LEFT_NAME = "motorS";
    public static String SHOOTER_RIGHT_NAME = "motorD";
    public static String HOOD_SERVO_NAME = "angler";
    public static String FEEDER_SERVO_NAME = "clapita";

    public static double motorTicksPerRev = 28.0;
    public static double minTargetRPM = 0;
    public static double maxTargetRPM = 6000;
    public static double rpmTolerance = 75;

    public static double targetRPM = 3000;
    public static double rpmSmallStep = 50;
    public static double rpmLargeStep = 250;

    public static double hoodServoPosition = 0.5;
    public static double hoodServoSmallStep = 0.01;

    public static double shooterExitHeightInches = 13;
    public static double landingHeightInches = 0;
    public static double measuredDistanceInches = 120;
    public static double distanceSmallStep = 1;
    public static double distanceLargeStep = 6;

    public static double gravityInchesPerSecondSquared = OuttakeConstants.GRAVITY_INCHES_PER_SECOND_SQUARED;

    public static double feederRestPosition = 0.55;
    public static double feederFirePosition = 1;
    public static double feederPulseSeconds = 0.20;
    public static double triggerThreshold = 0.2;

    private DcMotorEx shooterLeft;
    private DcMotorEx shooterRight;
    private Servo hoodServo;
    private Servo feederServo;
    private Intake intake;
    private boolean feederServoFound = false;

    private boolean shooterEnabled = false;
    private boolean showRecordSection = false;
    private boolean feederPulseActive = false;

    private final ElapsedTime feederTimer = new ElapsedTime();

    private boolean lastDpadUp;
    private boolean lastDpadDown;
    private boolean lastDpadRight;
    private boolean lastDpadLeft;
    private boolean lastRightBumper;
    private boolean lastLeftBumper;
    private boolean lastA;
    private boolean lastB;
    private boolean lastX;
    private boolean lastY;
    private boolean lastStart;
    private boolean lastBack;
    Follower follower;
    private Pose startingPose = new Pose(19.2, 114.7, Math.toRadians(180));

    @Override
    public void init() {
        shooterLeft = hardwareMap.get(DcMotorEx.class, SHOOTER_LEFT_NAME);
        shooterRight = hardwareMap.get(DcMotorEx.class, SHOOTER_RIGHT_NAME);
        hoodServo = hardwareMap.get(Servo.class, HOOD_SERVO_NAME);
        feederServo = tryGetServo(hardwareMap, FEEDER_SERVO_NAME);
        feederServo.setDirection(Servo.Direction.REVERSE);
        intake = new Intake(hardwareMap);
        feederServoFound = feederServo != null;

        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(startingPose == null ? new Pose() : startingPose);
        follower.update();
        follower.startTeleopDrive(true);

        shooterLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        shooterRight.setDirection(DcMotorSimple.Direction.FORWARD);

        shooterLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        stopShooter();
        hoodServo.setPosition(clampHoodServoPosition(hoodServoPosition));
        if (feederServoFound) {
            feederServo.setPosition(feederRestPosition);
        }
    }
    public double distance;

    @Override
    public void loop() {
        follower.update();
        updateControls();
        updateIntakeAndClapitaControls();
        updateShooterAndServos();
        sendTelemetry();
        saveButtonStates();
        distance = GetDistance(follower);
    }

    private Servo tryGetServo(HardwareMap hardwareMap, String name) {
        try {
            return hardwareMap.get(Servo.class, name);
        } catch (Exception ignored) {
            return null;
        }
    }

    private void updateControls() {
        boolean dpadUpPressed = gamepad1.dpad_up && !lastDpadUp;
        boolean dpadDownPressed = gamepad1.dpad_down && !lastDpadDown;
        boolean dpadRightPressed = gamepad1.dpad_right && !lastDpadRight;
        boolean dpadLeftPressed = gamepad1.dpad_left && !lastDpadLeft;
        boolean rightBumperPressed = gamepad1.right_bumper && !lastRightBumper;
        boolean leftBumperPressed = gamepad1.left_bumper && !lastLeftBumper;
        boolean aPressed = gamepad1.a && !lastA;
        boolean bPressed = gamepad1.b && !lastB;
        boolean xPressed = gamepad1.x && !lastX;
        boolean yPressed = gamepad1.y && !lastY;
        boolean startPressed = gamepad1.start && !lastStart;
        boolean backPressed = gamepad1.back && !lastBack;

        if (dpadUpPressed) {
            targetRPM += rpmSmallStep;
        }
        if (dpadDownPressed) {
            targetRPM -= rpmSmallStep;
        }
        if (dpadRightPressed) {
            targetRPM += rpmLargeStep;
        }
        if (dpadLeftPressed) {
            targetRPM -= rpmLargeStep;
        }

        if (rightBumperPressed) {
            hoodServoPosition += hoodServoSmallStep;
        }
        if (leftBumperPressed) {
            hoodServoPosition -= hoodServoSmallStep;
        }

        if (xPressed && isShooterReady()) {
            startFeederPulse();
        }

        if (aPressed) {
            shooterEnabled = !shooterEnabled;
            if (!shooterEnabled) {
                stopShooter();
            }
        }

        if (bPressed) {
            shooterEnabled = false;
            stopShooter();
        }

        if (yPressed) {
            showRecordSection = !showRecordSection;
        }

        if (startPressed) {
            measuredDistanceInches += distanceLargeStep;
        }
        if (backPressed) {
            measuredDistanceInches -= distanceLargeStep;
        }
        if (gamepad1.right_stick_y < -0.5) {
            measuredDistanceInches += distanceSmallStep;
        }
        if (gamepad1.right_stick_y > 0.5) {
            measuredDistanceInches -= distanceSmallStep;
        }

        targetRPM = clamp(targetRPM, minTargetRPM, maxTargetRPM);
        hoodServoPosition = clampHoodServoPosition(hoodServoPosition);
        measuredDistanceInches = Math.max(0, measuredDistanceInches);
    }

    private void updateIntakeAndClapitaControls() {
        if (gamepad1.right_trigger > triggerThreshold) {
            intake.Eat();
        } else {
            intake.Stop();
        }

        if (feederServoFound && gamepad1.left_trigger > triggerThreshold) {
            feederServo.setPosition(feederFirePosition);
        } else if (feederServoFound && !feederPulseActive) {
            feederServo.setPosition(feederRestPosition);
        }
    }

    private void updateShooterAndServos() {
        hoodServo.setPosition(hoodServoPosition);

        if (shooterEnabled) {
            double targetTicksPerSecond = rpmToTicksPerSecond(targetRPM, motorTicksPerRev);
            shooterLeft.setVelocity(targetTicksPerSecond);
            shooterRight.setVelocity(targetTicksPerSecond);
        }

        if (feederPulseActive && feederTimer.seconds() >= feederPulseSeconds) {
            feederPulseActive = false;
            if (feederServoFound && gamepad1.left_trigger <= triggerThreshold) {
                feederServo.setPosition(feederRestPosition);
            }
        }
    }

    private void startFeederPulse() {
        if (!feederServoFound) {
            return;
        }

        feederServo.setPosition(feederFirePosition);
        feederTimer.reset();
        feederPulseActive = true;
    }

    private void stopShooter() {
        shooterLeft.setVelocity(0);
        shooterRight.setVelocity(0);
        shooterLeft.setPower(0);
        shooterRight.setPower(0);
    }

    private boolean isShooterReady() {
        return shooterEnabled && Math.abs(getActualRPM() - targetRPM) <= rpmTolerance;
    }

    public static double rpmToTicksPerSecond(double rpm, double ticksPerRev) {
        return rpm * ticksPerRev / 60.0;
    }

    public static double ticksPerSecondToRPM(double ticksPerSecond, double ticksPerRev) {
        if (ticksPerRev <= 0) {
            return Double.NaN;
        }
        return ticksPerSecond * 60.0 / ticksPerRev;
    }

    public static double calculateBallLaunchSpeed(
            double horizontalDistance,
            double hoodAngleRad,
            double shooterExitHeight,
            double landingHeight
    ) {
        double y = landingHeight - shooterExitHeight;
        double cos = Math.cos(hoodAngleRad);
        double denominator =
                2.0 * cos * cos * (horizontalDistance * Math.tan(hoodAngleRad) - y);

        if (horizontalDistance <= 0 || Math.abs(cos) <= 1e-6 || denominator <= 0) {
            return Double.NaN;
        }

        double speedSquared =
                gravityInchesPerSecondSquared
                        * horizontalDistance
                        * horizontalDistance
                        / denominator;

        if (speedSquared <= 0) {
            return Double.NaN;
        }

        return Math.sqrt(speedSquared);
    }

    private double getAverageTicksPerSecond() {
        return (shooterLeft.getVelocity() + shooterRight.getVelocity()) / 2.0;
    }

    private double getActualRPM() {
        return ticksPerSecondToRPM(getAverageTicksPerSecond(), motorTicksPerRev);
    }

    private double getHoodAngleDegrees() {
        double servoRange = OuttakeConstants.HOOD_MAX_POSITION - OuttakeConstants.HOOD_MIN_POSITION;
        if (Math.abs(servoRange) <= 1e-6) {
            return Double.NaN;
        }

        double t = (hoodServoPosition - OuttakeConstants.HOOD_MIN_POSITION) / servoRange;
        double angleRange =
                OuttakeConstants.HOOD_MAX_ANGLE_DEGREES
                        - OuttakeConstants.HOOD_MIN_ANGLE_DEGREES;

        return clampHoodAngleDegrees(
                OuttakeConstants.HOOD_MIN_ANGLE_DEGREES + t * angleRange
        );
    }

    private double getHoodAngleRadians() {
        return Math.toRadians(getHoodAngleDegrees());
    }

    private double getCalculatedBallSpeed() {
        return calculateBallLaunchSpeed(
                measuredDistanceInches,
                getHoodAngleRadians(),
                shooterExitHeightInches,
                landingHeightInches
        );
    }

    private String formatDouble(double value) {
        if (Double.isNaN(value) || Double.isInfinite(value)) {
            return "NaN";
        }
        return String.format("%.3f", value);
    }

    private void sendTelemetry() {
        double targetTicksPerSecond = rpmToTicksPerSecond(targetRPM, motorTicksPerRev);
        double actualTicksPerSecond = getAverageTicksPerSecond();
        double actualRPM = getActualRPM();
        double hoodAngleDegrees = getHoodAngleDegrees();
        double hoodAngleRadians = getHoodAngleRadians();
        double calculatedBallSpeed = getCalculatedBallSpeed();
        double rpmError = targetRPM - actualRPM;
        boolean validMeasurement = !Double.isNaN(calculatedBallSpeed);
        telemetry.addData("distanta",distance);
        telemetry.addLine("==== SHOOTER CALIBRATION ====");
        telemetry.addData("Shooter Enabled", shooterEnabled);
        telemetry.addData("Ready", isShooterReady() ? "READY" : "NOT READY");
        telemetry.addData("RPM Error", "%.1f", rpmError);
        telemetry.addData("RPM Tolerance", "%.1f", rpmTolerance);

        telemetry.addLine("---- Shooter Speed ----");
        telemetry.addData("Target Shooter RPM", "%.1f", targetRPM);
        telemetry.addData("Actual Shooter RPM", "%.1f", actualRPM);
        telemetry.addData("Target Motor Ticks/Sec", "%.1f", targetTicksPerSecond);
        telemetry.addData("Actual Motor Ticks/Sec", "%.1f", actualTicksPerSecond);
        telemetry.addData("Motor Ticks Per Revolution", "%.1f", motorTicksPerRev);

        telemetry.addLine("---- Hood / Geometry ----");
        telemetry.addData("Hood Servo Position", "%.3f", hoodServoPosition);
        telemetry.addData("Hood Servo Range", "%.3f to %.3f", OuttakeConstants.HOOD_MIN_POSITION, OuttakeConstants.HOOD_MAX_POSITION);
        telemetry.addData("Estimated Hood Angle Deg", "%.3f", hoodAngleDegrees);
        telemetry.addData("Hood Angle Range Deg", "%.3f to %.3f", OuttakeConstants.HOOD_MIN_ANGLE_DEGREES, OuttakeConstants.HOOD_MAX_ANGLE_DEGREES);
        telemetry.addData("Estimated Hood Angle Rad", "%.5f", hoodAngleRadians);
        telemetry.addData("Shooter Exit Height In", "%.1f", shooterExitHeightInches);
        telemetry.addData("Landing Height In", "%.1f", landingHeightInches);

        telemetry.addLine("---- Distance / Ball Speed ----");
        telemetry.addData("Measured Distance Placeholder In", "%.1f", measuredDistanceInches);
        telemetry.addData("Calculated Real Ball Speed In/S", validMeasurement ? "%.3f" : "invalid measurement", calculatedBallSpeed);
        telemetry.addData("Invalid Measurement", !validMeasurement);

        telemetry.addLine("---- CSV ----");
        telemetry.addLine("CSV header: hoodAngleDeg,targetRPM,actualRPM,measuredDistanceInches,calculatedBallSpeed");
        telemetry.addLine(
                "CSV: "
                        + formatDouble(hoodAngleDegrees) + ","
                        + formatDouble(targetRPM) + ","
                        + formatDouble(actualRPM) + ","
                        + formatDouble(measuredDistanceInches) + ","
                        + formatDouble(calculatedBallSpeed)
        );

        if (showRecordSection) {
            telemetry.addLine("---- RECORD THIS DATA POINT ----");
            telemetry.addData("hoodAngleDeg", "%.3f", hoodAngleDegrees);
            telemetry.addData("targetRPM", "%.3f", targetRPM);
            telemetry.addData("actualRPM", "%.3f", actualRPM);
            telemetry.addData("measuredDistanceInches", "%.3f", measuredDistanceInches);
            telemetry.addData("calculatedBallSpeed", validMeasurement ? "%.3f" : "NaN", calculatedBallSpeed);
        }

        telemetry.addLine("---- Controls ----");
        telemetry.addLine("Dpad Up/Down: RPM +/- small | Right/Left: RPM +/- large");
        telemetry.addLine("RB/LB: hood servo +/-");
        telemetry.addLine("A: toggle shooter | B: stop shooter");
        telemetry.addLine("X: feed one ball only if READY");
        telemetry.addLine("RT: intake on | LT: clapita open/up");
        telemetry.addLine("Y: toggle record section");
        telemetry.addLine("Start/Back: distance +/- large | Right stick Y: distance +/- small");

        if (!feederServoFound) {
            telemetry.addLine("WARNING: feeder servo not found. Change FEEDER_SERVO_NAME or disable feeder use.");
        }

        telemetry.update();
    }

    private double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    private double clampHoodServoPosition(double position) {
        return clamp(position, OuttakeConstants.HOOD_MIN_POSITION, OuttakeConstants.HOOD_MAX_POSITION);
    }

    private double clampHoodAngleDegrees(double angleDegrees) {
        return clamp(angleDegrees, OuttakeConstants.HOOD_MIN_ANGLE_DEGREES, OuttakeConstants.HOOD_MAX_ANGLE_DEGREES);
    }

    private void saveButtonStates() {
        lastDpadUp = gamepad1.dpad_up;
        lastDpadDown = gamepad1.dpad_down;
        lastDpadRight = gamepad1.dpad_right;
        lastDpadLeft = gamepad1.dpad_left;
        lastRightBumper = gamepad1.right_bumper;
        lastLeftBumper = gamepad1.left_bumper;
        lastA = gamepad1.a;
        lastB = gamepad1.b;
        lastX = gamepad1.x;
        lastY = gamepad1.y;
        lastStart = gamepad1.start;
        lastBack = gamepad1.back;
    }
    public double GetDistance(Follower follower){
        Pose robotPose = follower.getPose();
        double x = robotPose.getX();
        double y = robotPose.getY();
        double distance = Math.sqrt((x*x)+(144-y)*(144-y));
        return distance;
    }
}
