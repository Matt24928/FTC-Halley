package org.firstinspires.ftc.teamcode.TeleOps;

import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.button.GamepadButton;
import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.pedropathing.math.Vector;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.SubSystems.Intake;
import org.firstinspires.ftc.teamcode.SubSystems.Laimlaigt;
import org.firstinspires.ftc.teamcode.SubSystems.Outtake;
import org.firstinspires.ftc.teamcode.SubSystems.OuttakeConstants;
import org.firstinspires.ftc.teamcode.SubSystems.Turret;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Configurable
@TeleOp(name = "Halley TeleOp Blue")
public class HalleyTeleOp extends CommandOpMode {

    public static Pose startingPose = new Pose(90, 101.3, 0);
    public static double driveScale = 1.0;
    public static boolean robotCentricDrive = true;
    public static boolean shootFromAnywhereAtStart = false;
    public static double shooterVelocityTolerance = 75;
    public static boolean clearTurretHandoffOnInit = true;
    public static boolean useThroughBoreEncoderInTeleOp = true;
    public static boolean resyncTurretThroughBoreOnInit = true;
    public static boolean disableVelocityCompensationForTurretTest = false;
    public static boolean rumbleOnTurretOutOfRange = true;
    public static int turretOutOfRangeRumbleMs = 180;
    public static double turretOutOfRangeRumbleCooldownSeconds = 0.75;
    public static double launchSpeedGainStep = 0.01;
    public static double velocityCompensationGainStep = 0.05;
    public static double launchSpeedGainMin = 0.70;
    public static double launchSpeedGainMax = 1.5;
    public static double velocityCompensationGainMin = 0.0;
    public static double velocityCompensationGainMax = 2.0;
    public static double resetLaunchSpeedGain = 1.0;
    public static double resetRadialTowardGoalGain = 0.75;
    public static double resetRadialAwayFromGoalGain = 0.85;
    public static double resetTangentialGain = 1.0;

    public Outtake outtake;
    public Intake intake;
    public Turret turret;
    public Follower follower;

    private boolean shootFromAnywhereEnabled = shootFromAnywhereAtStart;
    private Vector lastShotVector = new Vector(0, OuttakeConstants.getHoodMinAngleRadians());
    private boolean lastShootToggleButton = false;
    private boolean lastStopButton = false;
    private boolean lastTurretOutOfRange = false;
    private long lastTurretOutOfRangeRumbleMillis = 0;
    private GamepadEx driver;
    public Laimlaigt limelight;

    @Override
    public void initialize() {
        reset();
        enable();
        //startingPose = CycleGateBlue3.lastpose;
        outtake = new Outtake(hardwareMap);
        intake = new Intake(hardwareMap);
        Turret.useThroughBoreEncoder = useThroughBoreEncoderInTeleOp;
        if (clearTurretHandoffOnInit) {
            Turret.clearHandoff();
        }
        turret = new Turret(hardwareMap);
        if (useThroughBoreEncoderInTeleOp && resyncTurretThroughBoreOnInit) {
            turret.resyncThroughBoreFromAnalog();
        }
        driver = new GamepadEx(gamepad1);

        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(startingPose == null ? new Pose() : startingPose);
        follower.update();
        follower.startTeleopDrive(true);



    }

    @Override
    public void run() {
        super.run();

        follower.update();
        driveChassis();
        runTurretReferenceControls();
        runGamepad2TuningControls();
        runShootFromAnywhereControls();
        runTurretLimitRumble();
        runIntakeAndOuttake();

        if(gamepad1.aWasPressed()){
            outtake.MoveAlittleA1();
        }

        if(gamepad1.bWasPressed()){
            outtake.MoveAlittleA2();
        }

        Pose robotPose = follower.getPose();
        double robotHeadingDegrees = Math.toDegrees(robotPose.getHeading());
        Pose targetGoalPose = getTargetGoalPose(robotPose);
        double targetGoalFieldAngle = angleToTargetGoal(robotPose, targetGoalPose);

        sendTelemetry(robotPose, robotHeadingDegrees, targetGoalFieldAngle, targetGoalPose);
        if(robotPose.getY()<40){
            OuttakeConstants.LAUNCH_SPEED_GAIN = 1.065;
        }
    }

    private void driveChassis() {
        follower.setTeleOpDrive(
                -gamepad1.left_stick_y * driveScale,
                -gamepad1.left_stick_x * driveScale,
                -gamepad1.right_stick_x * driveScale*0.75,
                robotCentricDrive
        );
    }

    private void runIntakeAndOuttake() {
        if (gamepad1.right_trigger > 0.2) {
            intake.Eat();
        } else {
            intake.Stop();
        }

        if (gamepad1.left_trigger > 0.2) {
            outtake.Clapita_Sus();
        } else {
            outtake.Clapita_Jos();
        }
    }

    private void runTurretReferenceControls() {
        if (gamepad1.left_bumper) {
            Turret.clearHandoff();
            turret.stopManual();
        }

        if (useThroughBoreEncoderInTeleOp && gamepad1.right_bumper) {
            turret.resyncThroughBoreFromAnalog();
            turret.stopManual();
        }
    }

    private boolean canOpenClapita() {
        if (!shootFromAnywhereEnabled) {
            return true;
        }

        return lastShotVector.getMagnitude() > 0
                && turret.atTarget()
                && Math.abs(outtake.getTargetVelocity() - outtake.getAverageVelocity()) <= shooterVelocityTolerance;
    }

    private void runShootFromAnywhereControls() {
        boolean shootToggleButton = gamepad1.options || gamepad1.start;
        boolean shootTogglePressed = shootToggleButton && !lastShootToggleButton;
        lastShootToggleButton = shootToggleButton;

        boolean stopButton = gamepad1.back;
        boolean stopPressed = stopButton && !lastStopButton;
        lastStopButton = stopButton;

        if (shootTogglePressed) {
            shootFromAnywhereEnabled = !shootFromAnywhereEnabled;
            if (!shootFromAnywhereEnabled) {
                outtake.Stop();
            }
            turret.stopManual();
        }

        if (stopPressed) {
            shootFromAnywhereEnabled = false;
            outtake.Stop();
            turret.stopManual();
        }

        if (shootFromAnywhereEnabled) {
            boolean previousVelocityCompensation = OuttakeConstants.USE_VELOCITY_COMPENSATION;
            if (disableVelocityCompensationForTurretTest) {
                OuttakeConstants.USE_VELOCITY_COMPENSATION = false;
            }
            lastShotVector = outtake.updateShootFromAnywhere(
                    follower,
                    turret,
                    getTargetGoalPose(follower.getPose())
            );
            OuttakeConstants.USE_VELOCITY_COMPENSATION = previousVelocityCompensation;
        } else {
            turret.updateTrackingOnly();
        }
    }

    private void runGamepad2TuningControls() {
        if (gamepad2.dpadUpWasPressed()) {
            OuttakeConstants.LAUNCH_SPEED_GAIN = clamp(
                    OuttakeConstants.LAUNCH_SPEED_GAIN + launchSpeedGainStep,
                    launchSpeedGainMin,
                    launchSpeedGainMax
            );
        }

        if (gamepad2.dpadDownWasPressed()) {
            OuttakeConstants.LAUNCH_SPEED_GAIN = clamp(
                    OuttakeConstants.LAUNCH_SPEED_GAIN - launchSpeedGainStep,
                    launchSpeedGainMin,
                    launchSpeedGainMax
            );
        }

        if (gamepad2.yWasPressed()) {
            OuttakeConstants.RADIAL_TOWARD_GOAL_COMPENSATION_GAIN = clamp(
                    OuttakeConstants.RADIAL_TOWARD_GOAL_COMPENSATION_GAIN + velocityCompensationGainStep,
                    velocityCompensationGainMin,
                    velocityCompensationGainMax
            );
        }

        if (gamepad2.aWasPressed()) {
            OuttakeConstants.RADIAL_TOWARD_GOAL_COMPENSATION_GAIN = clamp(
                    OuttakeConstants.RADIAL_TOWARD_GOAL_COMPENSATION_GAIN - velocityCompensationGainStep,
                    velocityCompensationGainMin,
                    velocityCompensationGainMax
            );
        }

        if (gamepad2.bWasPressed()) {
            OuttakeConstants.RADIAL_AWAY_FROM_GOAL_COMPENSATION_GAIN = clamp(
                    OuttakeConstants.RADIAL_AWAY_FROM_GOAL_COMPENSATION_GAIN + velocityCompensationGainStep,
                    velocityCompensationGainMin,
                    velocityCompensationGainMax
            );
        }

        if (gamepad2.xWasPressed()) {
            OuttakeConstants.RADIAL_AWAY_FROM_GOAL_COMPENSATION_GAIN = clamp(
                    OuttakeConstants.RADIAL_AWAY_FROM_GOAL_COMPENSATION_GAIN - velocityCompensationGainStep,
                    velocityCompensationGainMin,
                    velocityCompensationGainMax
            );
        }

        if (gamepad2.rightBumperWasPressed()) {
            OuttakeConstants.TANGENTIAL_COMPENSATION_GAIN = clamp(
                    OuttakeConstants.TANGENTIAL_COMPENSATION_GAIN + velocityCompensationGainStep,
                    velocityCompensationGainMin,
                    velocityCompensationGainMax
            );
        }

        if (gamepad2.leftBumperWasPressed()) {
            OuttakeConstants.TANGENTIAL_COMPENSATION_GAIN = clamp(
                    OuttakeConstants.TANGENTIAL_COMPENSATION_GAIN - velocityCompensationGainStep,
                    velocityCompensationGainMin,
                    velocityCompensationGainMax
            );
        }

        if (gamepad2.backWasPressed()) {
            OuttakeConstants.LAUNCH_SPEED_GAIN = resetLaunchSpeedGain;
            OuttakeConstants.RADIAL_TOWARD_GOAL_COMPENSATION_GAIN = resetRadialTowardGoalGain;
            OuttakeConstants.RADIAL_AWAY_FROM_GOAL_COMPENSATION_GAIN = resetRadialAwayFromGoalGain;
            OuttakeConstants.TANGENTIAL_COMPENSATION_GAIN = resetTangentialGain;
        }
    }

    private void runTurretLimitRumble() {
        boolean turretOutOfRange = shootFromAnywhereEnabled && turret.isRelativeTargetOutOfRange();
        if (!rumbleOnTurretOutOfRange) {
            lastTurretOutOfRange = turretOutOfRange;
            return;
        }

        long now = System.currentTimeMillis();
        long cooldownMillis = (long) (turretOutOfRangeRumbleCooldownSeconds * 1000.0);
        boolean cooldownExpired = now - lastTurretOutOfRangeRumbleMillis >= cooldownMillis;

        if (turretOutOfRange && (!lastTurretOutOfRange || cooldownExpired)) {
            gamepad1.rumble(1.0, 1.0, turretOutOfRangeRumbleMs);
            lastTurretOutOfRangeRumbleMillis = now;
        }

        lastTurretOutOfRange = turretOutOfRange;
    }

    protected Pose getTargetGoalPose() {
        return OuttakeConstants.GOAL_POSE_BLUE;
    }

    protected Pose getTargetGoalPose(Pose robotPose) {
        if (robotPose.getY() < OuttakeConstants.FAR_BLUE_GOAL_Y_THRESHOLD) {
            return OuttakeConstants.FAR_GOAL_POSE_BLUE;
        }

        return getTargetGoalPose();
    }

    protected String getAllianceName() {
        return "BLUE";
    }

    private double angleToTargetGoal(Pose robotPose, Pose targetGoal) {
        return normalizeDegrees(Math.toDegrees(Math.atan2(
                targetGoal.getY() - robotPose.getY(),
                targetGoal.getX() - robotPose.getX()
        )));
    }

    private double distanceToTargetGoal(Pose robotPose, Pose targetGoal) {
        return Math.hypot(
                targetGoal.getX() - robotPose.getX(),
                targetGoal.getY() - robotPose.getY()
        );
    }

    private double normalizeDegrees(double angle) {
        angle %= 360.0;
        if (angle < 0) {
            angle += 360.0;
        }
        return angle;
    }

    private double clamp(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    private void sendTelemetry(
            Pose robotPose,
            double robotHeadingDegrees,
            double targetGoalFieldAngle,
            Pose targetGoalPose
    ) {
        double launchSpeed = lastShotVector.getMagnitude();
        double hoodAngleDegrees = Math.toDegrees(lastShotVector.getTheta());
        double flywheelTargetTicks = launchSpeed > 0
                ? OuttakeConstants.getFlywheelTicksFromLaunchVelocity(launchSpeed)
                : 0;


        telemetry.addData("ANGLER", outtake.Angler_Pose());
        telemetry.addData("Clapita: ", outtake.Clapita_Pose());
        telemetry.addLine("==== HALLEY TELEOP ====");
        telemetry.addData("Alliance", getAllianceName());
        telemetry.addData("Robot Pose", robotPose);
        telemetry.addData("Robot Heading Deg", "%.1f", robotHeadingDegrees);
        telemetry.addData("Drive", robotCentricDrive ? "Robot centric" : "Field centric");
        telemetry.addData("Drive Scale", "%.2f", driveScale);
        telemetry.addData("Clear Turret Handoff On Init", clearTurretHandoffOnInit);
        telemetry.addData("Use Through Bore TeleOp", useThroughBoreEncoderInTeleOp);
        telemetry.addData("Resync Turret On Init", resyncTurretThroughBoreOnInit);
        telemetry.addData("Disable Vel Comp For Turret Test", disableVelocityCompensationForTurretTest);
        telemetry.addData("Turret Limit Rumble", rumbleOnTurretOutOfRange);
        telemetry.addData("Turret Needs Chassis Turn", shootFromAnywhereEnabled && turret.isRelativeTargetOutOfRange());
        telemetry.addData("Far Blue Goal Active", targetGoalPose == OuttakeConstants.FAR_GOAL_POSE_BLUE);
        telemetry.addData("Far Blue Goal Y Threshold", "%.1f", OuttakeConstants.FAR_BLUE_GOAL_Y_THRESHOLD);
        telemetry.addData("Target Goal", "(%.1f, %.1f)", targetGoalPose.getX(), targetGoalPose.getY());
        telemetry.addData("Target Goal Field Angle", "%.1f", targetGoalFieldAngle);
        telemetry.addData("Target Goal Distance", "%.1f", distanceToTargetGoal(robotPose, targetGoalPose));
        telemetry.addLine("---- Shoot From Anywhere ----");
        telemetry.addData("Enabled", shootFromAnywhereEnabled);
        telemetry.addData("Shot Valid", launchSpeed > 0);
        telemetry.addData("Launch Speed", "%.1f in/s", launchSpeed);
        telemetry.addData("Hood Angle", "%.1f deg", hoodAngleDegrees);
        telemetry.addData("Flywheel Target", "%.1f ticks/s", flywheelTargetTicks);
        telemetry.addData("Ready To Shoot", canOpenClapita());
        telemetry.addData("Hood Servo Position", "%.3f", outtake.Angler_Pose());
        telemetry.addLine("---- Gamepad2 Tuning ----");
        telemetry.addData("Launch Speed Gain", "%.3f", OuttakeConstants.LAUNCH_SPEED_GAIN);
        telemetry.addData("Radial Toward Goal Gain", "%.3f", OuttakeConstants.RADIAL_TOWARD_GOAL_COMPENSATION_GAIN);
        telemetry.addData("Radial Away From Goal Gain", "%.3f", OuttakeConstants.RADIAL_AWAY_FROM_GOAL_COMPENSATION_GAIN);
        telemetry.addData("Tangential Gain", "%.3f", OuttakeConstants.TANGENTIAL_COMPENSATION_GAIN);
        telemetry.addLine("G2 Dpad Up/Down: launch gain");
        telemetry.addLine("G2 Triangle(Y) / Cross(A): toward goal gain +/-");
        telemetry.addLine("G2 Circle(B) / Square(X): away from goal gain +/-");
        telemetry.addLine("G2 RB/LB: tangential gain | Back: reset gains");
        telemetry.addLine("Options/Start: toggle SFA | Back: stop shooter");
        telemetry.addLine("Right trigger: intake | Left trigger: clapita");
        telemetry.addLine("LB: clear turret handoff | RB: resync turret REV from analog");
        turret.telemetry(telemetry, robotHeadingDegrees);
        outtake.OuttakeData(telemetry);
        telemetry.update();
    }
}
