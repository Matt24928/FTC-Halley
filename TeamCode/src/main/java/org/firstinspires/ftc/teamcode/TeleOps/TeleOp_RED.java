package org.firstinspires.ftc.teamcode.TeleOps;


import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.button.GamepadButton;
import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.arcrobotics.ftclib.gamepad.GamepadKeys;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.math.Vector;
import com.pedropathing.paths.PathChain;
import com.pedropathing.util.Timer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Autos.AUTO_CYCLE_BLUE;
import org.firstinspires.ftc.teamcode.Autos.AUTO_CYCLE_RED;
import org.firstinspires.ftc.teamcode.Autos.AUTO_HALLEY_BLUE_FAR;
import org.firstinspires.ftc.teamcode.Autos.AUTO_HALLEY_RED_COMMON;
import org.firstinspires.ftc.teamcode.Autos.AUTO_HALLEY_RED_FAR;
import org.firstinspires.ftc.teamcode.SubSystems.Intake;
import org.firstinspires.ftc.teamcode.SubSystems.Laimlaigt;
import org.firstinspires.ftc.teamcode.SubSystems.Outtake;
import org.firstinspires.ftc.teamcode.SubSystems.OuttakeConstants;
import org.firstinspires.ftc.teamcode.SubSystems.Turret;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import java.util.List;

@Configurable
@TeleOp(name = "Red TeleOp NO AI")
public class TeleOp_RED extends CommandOpMode {
    Follower follower;
    Intake intake;
    Outtake outtake;
    Turret turret;
    GamepadEx driver;
    public GamepadEx operator;
    //private Pose startingPose = new Pose(19.2, 114.7, Math.toRadians(180));
    //private Pose startingPose = new Pose(125.9, 114.7, Math.toRadians(0));// red cycle start

    private Pose startingPose = new Pose(90.8, 7.6, Math.toRadians(0));
    public boolean runTurret = true;
    public static boolean shoot_common_close = false;
    public boolean useAutoShoot = true;
    private Pose Shoot1 = new Pose(77.98,83.51,Math.toRadians(0));
    private Pose Shoot2 = new Pose(82.52,88.45,Math.toRadians(0));
    private static final double DEFAULT_CLOSE_TURRET_FIELD_OFFSET_DEGREES = 1.5; //1,5
    private static final double DEFAULT_FAR_TURRET_FIELD_OFFSET_DEGREES = -4; //-11
    private static final double DEFAULT_FAR_HEADING_TURRET_FIELD_OFFSET_DEGREES = 0; //-3
    private static final double DEFAULT_TURRET_FORWARD_OFFSET_INCHES = -1; //asta asa ramane
    private static final double DEFAULT_TURRET_LEFT_OFFSET_INCHES = 0.0;
    public static boolean useThroughBoreEncoderInTeleOp = false;
    public static boolean resyncThroughBoreFromAnalogOnInit = true;
    public static double turretFieldOffsetDegrees = 0;
    public static double closeTurretFieldOffsetDegrees = DEFAULT_CLOSE_TURRET_FIELD_OFFSET_DEGREES;
    public static double farTurretFieldOffsetDegrees = DEFAULT_FAR_TURRET_FIELD_OFFSET_DEGREES;
    public static boolean useHeadingBasedFarTurretOffset = true;
    public static double farHeadingOffsetMinDegrees = 315;
    public static double farHeadingOffsetMaxDegrees = 45;
    public static double farHeadingTurretFieldOffsetDegrees = DEFAULT_FAR_HEADING_TURRET_FIELD_OFFSET_DEGREES;
    public static double turretFieldOffsetStepDegrees = 1;
    public static double farShotYThreshold = 40;
    public static double closeVelocityGain = 1.08;
    public static double farVelocityGain = 1.05;
    public static double velocityGainStep = 0.01;
    public static double turretForwardOffsetInches = DEFAULT_TURRET_FORWARD_OFFSET_INCHES;
    public static double turretLeftOffsetInches = DEFAULT_TURRET_LEFT_OFFSET_INCHES;
    public static boolean showTurretAimDebug = true;
    public static double manualTurretPowerScale = 0.35;
    public static double manualTurretDeadband = 0.08;
    public static double gatePoseX = 130.68;
    public static double gatePoseY = 61.3;
    public static double gatePoseHeadingDegrees = 30.0;
    public static double gateDriveMaxPower = 0.85;
    public static double gateHeadingInterpolationEnd = 0.1;
    public static double plutoHeadingLockKp = 0.007;
    public static double plutoHeadingLockMaxTurn = 0.55;
    public static double plutoHeadingLockToleranceDegrees = 1.5;
    public static double plutoHeadingLockTurnSign = 1.0;
    public static int telemetryIntervalLoops = 5;
    public double loops = 0, lastLoop = 0, loopTime = 0;
    private final Timer loop = new Timer();
    private boolean usePhysicsShot = false;
    private int telemetryLoopCounter = 0;
    private boolean manualTurretControlActive = false;
    private boolean brakeActive = false;
    private boolean gateToPoseActive = false;
    private boolean gateToPoseCompletedWhileHeld = false;
    private boolean shoot2ToPoseActive = false;
    private boolean shoot2ToPoseRequested = false;
    private boolean lastDriverBack;
    private boolean lastDriverOptions;
    private boolean plutoHeadingLockActive = false;
    private double plutoLockedTurretRelativeAngleDegrees = 0.0;
    private double plutoHeadingTargetDegrees = 0.0;
    private double plutoHeadingLockErrorDegrees = 0.0;
    private List<LynxModule> allHubs;
    public Laimlaigt limelight;
    public Pose resetPose = new Pose(9,-30,Math.toRadians(180));//
    public boolean IsPlutoMode = false;



    @Override
    public void initialize() {
        reset();
        enable();
        allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule module : allHubs) {
            module.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        follower = Constants.createFollower(hardwareMap);
        if(AUTO_CYCLE_RED.lastpose!=null){
            follower.setStartingPose(AUTO_CYCLE_RED.lastpose);
        }else if(AUTO_HALLEY_RED_FAR.lastpose!=null){
            follower.setStartingPose(AUTO_HALLEY_RED_FAR.lastpose);
        }
        else if(AUTO_HALLEY_RED_COMMON.lastpose!=null){
            follower.setStartingPose(AUTO_HALLEY_RED_COMMON.lastpose);
        }else {
            follower.setStartingPose(startingPose);
        }
        follower.update();

        follower.startTeleopDrive(true);

        limelight = new Laimlaigt(hardwareMap);
        outtake = new Outtake(hardwareMap);
        intake = new Intake(hardwareMap);
        Turret.useThroughBoreEncoder = useThroughBoreEncoderInTeleOp;
        turret = new Turret(hardwareMap);
        if (useThroughBoreEncoderInTeleOp && resyncThroughBoreFromAnalogOnInit) {
            turret.resyncThroughBoreFromAnalog();
        }
        driver = new GamepadEx(gamepad1);
        operator = new GamepadEx(gamepad2);
        Turret.maxRelativeAngle = 170;

        new GamepadButton(operator, GamepadKeys.Button.DPAD_UP).whenPressed(()->adjustActiveVelocityGain(velocityGainStep));
        new GamepadButton(operator, GamepadKeys.Button.DPAD_DOWN).whenPressed(()->adjustActiveVelocityGain(-velocityGainStep));
        new GamepadButton(operator, GamepadKeys.Button.LEFT_BUMPER).whenPressed(()->adjustActiveTurretFieldOffset(turretFieldOffsetStepDegrees));
        new GamepadButton(operator, GamepadKeys.Button.RIGHT_BUMPER).whenPressed(()->adjustActiveTurretFieldOffset(-turretFieldOffsetStepDegrees));
        new GamepadButton(driver, GamepadKeys.Button.DPAD_DOWN).whenPressed(() -> shoot2ToPoseRequested = true);
        new GamepadButton(driver, GamepadKeys.Button.LEFT_BUMPER).whenPressed(()-> shoot_common_close = !shoot_common_close);
    }

    @Override
    public void run(){
        clearBulkCache();
        super.run();
        follower.update();
        updateManualTurretControlToggle();
        updatePlutoModeToggle();
        updateTurretOffsetResetControl();
        Pose robotPose = follower.getPose();
        brakeActive = false;
        plutoHeadingLockActive = IsPlutoMode && gamepad1.right_bumper;
        updateGateToPoseControl(robotPose);
        updateShoot2ToPoseControl(robotPose);

        if(shoot_common_close){
            if(gamepad2.dpad_left){
                Outtake.commonShotAngler += 0.02;
            }
            if(gamepad2.dpad_right){
                Outtake.commonShotAngler -=0.02;
            }
        }

        if (brakeActive) {
            stopPositionPathAndResumeTeleOp();
            follower.setTeleOpDrive(0, 0, 0, true);
        } else if (gateToPoseActive || shoot2ToPoseActive) {
            // Pedro is following a generated path, so driver stick commands stay out of the way.
        } else {
            double turnCommand = -gamepad1.right_stick_x;
            if (plutoHeadingLockActive) {
                turnCommand = getPlutoHeadingLockTurn(robotPose, GetTargetGoal(isFarShot(robotPose)));
            }

            follower.setTeleOpDrive(
                    -gamepad1.left_stick_y,
                    -gamepad1.left_stick_x,
                    turnCommand,
                    true
            );
        }
        loops++;
        limelight.periodic();
        limelight.drawOnField(follower.getPose());
        if (loops > 10) {
            double now = loop.getElapsedTime();
            loopTime = (now - lastLoop) / loops;
            lastLoop = now;
            loops = 0;
        }
        if(gamepad1.psWasPressed()){
            follower.setPose(resetPose);
        }


        double heading = Math.toDegrees(robotPose.getHeading());
        Pose selectedGoal;
        if(gamepad2.right_trigger < 0.2) {
            Pose normalGoal = GetTargetGoal(false);
            Pose farGoal = GetTargetGoal(true);

            usePhysicsShot = isFarShot(robotPose);
            if (follower.getPose().getY() > 0) {
                selectedGoal = usePhysicsShot ? farGoal : normalGoal;
            } else {
                selectedGoal = OuttakeConstants.GOAL_POSE_COMMON_RED;
            }
        }
        else{
            selectedGoal = OuttakeConstants.GOAL_POSE_COMMON_RED;
        }
        double targetFieldAngle = GetLookAngle(robotPose, selectedGoal);
        UpdateControls();
        updateTurretZeroResetControl();


        if (manualTurretControlActive) {
            runManualTurretControl();
        } else if (IsPlutoMode) {
            updatePlutoTurretHold(heading);
        }
//        if(robotPose.getY()>70&&robotPose.getX()>95){
//            closeVelocityGain = 1.01;
//        }

        boolean turretControlledByFallback = manualTurretControlActive || IsPlutoMode;

        if (useAutoShoot) {
            if (usePhysicsShot) {
                updatePhysicsShotWithVelocityGain(
                        selectedGoal,
                        getActiveVelocityGain(),
                        heading,
                        !turretControlledByFallback
                );
                if (!runTurret && !turretControlledByFallback) {
                    turret.setRelativeTarget(0);
                    turret.update(heading);
                }
            } else {
                if (!turretControlledByFallback) {
                    updateTurretTarget(heading, targetFieldAngle);
                }
                outtake.UpdateOuttake(follower, selectedGoal, getActiveVelocityGain());
            }
        } else if (!turretControlledByFallback) {
            updateTurretTarget(heading, targetFieldAngle);
        }

        updateTelemetry(robotPose, heading);
    }

    private void clearBulkCache() {
        for (LynxModule module : allHubs) {
            module.clearBulkCache();
        }
    }

    private void updateTelemetry(Pose robotPose, double heading) {
        telemetryLoopCounter++;
        if (telemetryLoopCounter < Math.max(1, telemetryIntervalLoops)) {
            return;
        }
        telemetryLoopCounter = 0;

        telemetry.addData("Loop Time Ms", "%.2f", loopTime);
        telemetry.addData("Robot Pose", robotPose);
        telemetry.addData("Robot Heading Deg", "%.1f", heading);
        telemetry.addData("Shot Zone", usePhysicsShot ? "FAR" : "CLOSE");
        telemetry.addData("Close Velocity Gain", "%.3f", closeVelocityGain);
        telemetry.addData("Far Velocity Gain", "%.3f", farVelocityGain);
        telemetry.addData("Turret Offset", "%.1f forward, %.1f left", turretForwardOffsetInches, turretLeftOffsetInches);
        telemetry.addData("Close Turret Offset", "%.1f", closeTurretFieldOffsetDegrees);
        telemetry.addData("Far Turret Offset", "%.1f", farTurretFieldOffsetDegrees);
        telemetry.addData("Far Heading Turret Offset", "%.1f", farHeadingTurretFieldOffsetDegrees);
        telemetry.addData("Active Turret Offset", "%.1f", getTurretFieldOffsetForPose(robotPose));
        telemetry.addData("Active Turret Offset Slot", getActiveTurretOffsetSlot(robotPose));
        telemetry.addData("Manual Turret", manualTurretControlActive);
        telemetry.addData("Brake", brakeActive);
        telemetry.addData("Gate To Pose", gateToPoseActive);
        telemetry.addData("Gate Target", "%.1f, %.1f, %.1f", gatePoseX, gatePoseY, gatePoseHeadingDegrees);
        telemetry.addData("Shoot2 To Pose", shoot2ToPoseActive);
        telemetry.addData("Shoot2 Target", "%.1f, %.1f, %.1f", Shoot2.getX(), Shoot2.getY(), Math.toDegrees(Shoot2.getHeading()));
        telemetry.addData("Pluto Mode", IsPlutoMode);
        telemetry.addData("Pluto Align", plutoHeadingLockActive);
        telemetry.addData("Pluto Turret Relative", "%.1f", plutoLockedTurretRelativeAngleDegrees);
        telemetry.addData("Pluto Heading Target", "%.1f", plutoHeadingTargetDegrees);
        telemetry.addData("Pluto Heading Error", "%.1f", plutoHeadingLockErrorDegrees);
        if (showTurretAimDebug) {
            addTurretAimDebugTelemetry(robotPose, heading, GetTargetGoal(isFarShot(robotPose)));
        }
        telemetry.update();
    }

    protected Pose GetTargetGoal(boolean GetFar){
        if (GetFar) {
            return OuttakeConstants.FAR_GOAL_POSE_RED;
        }

        return OuttakeConstants.GOAL_POS_RED;
    }

    public double GetLookAngle(Pose robotPose,Pose GoalPose){
        Pose turretPose = outtake.getRobotRelativeOffsetPose(
                robotPose,
                turretForwardOffsetInches,
                turretLeftOffsetInches
        );
        Vector vector = outtake.getGoalVector(turretPose,GoalPose);
        return normalizeDegrees(Math.toDegrees(vector.getTheta()) + getTurretFieldOffsetForPose(robotPose));
    }

    private void addTurretAimDebugTelemetry(Pose robotPose, double robotHeadingDegrees, Pose goalPose) {
        Pose turretPose = outtake.getRobotRelativeOffsetPose(
                robotPose,
                turretForwardOffsetInches,
                turretLeftOffsetInches
        );
        double centerGoalAngle = normalizeDegrees(Math.toDegrees(outtake.getGoalVector(robotPose, goalPose).getTheta()));
        double turretGoalAngle = normalizeDegrees(Math.toDegrees(outtake.getGoalVector(turretPose, goalPose).getTheta()));
        double finalTarget = turret.getFieldTarget();
        double actualFieldAngle = turret.getFieldAngle(robotHeadingDegrees);

        telemetry.addData("Aim Center Goal", "%.2f", centerGoalAngle);
        telemetry.addData("Aim Turret Goal", "%.2f", turretGoalAngle);
        telemetry.addData("Aim Offset Delta", "%.2f", wrapDegrees(turretGoalAngle - centerGoalAngle));
        telemetry.addData("Aim SFA Target", "%.2f", outtake.getLastTurretTargetFieldDegrees());
        telemetry.addData("Aim Final Target", "%.2f", finalTarget);
        telemetry.addData("Aim Actual Field", "%.2f", actualFieldAngle);
        telemetry.addData("Aim Field Error", "%.2f", wrapDegrees(finalTarget - actualFieldAngle));
        telemetry.addData("Aim Target Minus Goal", "%.2f", wrapDegrees(finalTarget - turretGoalAngle));
    }

    private boolean isFarShot(Pose robotPose) {
        return ((robotPose.getY() < farShotYThreshold)&&(robotPose.getY()> -70));
    }
    private double getActiveVelocityGain() {
        return usePhysicsShot ? farVelocityGain : closeVelocityGain;
    }

    private double getTurretFieldOffsetForPose(Pose robotPose) {
        if (!isFarShot(robotPose)) {
            return closeTurretFieldOffsetDegrees;
        }

        return isInFarHeadingOffsetRange(robotPose)
                ? farHeadingTurretFieldOffsetDegrees
                : farTurretFieldOffsetDegrees;
    }

    private void adjustActiveVelocityGain(double delta) {
        boolean robotIsFar = follower != null && isFarShot(follower.getPose());
        if (robotIsFar) {
            farVelocityGain = Math.max(0, farVelocityGain + delta);
        } else {
            closeVelocityGain = Math.max(0, closeVelocityGain + delta);
        }
    }

    private void adjustActiveTurretFieldOffset(double delta) {
        Pose robotPose = follower == null ? null : follower.getPose();
        if (robotPose != null && isFarShot(robotPose)) {
            if (isInFarHeadingOffsetRange(robotPose)) {
                farHeadingTurretFieldOffsetDegrees += delta;
                turretFieldOffsetDegrees = farHeadingTurretFieldOffsetDegrees;
            } else {
                farTurretFieldOffsetDegrees += delta;
                turretFieldOffsetDegrees = farTurretFieldOffsetDegrees;
            }
        } else {
            closeTurretFieldOffsetDegrees += delta;
            turretFieldOffsetDegrees = closeTurretFieldOffsetDegrees;
        }
    }

    private boolean isInFarHeadingOffsetRange(Pose robotPose) {
        if (!useHeadingBasedFarTurretOffset) {
            return false;
        }

        double headingDegrees = normalizeDegrees(Math.toDegrees(robotPose.getHeading()));
        double minDegrees = normalizeDegrees(farHeadingOffsetMinDegrees);
        double maxDegrees = normalizeDegrees(farHeadingOffsetMaxDegrees);

        if (minDegrees <= maxDegrees) {
            return headingDegrees >= minDegrees && headingDegrees <= maxDegrees;
        }

        return headingDegrees >= minDegrees || headingDegrees <= maxDegrees;
    }

    private String getActiveTurretOffsetSlot(Pose robotPose) {
        if (!isFarShot(robotPose)) {
            return "CLOSE";
        }

        return isInFarHeadingOffsetRange(robotPose) ? "FAR_HEADING" : "FAR";
    }

    private void updateTurretTarget(double robotHeadingDegrees, double targetFieldAngle) {
        if (runTurret) {
            turret.setFieldTarget(targetFieldAngle);
        } else {
            turret.setRelativeTarget(0);
        }
        turret.update(robotHeadingDegrees);
    }

    private double getPlutoHeadingLockTurn(Pose robotPose, Pose goalPose) {
        plutoHeadingTargetDegrees = getPlutoRobotHeadingTargetDegrees(robotPose, goalPose);
        plutoHeadingLockErrorDegrees = wrapDegrees(plutoHeadingTargetDegrees - Math.toDegrees(robotPose.getHeading()));

        if (Math.abs(plutoHeadingLockErrorDegrees) < plutoHeadingLockToleranceDegrees) {
            return 0.0;
        }

        return clip(
                plutoHeadingLockTurnSign * plutoHeadingLockErrorDegrees * plutoHeadingLockKp,
                -plutoHeadingLockMaxTurn,
                plutoHeadingLockMaxTurn
        );
    }

    private double getPlutoRobotHeadingTargetDegrees(Pose robotPose, Pose goalPose) {
        return normalizeDegrees(GetLookAngle(robotPose, goalPose) - plutoLockedTurretRelativeAngleDegrees);
    }

    private void updatePlutoTurretHold(double robotHeadingDegrees) {
        turret.setRelativeTarget(plutoLockedTurretRelativeAngleDegrees);
        turret.update(robotHeadingDegrees);
    }

    private void updateGateToPoseControl(Pose robotPose) {
        boolean gateButtonHeld = !IsPlutoMode && gamepad1.dpad_up;

        if (!gateButtonHeld) {
            gateToPoseCompletedWhileHeld = false;
            stopGateToPoseAndResumeTeleOp();
            return;
        }

        if (!gateToPoseActive && !gateToPoseCompletedWhileHeld) {
            startGateToPose(robotPose);
            return;
        }

        if (gateToPoseActive && !follower.isBusy()) {
            gateToPoseActive = false;
            gateToPoseCompletedWhileHeld = true;
            follower.startTeleopDrive(true);
        }
    }

    private void startGateToPose(Pose robotPose) {
        shoot2ToPoseActive = false;
        startPathToPose(robotPose, getGatePose(),3);
        gateToPoseActive = true;
    }

    private void stopGateToPoseAndResumeTeleOp() {
        if (!gateToPoseActive) {
            return;
        }

        follower.breakFollowing();
        follower.startTeleopDrive(true);
        gateToPoseActive = false;
    }

    private void stopPositionPathAndResumeTeleOp() {
        if (!gateToPoseActive && !shoot2ToPoseActive) {
            return;
        }

        follower.breakFollowing();
        follower.startTeleopDrive(true);
        gateToPoseActive = false;
        shoot2ToPoseActive = false;
    }

    private void updateShoot2ToPoseControl(Pose robotPose) {
        if (IsPlutoMode || gamepad1.dpad_up) {
            shoot2ToPoseRequested = false;
            return;
        }

        if (shoot2ToPoseRequested) {
            shoot2ToPoseRequested = false;
            stopGateToPoseAndResumeTeleOp();
            startShoot2ToPose(robotPose);
            return;
        }

        if (shoot2ToPoseActive && !follower.isBusy()) {
            shoot2ToPoseActive = false;
            follower.startTeleopDrive(true);
        }
    }

    private void startShoot2ToPose(Pose robotPose) {
        gateToPoseActive = false;
        gateToPoseCompletedWhileHeld = false;
        startPathToPose(robotPose, Shoot2,4);
        shoot2ToPoseActive = true;
    }

    private void startPathToPose(Pose robotPose, Pose targetPose,double breaking) {
        PathChain path = follower.pathBuilder()
                .addPath(new BezierLine(robotPose, targetPose))
                .setLinearHeadingInterpolation(
                        robotPose.getHeading(),
                        targetPose.getHeading(),
                        gateHeadingInterpolationEnd
                )
                .setBrakingStrength(breaking)
                .build();

        follower.followPath(path, gateDriveMaxPower, true);
    }

    private Pose getGatePose() {
        return new Pose(gatePoseX, gatePoseY, Math.toRadians(gatePoseHeadingDegrees));
    }

    private void runManualTurretControl() {
        double manualPower = applyDeadband(gamepad2.left_stick_x, manualTurretDeadband)
                * manualTurretPowerScale;
        turret.setManualPower(manualPower);
    }

    private void updateManualTurretControlToggle() {
        if (gamepad2.circleWasPressed()) {
            manualTurretControlActive = !manualTurretControlActive;
            if (manualTurretControlActive) {
                IsPlutoMode = false;
            }
            if (!manualTurretControlActive) {
                turret.stopManual();
            }
        }
    }

    private void updatePlutoModeToggle() {
        if (gamepad2.triangleWasPressed()) {
            IsPlutoMode = !IsPlutoMode;
            manualTurretControlActive = false;
            stopPositionPathAndResumeTeleOp();
            turret.stopManual();

            if (IsPlutoMode) {
                plutoLockedTurretRelativeAngleDegrees = wrapDegrees(turret.getRelativeAngle());
                turret.setRelativeTarget(plutoLockedTurretRelativeAngleDegrees);
                plutoHeadingTargetDegrees = getPlutoRobotHeadingTargetDegrees(
                        follower.getPose(),
                        GetTargetGoal(isFarShot(follower.getPose()))
                );
                plutoHeadingLockErrorDegrees = wrapDegrees(
                        plutoHeadingTargetDegrees - Math.toDegrees(follower.getPose().getHeading())
                );
            }
        }
    }

    private void updateTurretZeroResetControl() {
        if (gamepad2.touchpadWasPressed()) {
            manualTurretControlActive = false;
            IsPlutoMode = false;
            turret.resetAnalogZeroHere();
            turret.setRelativeTarget(0);
            turret.stopManual();
            Turret.clearHandoff();
        }
    }

    private void updateTurretOffsetResetControl() {
        if (gamepad1.back && !lastDriverBack) {
            resetTurretOffsetsToDefaults();
        }

        if (gamepad1.options && !lastDriverOptions) {
            setTurretOffsetsToNoOffsets();
        }

        lastDriverBack = gamepad1.back;
        lastDriverOptions = gamepad1.options;
    }

    private void resetTurretOffsetsToDefaults() {
        closeTurretFieldOffsetDegrees = DEFAULT_CLOSE_TURRET_FIELD_OFFSET_DEGREES;
        farTurretFieldOffsetDegrees = DEFAULT_FAR_TURRET_FIELD_OFFSET_DEGREES;
        farHeadingTurretFieldOffsetDegrees = DEFAULT_FAR_HEADING_TURRET_FIELD_OFFSET_DEGREES;
        turretForwardOffsetInches = DEFAULT_TURRET_FORWARD_OFFSET_INCHES;
        turretLeftOffsetInches = DEFAULT_TURRET_LEFT_OFFSET_INCHES;
        turretFieldOffsetDegrees = getTurretFieldOffsetForPose(follower.getPose());
    }

    private void setTurretOffsetsToNoOffsets() {
        closeTurretFieldOffsetDegrees = 0.0;
        farTurretFieldOffsetDegrees = 0.0;
        farHeadingTurretFieldOffsetDegrees = 0.0;
        turretForwardOffsetInches = -1.0;
        turretLeftOffsetInches = 0.0;
        turretFieldOffsetDegrees = 0.0;
    }

    private double applyDeadband(double value, double deadband) {
        return Math.abs(value) < deadband ? 0 : value;
    }

    private void updatePhysicsShotWithVelocityGain(
            Pose selectedGoal,
            double velocityGain,
            double robotHeadingDegrees,
            boolean updateTurret
    ) {
        Vector shotVector = outtake.calculateShotVectorAndUpdateTurret(
                follower,
                null,
                selectedGoal,
                turretForwardOffsetInches,
                turretLeftOffsetInches
        );
        double gainedLaunchSpeed = shotVector.getMagnitude() * velocityGain;

        if (Double.isNaN(gainedLaunchSpeed) || gainedLaunchSpeed <= 0) {
            outtake.Stop();
            return;
        }

        outtake.SetVelocity(OuttakeConstants.getFlywheelTicksFromLaunchVelocity(gainedLaunchSpeed));
        outtake.SetHoodAngleRadians(shotVector.getTheta());

        if (runTurret && updateTurret) {
            turret.setFieldTarget(normalizeDegrees(outtake.getLastTurretTargetFieldDegrees() + getTurretFieldOffsetForPose(follower.getPose())));
            turret.update(robotHeadingDegrees);
        }
    }

    private double normalizeDegrees(double angle) {
        angle %= 360.0;
        if (angle < 0) {
            angle += 360.0;
        }
        return angle;
    }

    private double wrapDegrees(double angle) {
        while (angle > 180.0) {
            angle -= 360.0;
        }

        while (angle < -180.0) {
            angle += 360.0;
        }

        return angle;
    }

    private double clip(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
    }

    public void UpdateControls(){
        if(gamepad1.right_trigger>0.2){
            intake.Eat();
        }else{
            intake.Stop();
        }
        if(gamepad1.left_trigger>0.2){
            outtake.Clapita_Sus();
        }else{
            outtake.Clapita_Jos();
        }

    }

}
