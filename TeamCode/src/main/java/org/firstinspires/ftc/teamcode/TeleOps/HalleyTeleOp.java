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

    public Outtake outtake;
    public Intake intake;
    public Turret turret;
    public Follower follower;

    private boolean shootFromAnywhereEnabled = shootFromAnywhereAtStart;
    private Vector lastShotVector = new Vector(0, OuttakeConstants.getHoodMinAngleRadians());
    private boolean lastShootToggleButton = false;
    private boolean lastStopButton = false;
    private GamepadEx driver;

    @Override
    public void initialize() {
        reset();
        enable();

        outtake = new Outtake(hardwareMap);
        intake = new Intake(hardwareMap);
        turret = new Turret(hardwareMap);
        driver = new GamepadEx(gamepad1);

        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(startingPose == null ? new Pose() : startingPose);
        follower.update();
        follower.startTeleopDrive(false);



    }

    @Override
    public void run() {
        super.run();

        follower.update();
        driveChassis();
        runShootFromAnywhereControls();
        runIntakeAndOuttake();

//        if(gamepad1.aWasPressed()){
//            outtake.MoveAlittleA1();
//        }
//
//        if(gamepad1.bWasPressed()){
//            outtake.MoveAlittleA2();
//        }

        Pose robotPose = follower.getPose();
        double robotHeadingDegrees = Math.toDegrees(robotPose.getHeading());
        double targetGoalFieldAngle = angleToTargetGoal(robotPose);

        sendTelemetry(robotPose, robotHeadingDegrees, targetGoalFieldAngle);
    }

    private void driveChassis() {
        follower.setTeleOpDrive(
                -gamepad1.left_stick_y * driveScale,
                -gamepad1.left_stick_x * driveScale,
                -gamepad1.right_stick_x * driveScale,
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
            lastShotVector = outtake.updateShootFromAnywhere(follower, turret, getTargetGoalPose());
        } else {
            turret.updateTrackingOnly();
        }
    }

    protected Pose getTargetGoalPose() {
        return OuttakeConstants.GOAL_POSE_BLUE;
    }

    protected String getAllianceName() {
        return "BLUE";
    }

    private double angleToTargetGoal(Pose robotPose) {
        Pose targetGoal = getTargetGoalPose();
        return normalizeDegrees(Math.toDegrees(Math.atan2(
                targetGoal.getY() - robotPose.getY(),
                targetGoal.getX() - robotPose.getX()
        )));
    }

    private double distanceToTargetGoal(Pose robotPose) {
        Pose targetGoal = getTargetGoalPose();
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

    private void sendTelemetry(
            Pose robotPose,
            double robotHeadingDegrees,
            double targetGoalFieldAngle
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
        telemetry.addData("Target Goal", "(%.1f, %.1f)", getTargetGoalPose().getX(), getTargetGoalPose().getY());
        telemetry.addData("Target Goal Field Angle", "%.1f", targetGoalFieldAngle);
        telemetry.addData("Target Goal Distance", "%.1f", distanceToTargetGoal(robotPose));
        telemetry.addLine("---- Shoot From Anywhere ----");
        telemetry.addData("Enabled", shootFromAnywhereEnabled);
        telemetry.addData("Shot Valid", launchSpeed > 0);
        telemetry.addData("Launch Speed", "%.1f in/s", launchSpeed);
        telemetry.addData("Hood Angle", "%.1f deg", hoodAngleDegrees);
        telemetry.addData("Flywheel Target", "%.1f ticks/s", flywheelTargetTicks);
        telemetry.addData("Ready To Shoot", canOpenClapita());
        telemetry.addData("Hood Servo Position", "%.3f", outtake.Angler_Pose());
        telemetry.addLine("Options/Start: toggle SFA | Back: stop shooter");
        telemetry.addLine("Right trigger: intake | Left trigger: clapita");
        turret.telemetry(telemetry, robotHeadingDegrees);
        outtake.OuttakeData(telemetry);
        telemetry.update();
    }
}
