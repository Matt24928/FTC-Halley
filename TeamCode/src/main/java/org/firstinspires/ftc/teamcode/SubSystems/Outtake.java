package org.firstinspires.ftc.teamcode.SubSystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.pedropathing.math.MathFunctions;
import com.pedropathing.math.Vector;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

@Configurable
public class Outtake extends SubsystemBase {

    //47.9 32.9 degrees
    private static final double EPSILON = 1e-6;

    public static DcMotorEx motorS, motorD;
    public Servo angler,clapita;
    public static double OPEN = 0.55;
    public static  double CLOSED = 1;
    public static double p = 100;
    public static double i = 0.0;
    public static double d = 0.0;
    public static double f = 17;

    private double targetVelocity = 0;
    PIDFCoefficients pidfCoefficients = new PIDFCoefficients(p, i, d, f);

    private boolean lastShotValid = false;
    private String lastShotStatus = "Not calculated";
    private double lastDistanceToGoal = 0;
    private double lastFlightTime = 0;
    private double lastRobotRadialVelocity = 0;
    private double lastRobotTangentialVelocity = 0;
    private double lastCompensatedRadialVelocity = 0;
    private double lastCompensatedTangentialVelocity = 0;
    private double lastLaunchHorizontalSpeed = 0;
    private double lastRawHoodAngleRadians = OuttakeConstants.getHoodMinAngleRadians();
    private double lastCommandedHoodAngleRadians = OuttakeConstants.getHoodMinAngleRadians();
    private double lastTurretTargetFieldDegrees = 0;
    private double lastTurretVelocityOffsetDegrees = 0;
    public static Servo.Direction Directie = Servo.Direction.REVERSE;

    public Outtake(HardwareMap hw){
        motorS = hw.get(DcMotorEx.class,"motorS");
        motorD = hw.get(DcMotorEx.class,"motorD");

        angler = hw.get(Servo.class,"angler");
        try{clapita = hw.get(Servo.class,"clapita");}catch (Exception ignored){}
        clapita.setDirection(Directie);

        motorS.setDirection(DcMotorSimple.Direction.REVERSE);
        motorD.setDirection(DcMotorSimple.Direction.FORWARD );

        motorS.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motorD.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        motorS.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,pidfCoefficients);
        motorD.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,pidfCoefficients);




        motorD.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motorS.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        Stop();
    }

    public void SetVelocity(double velocity){
        targetVelocity = velocity;
        motorS.setVelocity(velocity);
        motorD.setVelocity(velocity);
    }

    public void Stop(){
        targetVelocity = 0;
        motorD.setVelocity(0);
        motorS.setVelocity(0);
        motorD.setPower(0);
        motorS.setPower(0);
    }

    public void AnglerMoveP(){
        angler.setPosition(angler.getPosition()+0.05);
    }

    public void AnglerMoveM(){
        angler.setPosition(angler.getPosition()-0.05);
    }

    public void SetHoodAngleRadians(double hoodAngleRadians) {
        angler.setPosition(OuttakeConstants.getHoodServoPositionFromRadians(hoodAngleRadians));
    }

    public void SetHoodAngleDegrees(double hoodAngleDegrees) {
        angler.setPosition(OuttakeConstants.getHoodServoPositionFromDegrees(hoodAngleDegrees));
    }

    public void SetHoodServoPosition(double hoodServoPosition) {
        angler.setPosition(MathFunctions.clamp(hoodServoPosition, 0.0, 1.0));
    }

    public double GetVelocity(){
        return getAverageVelocity();
    }

    public double getMotorSVelocity() {
        return motorS.getVelocity();
    }

    public double getMotorDVelocity() {
        return motorD.getVelocity();
    }

    public double getAverageVelocity() {
        return (motorS.getVelocity() + motorD.getVelocity()) / 2.0;
    }

    public double getTargetVelocity() {
        return targetVelocity;
    }

    public Vector getGoalVector(Pose robotPose) {
        return getGoalVector(robotPose, OuttakeConstants.GOAL_POSE_BLUE);
    }

    public Vector getGoalVector(Pose robotPose, Pose goalPose) {
        Pose targetGoalPose = goalPose == null ? OuttakeConstants.GOAL_POSE_BLUE : goalPose;
        double dx = targetGoalPose.getX() - robotPose.getX();
        double dy = targetGoalPose.getY() - robotPose.getY();

        double magnitude = Math.hypot(dx, dy);
        double theta = Math.atan2(dy, dx);

        return new Vector(magnitude, theta);
    }

    public Vector calculateShotVector(Follower follower) {
        return calculateShotVectorAndUpdateTurret(follower, null);
    }

    public Vector calculateShotVectorAndUpdateTurret(Follower follower, Turret turret) {
        return calculateShotVectorAndUpdateTurret(follower, turret, OuttakeConstants.GOAL_POSE_BLUE);
    }

    public Vector calculateShotVectorAndUpdateTurret(Follower follower, Turret turret, Pose goalPose) {
        Pose robotPose = follower.getPose();
        double robotHeadingRadians = robotPose.getHeading();
        Vector goalVector = getGoalVector(robotPose, goalPose);

        double distanceToGoal = goalVector.getMagnitude();
        double heightToGoal = OuttakeConstants.SCORE_HEIGHT;
        double entryAngle = OuttakeConstants.SCORE_ANGLE;
        double gravity = OuttakeConstants.GRAVITY_INCHES_PER_SECOND_SQUARED;

        lastDistanceToGoal = distanceToGoal;

        if (distanceToGoal <= EPSILON) {
            return fallbackShotVector("Distance to goal too small");
        }

        double flightTimeSquared =
                2.0 * (heightToGoal - distanceToGoal * Math.tan(entryAngle)) / gravity;

        if (flightTimeSquared <= EPSILON || Double.isNaN(flightTimeSquared)) {
            return fallbackShotVector("Invalid flight time");
        }

        double timeToGoal = Math.sqrt(flightTimeSquared);
        if (!isValidPositive(timeToGoal)) {
            return fallbackShotVector("Invalid flight time");
        }

        double goalTheta = goalVector.getTheta();
        double goalUnitX = Math.cos(goalTheta);
        double goalUnitY = Math.sin(goalTheta);
        double tangentUnitX = -Math.sin(goalTheta);
        double tangentUnitY = Math.cos(goalTheta);
        double requiredFieldHorizontalSpeed = distanceToGoal / timeToGoal;

        Vector robotVelocity = follower.getVelocity();
        double velocityCompensationGain = OuttakeConstants.USE_VELOCITY_COMPENSATION
                ? OuttakeConstants.VELOCITY_COMPENSATION_GAIN
                : 0.0;
        double robotVelocityX = robotVelocity.getMagnitude() * Math.cos(robotVelocity.getTheta());
        double robotVelocityY = robotVelocity.getMagnitude() * Math.sin(robotVelocity.getTheta());

        double robotRadialVelocity = robotVelocityX * goalUnitX + robotVelocityY * goalUnitY;
        double robotTangentialVelocity = robotVelocityX * tangentUnitX + robotVelocityY * tangentUnitY;

        double radialGain = robotRadialVelocity >= 0
                ? OuttakeConstants.RADIAL_TOWARD_GOAL_COMPENSATION_GAIN
                : OuttakeConstants.RADIAL_AWAY_FROM_GOAL_COMPENSATION_GAIN;
        double compensatedRadialVelocity =
                velocityCompensationGain * radialGain * robotRadialVelocity;
        double compensatedTangentialVelocity =
                velocityCompensationGain
                        * OuttakeConstants.TANGENTIAL_COMPENSATION_GAIN
                        * robotTangentialVelocity;

        double launchRadialVelocity = requiredFieldHorizontalSpeed - compensatedRadialVelocity;
        double launchTangentialVelocity = -compensatedTangentialVelocity;

        double launchHorizontalVelocityX =
                launchRadialVelocity * goalUnitX + launchTangentialVelocity * tangentUnitX;
        double launchHorizontalVelocityY =
                launchRadialVelocity * goalUnitY + launchTangentialVelocity * tangentUnitY;
        double launchHorizontalSpeed = Math.hypot(launchHorizontalVelocityX, launchHorizontalVelocityY);

        if (!isValidPositive(launchHorizontalSpeed)) {
            return fallbackShotVector("Invalid compensated horizontal speed");
        }

        double verticalLaunchVelocity =
                (heightToGoal + 0.5 * gravity * timeToGoal * timeToGoal) / timeToGoal;

        if (!isValidPositive(verticalLaunchVelocity)) {
            return fallbackShotVector("Invalid vertical launch speed");
        }

        double rawHoodAngle = Math.atan2(verticalLaunchVelocity, launchHorizontalSpeed);
        double hoodAngle = clampHoodAngle(rawHoodAngle);
        double launchSpeed = launchHorizontalSpeed / Math.cos(hoodAngle);

        if (!isValidPositive(launchSpeed)) {
            return fallbackShotVector("Invalid launch speed");
        }

        double turretTargetFieldDegrees = normalizeDegrees(Math.toDegrees(
                Math.atan2(launchHorizontalVelocityY, launchHorizontalVelocityX)
        ));

        lastShotValid = Math.abs(rawHoodAngle - hoodAngle) <= Math.toRadians(0.5);
        lastShotStatus = lastShotValid ? "OK" : "Hood angle clamped";
        lastFlightTime = timeToGoal;
        lastLaunchHorizontalSpeed = launchHorizontalSpeed;
        lastRawHoodAngleRadians = rawHoodAngle;
        lastCommandedHoodAngleRadians = hoodAngle;
        lastTurretTargetFieldDegrees = turretTargetFieldDegrees;
        lastTurretVelocityOffsetDegrees = wrapDegrees(turretTargetFieldDegrees - Math.toDegrees(goalTheta));
        lastRobotRadialVelocity = robotRadialVelocity;
        lastRobotTangentialVelocity = robotTangentialVelocity;
        lastCompensatedRadialVelocity = compensatedRadialVelocity;
        lastCompensatedTangentialVelocity = compensatedTangentialVelocity;

        if (turret != null) {
            turret.setFieldTarget(turretTargetFieldDegrees);
            turret.update(Math.toDegrees(robotHeadingRadians));
        }

        return new Vector(launchSpeed, hoodAngle);
    }

    public Vector updateShootFromAnywhere(Follower follower, Turret turret) {
        return updateShootFromAnywhere(follower, turret, OuttakeConstants.GOAL_POSE_BLUE);
    }

    public Vector updateShootFromAnywhere(Follower follower, Turret turret, Pose goalPose) {
        Vector shotVector = calculateShotVectorAndUpdateTurret(follower, turret, goalPose);
        if (shotVector.getMagnitude() <= EPSILON) {
            Stop();
            return shotVector;
        }

        SetVelocity(OuttakeConstants.getFlywheelTicksFromLaunchVelocity(shotVector.getMagnitude()));
        SetHoodAngleRadians(shotVector.getTheta());
        return shotVector;
    }

    private double calculateLaunchSpeed(double horizontalDistance, double height, double hoodAngle) {
        double cos = Math.cos(hoodAngle);
        if (Math.abs(cos) <= EPSILON) {
            return Double.NaN;
        }

        double denominator = 2.0 * cos * cos * (horizontalDistance * Math.tan(hoodAngle) - height);
        if (denominator <= EPSILON) {
            return Double.NaN;
        }

        double launchSpeedSquared =
                OuttakeConstants.GRAVITY_INCHES_PER_SECOND_SQUARED
                        * horizontalDistance
                        * horizontalDistance
                        / denominator;

        if (launchSpeedSquared <= EPSILON) {
            return Double.NaN;
        }

        return Math.sqrt(launchSpeedSquared);
    }

    private double clampHoodAngle(double hoodAngle) {
        return MathFunctions.clamp(
                hoodAngle,
                OuttakeConstants.getHoodMinAngleRadians(),
                OuttakeConstants.getHoodMaxAngleRadians()
        );
    }

    private boolean isValidPositive(double value) {
        return !Double.isNaN(value) && !Double.isInfinite(value) && value > EPSILON;
    }

    private Vector fallbackShotVector(String status) {
        lastShotValid = false;
        lastShotStatus = status;
        lastFlightTime = 0;
        lastRobotRadialVelocity = 0;
        lastRobotTangentialVelocity = 0;
        lastCompensatedRadialVelocity = 0;
        lastCompensatedTangentialVelocity = 0;
        lastLaunchHorizontalSpeed = 0;
        lastRawHoodAngleRadians = OuttakeConstants.getHoodMinAngleRadians();
        lastCommandedHoodAngleRadians = OuttakeConstants.getHoodMinAngleRadians();
        return new Vector(0, OuttakeConstants.getHoodMinAngleRadians());
    }

    private double normalizeDegrees(double angle) {
        angle %= 360.0;
        if (angle < 0) {
            angle += 360.0;
        }
        return angle;
    }

    private double wrapDegrees(double angle) {
        while (angle > 180) {
            angle -= 360;
        }

        while (angle < -180) {
            angle += 360;
        }

        return angle;
    }

    public void MoveALittle1(){
        clapita.setPosition(clapita.getPosition()+0.03);
    }

    public void MoveALittle2(){
        clapita.setPosition(clapita.getPosition()-0.03);
    }

    public double Clapita_Pose(){
        return clapita.getPosition();
    }

    public void Clapita_Sus(){
        clapita.setPosition(CLOSED);
    }

    public void Clapita_Jos(){
        clapita.setPosition(OPEN);
    }

    public void MoveAlittleA1(){
        angler.setPosition(angler.getPosition()+0.02);
    }
    public void MoveAlittleA2(){
        angler.setPosition(angler.getPosition()-0.02);
    }

    public double Angler_Pose(){
        return angler.getPosition();
    }

    public void Angler_Init(){
        angler.setPosition(1); // 0.3 0.95
    }
    public void Shoot_Apr(){
        motorS.setVelocity(900);
        motorD.setVelocity(900);
    }


    public void OuttakeData(Telemetry telemetry) {

        telemetry.addLine("==== OUTTAKE ====");
        telemetry.addData("Target Velocity", "%.1f ticks/s", targetVelocity);
        telemetry.addData("MotorS Velocity", "%.1f ticks/s", motorS.getVelocity());
        telemetry.addData("MotorD Velocity", "%.1f ticks/s", motorD.getVelocity());
        telemetry.addData("Average Velocity", "%.1f ticks/s", getAverageVelocity());
        telemetry.addData("Velocity Error", "%.1f ticks/s", targetVelocity - getAverageVelocity());
        telemetry.addData("MotorS Current", "%.1f mA", motorS.getCurrent(CurrentUnit.MILLIAMPS));
        telemetry.addData("MotorD Current", "%.1f mA", motorD.getCurrent(CurrentUnit.MILLIAMPS));
        telemetry.addData("PIDF", "P %.2f | I %.2f | D %.2f | F %.2f", p, i, d, f);
        telemetry.addLine("---- SFA Debug ----");
        telemetry.addData("Shot Status", lastShotStatus);
        telemetry.addData("Shot Valid", lastShotValid);
        telemetry.addData("Distance To Goal", "%.1f in", lastDistanceToGoal);
        telemetry.addData("Flight Time", "%.3f s", lastFlightTime);
        telemetry.addData("Velocity Compensation Gain", "%.2f", OuttakeConstants.USE_VELOCITY_COMPENSATION ? OuttakeConstants.VELOCITY_COMPENSATION_GAIN : 0.0);
        telemetry.addData("Robot Radial Velocity", "%.1f in/s", lastRobotRadialVelocity);
        telemetry.addData("Robot Tangential Velocity", "%.1f in/s", lastRobotTangentialVelocity);
        telemetry.addData("Compensated Radial Velocity", "%.1f in/s", lastCompensatedRadialVelocity);
        telemetry.addData("Compensated Tangential Velocity", "%.1f in/s", lastCompensatedTangentialVelocity);
        telemetry.addData("Launch Horizontal Speed", "%.1f in/s", lastLaunchHorizontalSpeed);
        telemetry.addData("Raw Hood Angle", "%.1f deg", Math.toDegrees(lastRawHoodAngleRadians));
        telemetry.addData("Commanded Hood Angle", "%.1f deg", Math.toDegrees(lastCommandedHoodAngleRadians));
        telemetry.addData("Turret Target Field", "%.1f deg", lastTurretTargetFieldDegrees);
        telemetry.addData("Turret Velocity Offset", "%.1f deg", lastTurretVelocityOffsetDegrees);
    }


}
