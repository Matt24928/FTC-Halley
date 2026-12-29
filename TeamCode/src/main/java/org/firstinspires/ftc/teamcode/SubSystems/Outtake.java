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
import org.firstinspires.ftc.teamcode.TeleOps.TeleOp_RED;

@Configurable
public class Outtake extends SubsystemBase {

    //47.9 32.9 degrees
    private static final double EPSILON = 1e-6;

    public static DcMotorEx motorS, motorD;
    public Servo angler,clapita;
    public static double OPEN = 0.1;
    public static double anglerValue;
    public static  double CLOSED = 0.6;
    public static double p = 210;
    public static double i = 0.0;
    public static double d = 0.0;
    public static double f = 18;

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
    private boolean lastTrajectorySolverShot = false;
    private boolean lastCloseRangeShot = false;
    private double lastEffectiveScoreHeight = OuttakeConstants.SCORE_HEIGHT;
    private double lastEntryAngleRadians = OuttakeConstants.SCORE_ANGLE;
    private double lastRawHoodAngleRadians = OuttakeConstants.getHoodMinAngleRadians();
    private double lastCommandedHoodAngleRadians = OuttakeConstants.getHoodMinAngleRadians();
    private double lastTurretTargetFieldDegrees = 0;
    private double lastTurretVelocityOffsetDegrees = 0;
    private double lastTurretEdgeAimCorrectionDegrees = 0;
    public static double commonShotAngler = 0.8;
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

    public double getLastTurretTargetFieldDegrees() {
        return lastTurretTargetFieldDegrees;
    }

    public boolean wasLastShotValid() {
        return lastShotValid;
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

    public Pose getRobotRelativeOffsetPose(
            Pose robotPose,
            double forwardOffsetInches,
            double leftOffsetInches
    ) {
        double heading = robotPose.getHeading();
        double offsetX =
                forwardOffsetInches * Math.cos(heading)
                        - leftOffsetInches * Math.sin(heading);
        double offsetY =
                forwardOffsetInches * Math.sin(heading)
                        + leftOffsetInches * Math.cos(heading);

        return new Pose(
                robotPose.getX() + offsetX,
                robotPose.getY() + offsetY,
                heading
        );
    }

    public Vector calculateShotVector(Follower follower) {
        return calculateShotVectorAndUpdateTurret(follower, null);
    }

    public Vector calculateShotVectorAndUpdateTurret(Follower follower, Turret turret) {
        return calculateShotVectorAndUpdateTurret(follower, turret, OuttakeConstants.GOAL_POSE_BLUE);
    }

    public void UpdateOuttake(Follower follower, Pose GoalPose,double gain){
        Pose robotPose = follower.getPose();
        Vector vector = getGoalVector(robotPose, GoalPose);
        double distance = vector.getMagnitude();
        UpdateFlywheel(distance*gain);
        UpdateAngler(distance);
    }

    public void UpdateFlywheel(double distance){
        double a = 0.00174982, b = 0.327954,c=23.03876, d=225.01818, velocity;
        velocity = MathFunctions.clamp(a*Math.pow(distance,3)-b*Math.pow(distance,2)+distance*c+d, 300, 2200);
        SetVelocity(velocity);
    }
    public void UpdateAngler(double distance){
        double a = 0.144084, b = 1.01512;
        if(!TeleOp_RED.shoot_common_close) {
            anglerValue = MathFunctions.clamp(a * Math.pow(b, distance), 0.32, 1);
        }
        else{
            anglerValue = MathFunctions.clamp(commonShotAngler, 0.32, 1.0);
        }
        SetHoodAngleRadians(anglerValue);
    }
    public void AngleCompensation(double velocity){
        double a = (2.15483*Math.pow(10,-8));
        double b = 0.0000603264;
        double c = 0.0546312;
        double angleVal = -a*Math.pow(velocity,3)+b*Math.pow(velocity,2)-c*velocity;
        SetHoodServoPosition(angleVal);
    }

    public Vector calculateShotVectorAndUpdateTurret(Follower follower, Turret turret, Pose goalPose) {
        return calculateShotVectorAndUpdateTurret(
                follower.getPose(),
                follower.getVelocity(),
                turret,
                goalPose
        );
    }

    public Vector calculateShotVectorAndUpdateTurret(
            Follower follower,
            Turret turret,
            Pose goalPose,
            double forwardOffsetInches,
            double leftOffsetInches
    ) {
        return calculateShotVectorAndUpdateTurret(
                getRobotRelativeOffsetPose(
                        follower.getPose(),
                        forwardOffsetInches,
                        leftOffsetInches
                ),
                follower.getVelocity(),
                turret,
                goalPose
        );
    }

    private Vector calculateShotVectorAndUpdateTurret(
            Pose robotPose,
            Vector robotVelocity,
            Turret turret,
            Pose goalPose
    ) {
        double robotHeadingRadians = robotPose.getHeading();
        Vector goalVector = getGoalVector(robotPose, goalPose);

        double distanceToGoal = goalVector.getMagnitude();
        boolean useTrajectorySolver = OuttakeConstants.USE_TRAJECTORY_WINDOW_SOLVER;
        boolean useCloseRangeShot = !useTrajectorySolver
                && OuttakeConstants.USE_CLOSE_RANGE_SHOT
                && distanceToGoal <= OuttakeConstants.CLOSE_RANGE_SHOT_DISTANCE;
        double heightToGoal = useCloseRangeShot
                ? OuttakeConstants.CLOSE_RANGE_SCORE_HEIGHT
                : OuttakeConstants.SCORE_HEIGHT;
        double entryAngle = OuttakeConstants.getScoreAngleRadiansFromDistance(distanceToGoal);
        double gravity = OuttakeConstants.GRAVITY_INCHES_PER_SECOND_SQUARED;

        lastDistanceToGoal = distanceToGoal;
        lastTrajectorySolverShot = useTrajectorySolver;
        lastCloseRangeShot = useCloseRangeShot;
        lastEffectiveScoreHeight = heightToGoal;
        lastEntryAngleRadians = entryAngle;

        if (distanceToGoal <= EPSILON) {
            return fallbackShotVector("Distance to goal too small");
        }

        double timeToGoal;
        double requiredFieldHorizontalSpeed;
        double verticalLaunchVelocity;
        double rawHoodAngle;
        double hoodAngle;

        if (useTrajectorySolver) {
            TrajectoryCandidate trajectory = solveTrajectoryThroughGoalWindow(distanceToGoal);
            if (trajectory == null) {
                return fallbackShotVector("No valid trajectory through goal window");
            }

            heightToGoal = trajectory.targetHeight;
            entryAngle = trajectory.entryAngle;
            timeToGoal = trajectory.timeToGoal;
            requiredFieldHorizontalSpeed = trajectory.horizontalSpeed;
            verticalLaunchVelocity = trajectory.verticalSpeed;
            rawHoodAngle = trajectory.hoodAngle;
            hoodAngle = trajectory.hoodAngle;

            lastEffectiveScoreHeight = heightToGoal;
            lastEntryAngleRadians = entryAngle;
        } else if (useCloseRangeShot) {
            rawHoodAngle = Math.toRadians(OuttakeConstants.CLOSE_RANGE_HOOD_ANGLE_DEGREES);
            hoodAngle = clampHoodAngle(rawHoodAngle);
            double closeRangeLaunchSpeed = calculateLaunchSpeed(distanceToGoal, heightToGoal, hoodAngle);

            if (!isValidPositive(closeRangeLaunchSpeed)) {
                return fallbackShotVector("Invalid close range shot");
            }

            requiredFieldHorizontalSpeed = closeRangeLaunchSpeed * Math.cos(hoodAngle);
            if (!isValidPositive(requiredFieldHorizontalSpeed)) {
                return fallbackShotVector("Invalid close range horizontal speed");
            }

            timeToGoal = distanceToGoal / requiredFieldHorizontalSpeed;
            verticalLaunchVelocity = closeRangeLaunchSpeed * Math.sin(hoodAngle);
            double verticalVelocityAtGoal = verticalLaunchVelocity - gravity * timeToGoal;
            entryAngle = Math.atan2(verticalVelocityAtGoal, requiredFieldHorizontalSpeed);
            lastEntryAngleRadians = entryAngle;
        } else {
            double flightTimeSquared =
                    2.0 * (heightToGoal - distanceToGoal * Math.tan(entryAngle)) / gravity;

            if (flightTimeSquared <= EPSILON || Double.isNaN(flightTimeSquared)) {
                return fallbackShotVector("Invalid flight time");
            }

            timeToGoal = Math.sqrt(flightTimeSquared);
            if (!isValidPositive(timeToGoal)) {
                return fallbackShotVector("Invalid flight time");
            }

            requiredFieldHorizontalSpeed = distanceToGoal / timeToGoal;
            verticalLaunchVelocity =
                    (heightToGoal + 0.5 * gravity * timeToGoal * timeToGoal) / timeToGoal;

            if (!isValidPositive(verticalLaunchVelocity)) {
                return fallbackShotVector("Invalid vertical launch speed");
            }

            rawHoodAngle = Math.atan2(verticalLaunchVelocity, requiredFieldHorizontalSpeed);
            hoodAngle = clampHoodAngle(rawHoodAngle);
        }

        double goalTheta = goalVector.getTheta();
        double goalUnitX = Math.cos(goalTheta);
        double goalUnitY = Math.sin(goalTheta);
        double tangentUnitX = -Math.sin(goalTheta);
        double tangentUnitY = Math.cos(goalTheta);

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

        rawHoodAngle = Math.atan2(verticalLaunchVelocity, launchHorizontalSpeed);
        hoodAngle = clampHoodAngle(rawHoodAngle);
        double launchSpeed = launchHorizontalSpeed / Math.cos(hoodAngle);
        if (useCloseRangeShot) {
            launchSpeed *= OuttakeConstants.CLOSE_RANGE_LAUNCH_SPEED_GAIN;
        }

        if (!isValidPositive(launchSpeed)) {
            return fallbackShotVector("Invalid launch speed");
        }

        double edgeAimCorrectionDegrees = calculateTurretEdgeAimCorrectionDegrees(
                robotPose,
                distanceToGoal
        );
        double turretTargetFieldDegrees = normalizeDegrees(Math.toDegrees(
                Math.atan2(launchHorizontalVelocityY, launchHorizontalVelocityX)
        ) + OuttakeConstants.TURRET_AIM_OFFSET_DEGREES + edgeAimCorrectionDegrees);

        boolean hoodClamped = Math.abs(rawHoodAngle - hoodAngle) > Math.toRadians(0.5);
        lastShotValid = !hoodClamped;
        if (hoodClamped) {
            lastShotStatus = "Hood angle clamped";
        } else if (useTrajectorySolver) {
            lastShotStatus = "Trajectory Solver OK";
        } else {
            lastShotStatus = "OK";
        }
        lastFlightTime = timeToGoal;
        lastLaunchHorizontalSpeed = launchHorizontalSpeed;
        lastRawHoodAngleRadians = rawHoodAngle;
        lastCommandedHoodAngleRadians = hoodAngle;
        lastTurretTargetFieldDegrees = turretTargetFieldDegrees;
        lastTurretVelocityOffsetDegrees = wrapDegrees(turretTargetFieldDegrees - Math.toDegrees(goalTheta));
        lastTurretEdgeAimCorrectionDegrees = edgeAimCorrectionDegrees;
        lastRobotRadialVelocity = robotRadialVelocity;
        lastRobotTangentialVelocity = robotTangentialVelocity;
        lastCompensatedRadialVelocity = compensatedRadialVelocity;
        lastCompensatedTangentialVelocity = compensatedTangentialVelocity;

        if (turret != null) {
            turret.setFieldTarget(turretTargetFieldDegrees);
            turret.update(Math.toDegrees(robotHeadingRadians)); //Maybe problem here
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

    private TrajectoryCandidate solveTrajectoryThroughGoalWindow(double horizontalDistance) {
        double lowHeight = Math.min(
                OuttakeConstants.GOAL_WINDOW_LOW_HEIGHT,
                OuttakeConstants.GOAL_WINDOW_HIGH_HEIGHT
        );
        double highHeight = Math.max(
                OuttakeConstants.GOAL_WINDOW_LOW_HEIGHT,
                OuttakeConstants.GOAL_WINDOW_HIGH_HEIGHT
        );
        double heightStep = Math.max(0.25, OuttakeConstants.TRAJECTORY_HEIGHT_STEP_INCHES);
        double hoodStep = Math.toRadians(Math.max(0.1, OuttakeConstants.TRAJECTORY_HOOD_STEP_DEGREES));
        double minHood = OuttakeConstants.getHoodMinAngleRadians();
        double maxHood = OuttakeConstants.getHoodMaxAngleRadians();

        double distanceT = inverseLerp(
                OuttakeConstants.TRAJECTORY_CLOSE_DISTANCE,
                OuttakeConstants.TRAJECTORY_FAR_DISTANCE,
                horizontalDistance
        );
        double preferredHeight = MathFunctions.clamp(
                lerp(
                        OuttakeConstants.TRAJECTORY_CLOSE_PREFERRED_HEIGHT,
                        OuttakeConstants.TRAJECTORY_FAR_PREFERRED_HEIGHT,
                        distanceT
                ),
                lowHeight,
                highHeight
        );
        double preferredHoodDegrees = lerp(
                OuttakeConstants.TRAJECTORY_CLOSE_PREFERRED_HOOD_DEGREES,
                OuttakeConstants.TRAJECTORY_FAR_PREFERRED_HOOD_DEGREES,
                distanceT
        );

        TrajectoryCandidate best = null;
        double bestScore = Double.POSITIVE_INFINITY;

        for (double targetHeight = lowHeight; targetHeight <= highHeight + EPSILON; targetHeight += heightStep) {
            for (double hoodAngle = minHood; hoodAngle <= maxHood + EPSILON; hoodAngle += hoodStep) {
                double launchSpeed = calculateLaunchSpeed(horizontalDistance, targetHeight, hoodAngle);
                if (!isValidPositive(launchSpeed)) {
                    continue;
                }

                double flywheelTicks = OuttakeConstants.getUnclampedFlywheelTicksFromLaunchVelocity(launchSpeed);
                if (flywheelTicks < OuttakeConstants.FLYWHEEL_MIN_SPEED
                        || flywheelTicks > OuttakeConstants.FLYWHEEL_MAX_SPEED) {
                    continue;
                }

                double heightAtGoal = calculateTrajectoryHeight(horizontalDistance, hoodAngle, launchSpeed);
                if (Double.isNaN(heightAtGoal)
                        || heightAtGoal < lowHeight - 0.5
                        || heightAtGoal > highHeight + 0.5) {
                    continue;
                }

                double horizontalSpeed = launchSpeed * Math.cos(hoodAngle);
                if (!isValidPositive(horizontalSpeed)) {
                    continue;
                }

                double timeToGoal = horizontalDistance / horizontalSpeed;
                double verticalSpeed = launchSpeed * Math.sin(hoodAngle);
                double verticalVelocityAtGoal =
                        verticalSpeed
                                - OuttakeConstants.GRAVITY_INCHES_PER_SECOND_SQUARED * timeToGoal;
                double entryAngle = Math.atan2(verticalVelocityAtGoal, horizontalSpeed);

                double score =
                        Math.abs(targetHeight - preferredHeight)
                                * OuttakeConstants.TRAJECTORY_HEIGHT_ERROR_WEIGHT
                                + Math.abs(Math.toDegrees(hoodAngle) - preferredHoodDegrees)
                                * OuttakeConstants.TRAJECTORY_HOOD_ERROR_WEIGHT
                                + launchSpeed * OuttakeConstants.TRAJECTORY_SPEED_WEIGHT;

                if (score < bestScore) {
                    bestScore = score;
                    best = new TrajectoryCandidate(
                            targetHeight,
                            hoodAngle,
                            launchSpeed,
                            horizontalSpeed,
                            verticalSpeed,
                            timeToGoal,
                            entryAngle
                    );
                }
            }
        }

        return best;
    }

    private double calculateTrajectoryHeight(double horizontalDistance, double hoodAngle, double launchSpeed) {
        double cos = Math.cos(hoodAngle);
        if (Math.abs(cos) <= EPSILON || !isValidPositive(launchSpeed)) {
            return Double.NaN;
        }

        return horizontalDistance * Math.tan(hoodAngle)
                - OuttakeConstants.GRAVITY_INCHES_PER_SECOND_SQUARED
                * horizontalDistance
                * horizontalDistance
                / (2.0 * launchSpeed * launchSpeed * cos * cos);
    }

    private double calculateTurretEdgeAimCorrectionDegrees(Pose robotPose, double distanceToGoal) {
        if (!OuttakeConstants.USE_TURRET_EDGE_AIM_CORRECTION) {
            return 0;
        }

        double xOffset = Math.abs(robotPose.getX() - OuttakeConstants.TURRET_EDGE_AIM_FIELD_CENTER_X);
        double edgeBlend = inverseLerp(
                OuttakeConstants.TURRET_EDGE_AIM_X_DEADBAND,
                OuttakeConstants.TURRET_EDGE_AIM_MAX_X_OFFSET,
                xOffset
        );
        double distanceBlend = inverseLerp(
                OuttakeConstants.TURRET_EDGE_AIM_MIN_DISTANCE,
                OuttakeConstants.TURRET_EDGE_AIM_MAX_DISTANCE,
                distanceToGoal
        );
        double correctionBlend = Math.max(edgeBlend, distanceBlend);

        return OuttakeConstants.TURRET_EDGE_AIM_CORRECTION_SIGN
                * OuttakeConstants.TURRET_EDGE_AIM_CORRECTION_DEGREES
                * correctionBlend;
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

    private double inverseLerp(double start, double end, double value) {
        if (Math.abs(end - start) <= EPSILON) {
            return 0;
        }

        return MathFunctions.clamp((value - start) / (end - start), 0, 1);
    }

    private double lerp(double start, double end, double t) {
        return start + (end - start) * MathFunctions.clamp(t, 0, 1);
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
        lastTrajectorySolverShot = false;
        lastCloseRangeShot = false;
        lastEffectiveScoreHeight = OuttakeConstants.SCORE_HEIGHT;
        lastEntryAngleRadians = OuttakeConstants.getScoreAngleRadiansFromDistance(lastDistanceToGoal);
        lastRawHoodAngleRadians = OuttakeConstants.getHoodMinAngleRadians();
        lastCommandedHoodAngleRadians = OuttakeConstants.getHoodMinAngleRadians();
        lastTurretEdgeAimCorrectionDegrees = 0;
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
        motorS.setVelocity(870);
        motorD.setVelocity(870);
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
        telemetry.addData("Trajectory Solver Shot", lastTrajectorySolverShot);
        telemetry.addData("Close Range Shot", lastCloseRangeShot);
        telemetry.addData("Effective Score Height", "%.1f in", lastEffectiveScoreHeight);
        telemetry.addData("Entry Angle", "%.1f deg", Math.toDegrees(lastEntryAngleRadians));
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
        telemetry.addData("Turret Aim Offset", "%.1f deg", OuttakeConstants.TURRET_AIM_OFFSET_DEGREES);
        telemetry.addData("Turret Edge Aim Correction", "%.1f deg", lastTurretEdgeAimCorrectionDegrees);
    }

    private static class TrajectoryCandidate {
        final double targetHeight;
        final double hoodAngle;
        final double launchSpeed;
        final double horizontalSpeed;
        final double verticalSpeed;
        final double timeToGoal;
        final double entryAngle;

        TrajectoryCandidate(
                double targetHeight,
                double hoodAngle,
                double launchSpeed,
                double horizontalSpeed,
                double verticalSpeed,
                double timeToGoal,
                double entryAngle
        ) {
            this.targetHeight = targetHeight;
            this.hoodAngle = hoodAngle;
            this.launchSpeed = launchSpeed;
            this.horizontalSpeed = horizontalSpeed;
            this.verticalSpeed = verticalSpeed;
            this.timeToGoal = timeToGoal;
            this.entryAngle = entryAngle;
        }
    }

}
