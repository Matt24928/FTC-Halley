package org.firstinspires.ftc.teamcode.SubSystems;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.geometry.Pose;
import com.pedropathing.math.MathFunctions;

@Configurable
public class OuttakeConstants {
    public static Pose GOAL_POSE_COMMON_RED = new Pose(60,-130);//-127.76 //50.1
    public static Pose GOAL_POSE_COMMON_BLUE = new Pose(80,-130);
    public static Pose GOAL_POS_RED = new Pose(140, 135);
    public static Pose GOAL_POSE_BLUE = new Pose(11,137);
    public static Pose FAR_GOAL_POSE_BLUE = new Pose(20,144); //x:12
    public static Pose FAR_GOAL_POSE_RED = new Pose(137,135);
    public static double FAR_BLUE_GOAL_Y_THRESHOLD = 40;
    public static double aa = 3.45;
    public static double bb = 105;
    public static double LAUNCH_SPEED_GAIN = 1.0;
    public static double FLYWHEEL_TICKS_OFFSET = 0.0;
    public static double TURRET_AIM_OFFSET_DEGREES = 0.0;
    public static boolean USE_TURRET_EDGE_AIM_CORRECTION = true;
    public static double TURRET_EDGE_AIM_CORRECTION_DEGREES = 2.5;
    public static double TURRET_EDGE_AIM_CORRECTION_SIGN = 1.0;
    public static double TURRET_EDGE_AIM_FIELD_CENTER_X = 72.0;
    public static double TURRET_EDGE_AIM_X_DEADBAND = 15.0;
    public static double TURRET_EDGE_AIM_MAX_X_OFFSET = 60.0;
    public static double TURRET_EDGE_AIM_MIN_DISTANCE = 100.0;
    public static double TURRET_EDGE_AIM_MAX_DISTANCE = 145.0;

    public static double GRAVITY_INCHES_PER_SECOND_SQUARED = 386.1;
    public static double SCORE_HEIGHT = 33; // Inches above the shooter exit.
    public static double ANGLE = -10;
    public static double SCORE_ANGLE = Math.toRadians(ANGLE); //radians
    public static boolean USE_DISTANCE_BASED_SCORE_ANGLE = true;
    public static double SCORE_ANGLE_CLOSE_DISTANCE = 75;
    public static double SCORE_ANGLE_CLOSE_DEGREES = -8;
    public static double SCORE_ANGLE_MID_DISTANCE = 95;
    public static double SCORE_ANGLE_MID_DEGREES = -25;
    public static double SCORE_ANGLE_FAR_DISTANCE = 135;
    public static double SCORE_ANGLE_FAR_DEGREES = -30;
    public static boolean USE_CLOSE_RANGE_SHOT = true;
    public static double CLOSE_RANGE_SHOT_DISTANCE = 75;
    public static double CLOSE_RANGE_SCORE_HEIGHT = 24; // Aim lower in the goal opening for close shots.
    public static double CLOSE_RANGE_HOOD_ANGLE_DEGREES = 36.5;
    public static double CLOSE_RANGE_LAUNCH_SPEED_GAIN = 1.0;
    public static boolean USE_TRAJECTORY_WINDOW_SOLVER = true;
    public static double GOAL_WINDOW_LOW_HEIGHT = 20; // Inches above shooter exit.
    public static double GOAL_WINDOW_HIGH_HEIGHT = 34; // Inches above shooter exit.
    public static double TRAJECTORY_HEIGHT_STEP_INCHES = 1.0;
    public static double TRAJECTORY_HOOD_STEP_DEGREES = 0.5;
    public static double TRAJECTORY_CLOSE_DISTANCE = 75;
    public static double TRAJECTORY_FAR_DISTANCE = 135;
    public static double TRAJECTORY_CLOSE_PREFERRED_HEIGHT = 12;
    public static double TRAJECTORY_FAR_PREFERRED_HEIGHT = 32;
    public static double TRAJECTORY_CLOSE_PREFERRED_HOOD_DEGREES = 34.5;
    public static double TRAJECTORY_FAR_PREFERRED_HOOD_DEGREES = 39.0;
    public static double TRAJECTORY_HEIGHT_ERROR_WEIGHT = 1.0;
    public static double TRAJECTORY_HOOD_ERROR_WEIGHT = 0.08;
    public static double TRAJECTORY_SPEED_WEIGHT = 0.002;
    public static double PASS_THROUGH_POINT_RADIUS = 5;
    public static boolean USE_VELOCITY_COMPENSATION = true;
    public static double VELOCITY_COMPENSATION_GAIN = 1.0;
    public static double RADIAL_TOWARD_GOAL_COMPENSATION_GAIN = 0.75;
    public static double RADIAL_AWAY_FROM_GOAL_COMPENSATION_GAIN = 0.85;
    public static double TANGENTIAL_COMPENSATION_GAIN = 1.0;

    public static double HOOD_MIN_ANGLE_DEGREES = 32.9;
    public static double HOOD_MAX_ANGLE_DEGREES = 47.9;

    public static double FLYWHEEL_MIN_SPEED = 0;
    public static double FLYWHEEL_MAX_SPEED = 2500;
    public static double flywheelOffset = 0;

    public static double HOOD_MIN_POSITION = 0.39;
    public static double HOOD_MAX_POSITION = 1;

    public static double getHoodMinAngleRadians() {
        return Math.toRadians(HOOD_MIN_ANGLE_DEGREES);
    }

    public static double getHoodMaxAngleRadians() {
        return Math.toRadians(HOOD_MAX_ANGLE_DEGREES);
    }

    public static double getScoreAngleRadiansFromDistance(double distanceInches) {
        return Math.toRadians(getScoreAngleDegreesFromDistance(distanceInches));
    }

    public static double getScoreAngleDegreesFromDistance(double distanceInches) {
        if (!USE_DISTANCE_BASED_SCORE_ANGLE) {
            return ANGLE;
        }

        if (distanceInches <= SCORE_ANGLE_CLOSE_DISTANCE) {
            return SCORE_ANGLE_CLOSE_DEGREES;
        }

        if (distanceInches <= SCORE_ANGLE_MID_DISTANCE) {
            return lerp(
                    SCORE_ANGLE_CLOSE_DEGREES,
                    SCORE_ANGLE_MID_DEGREES,
                    inverseLerp(SCORE_ANGLE_CLOSE_DISTANCE, SCORE_ANGLE_MID_DISTANCE, distanceInches)
            );
        }

        if (distanceInches <= SCORE_ANGLE_FAR_DISTANCE) {
            return lerp(
                    SCORE_ANGLE_MID_DEGREES,
                    SCORE_ANGLE_FAR_DEGREES,
                    inverseLerp(SCORE_ANGLE_MID_DISTANCE, SCORE_ANGLE_FAR_DISTANCE, distanceInches)
            );
        }

        return SCORE_ANGLE_FAR_DEGREES;
    }

    private static double inverseLerp(double start, double end, double value) {
        if (Math.abs(end - start) <= 1e-6) {
            return 0;
        }

        return MathFunctions.clamp((value - start) / (end - start), 0, 1);
    }

    private static double lerp(double start, double end, double t) {
        return start + (end - start) * MathFunctions.clamp(t, 0, 1);
    }

    public static double getFlywheelTicksFromLaunchVelocity(double launchVelocityInchesPerSecond) {
        return MathFunctions.clamp(
                getUnclampedFlywheelTicksFromLaunchVelocity(launchVelocityInchesPerSecond),
                FLYWHEEL_MIN_SPEED,
                FLYWHEEL_MAX_SPEED
        );
    }

    public static double getUnclampedFlywheelTicksFromLaunchVelocity(double launchVelocityInchesPerSecond) {
        return aa * launchVelocityInchesPerSecond * LAUNCH_SPEED_GAIN + bb + FLYWHEEL_TICKS_OFFSET;
    }

    public static double getHoodServoPositionFromDegrees(double degrees) {
        return MathFunctions.clamp(
                0.04067 * degrees - 0.94793,
                HOOD_MIN_POSITION,
                HOOD_MAX_POSITION
        );
    }

    public static double getHoodServoPositionFromRadians(double radians) {
        return getHoodServoPositionFromDegrees(Math.toDegrees(radians));
    }
}
