package org.firstinspires.ftc.teamcode.SubSystems;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.geometry.Pose;
import com.pedropathing.math.MathFunctions;

@Configurable
public class OuttakeConstants {
    public static Pose GOAL_POS_RED = new Pose(144, 144);
    public static Pose GOAL_POSE_BLUE = GOAL_POS_RED.mirror();
    public static double aa = 3.802;
    public static double bb = 77.946;

    public static double GRAVITY_INCHES_PER_SECOND_SQUARED = 386.1;
    public static double SCORE_HEIGHT = 33; // Inches above the shooter exit.
    public static double SCORE_ANGLE = -0.65; //radians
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

    public static double getFlywheelTicksFromLaunchVelocity(double launchVelocityInchesPerSecond) {
        return MathFunctions.clamp(
                aa * launchVelocityInchesPerSecond + bb,
                FLYWHEEL_MIN_SPEED,
                FLYWHEEL_MAX_SPEED
        );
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
