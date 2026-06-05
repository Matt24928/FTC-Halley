package org.firstinspires.ftc.teamcode.TeleOps;

import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.RunCommand;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.SubSystems.Turret;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Configurable
@TeleOp(name = "Turret Point Lock 144 144", group = "Test")
public class TurretPointLockTeleOp extends CommandOpMode {
    private Follower follower;
    private Turret turret;

    public static Pose startingPose = new Pose(10, 10, Math.toRadians(0));
    public static double targetX = 144;
    public static double targetY = 144;
    public static double turretFieldOffset = 0;
    public static double slowModeMultiplier = 0.5;

    private boolean slowMode = false;

    @Override
    public void initialize() {
        reset();
        enable();

        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(startingPose == null ? new Pose() : startingPose);
        follower.update();
        follower.startTeleopDrive(true);

        turret = new Turret(hardwareMap);
        register(turret);

        schedule(new RunCommand(this::runPointLock, turret));

        telemetry.addLine("Turret Point Lock initialized.");
        telemetry.addLine("Target point: (144, 144) in Pedro field coordinates.");
        telemetry.addLine("Put turret at physical 0 before init/start.");
        telemetry.update();
    }

    private void runPointLock() {
        follower.update();

        if (gamepad1.rightBumperWasPressed()) {
            slowMode = !slowMode;
        }

        double driveScale = slowMode ? slowModeMultiplier : 1.0;

        follower.setTeleOpDrive(
                -gamepad1.left_stick_y * driveScale,
                -gamepad1.left_stick_x * driveScale,
                -gamepad1.right_stick_x * driveScale,
                true
        );

        Pose pose = follower.getPose();
        double robotHeadingDeg = Math.toDegrees(follower.getHeading());
        double pointFieldAngle = angleToPoint(pose.getX(), pose.getY(), targetX, targetY);
        double correctedFieldTarget = normalize(pointFieldAngle + turretFieldOffset);

        turret.setFieldTarget(correctedFieldTarget);
        turret.update(robotHeadingDeg);

        telemetry.addLine("==== TURRET POINT LOCK ====");
        telemetry.addData("Target Point", "(%.1f, %.1f)", targetX, targetY);
        telemetry.addData("Robot Pose", pose);
        telemetry.addData("Robot Heading Deg", "%.1f", robotHeadingDeg);
        telemetry.addData("Point Field Angle", "%.1f", pointFieldAngle);
        telemetry.addData("Turret Field Offset", "%.1f", turretFieldOffset);
        telemetry.addData("Corrected Field Target", "%.1f", correctedFieldTarget);
        telemetry.addData("Distance To Point", "%.1f", distanceToPoint(pose.getX(), pose.getY(), targetX, targetY));
        telemetry.addData("Slow Mode", slowMode);
        turret.telemetry(telemetry, robotHeadingDeg);
        telemetry.update();
    }

    private double angleToPoint(double robotX, double robotY, double pointX, double pointY) {
        return normalize(Math.toDegrees(Math.atan2(pointY - robotY, pointX - robotX)));
    }

    private double distanceToPoint(double robotX, double robotY, double pointX, double pointY) {
        return Math.hypot(pointX - robotX, pointY - robotY);
    }

    private double normalize(double angle) {
        angle %= 360.0;
        if (angle < 0) {
            angle += 360.0;
        }
        return angle;
    }
}
