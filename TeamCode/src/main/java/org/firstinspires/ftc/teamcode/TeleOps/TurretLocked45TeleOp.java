package org.firstinspires.ftc.teamcode.TeleOps;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.SubSystems.Turret;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Configurable
@TeleOp(name = "Turret Locked 45 Test", group = "Test")
public class TurretLocked45TeleOp extends OpMode {
    private Follower follower;
    private Turret turret;

    public static Pose startingPose = new Pose(10, 10, Math.toRadians(0));
    public static double lockedFieldTarget = 45;
    public static double turretFieldOffset = 0;
    public static double slowModeMultiplier = 0.5;

    private boolean slowMode = false;

    @Override
    public void init() {
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(startingPose == null ? new Pose() : startingPose);
        follower.update();

        turret = new Turret(hardwareMap);
        turret.setFieldTarget(getCorrectedFieldTarget());

        telemetry.addLine("Turret Locked 45 Test initialized.");
        telemetry.addLine("Put turret at physical 0 before start.");
        telemetry.addLine("Turret target is locked field-centric at 45 deg.");
        telemetry.update();
    }

    @Override
    public void start() {
        follower.startTeleopDrive(false);
        turret.setFieldTarget(getCorrectedFieldTarget());
    }

    @Override
    public void loop() {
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

        double robotHeadingDeg = Math.toDegrees(follower.getHeading());
        double correctedFieldTarget = getCorrectedFieldTarget();
        turret.setFieldTarget(correctedFieldTarget);
        turret.update(robotHeadingDeg);

        telemetry.addLine("==== TURRET LOCKED 45 TEST ====");
        telemetry.addData("Wanted Field Target", lockedFieldTarget);
        telemetry.addData("Turret Field Offset", turretFieldOffset);
        telemetry.addData("Corrected Field Target", correctedFieldTarget);
        telemetry.addData("Robot Heading Deg", robotHeadingDeg);
        telemetry.addData("Slow Mode", slowMode);
        telemetry.addData("Follower Pose", follower.getPose());
        turret.telemetry(telemetry, robotHeadingDeg);
        telemetry.update();
    }

    @Override
    public void stop() {
        follower.setTeleOpDrive(0, 0, 0, true);
        turret.setManualPower(0);
    }

    private double getCorrectedFieldTarget() {
        return normalize(lockedFieldTarget + turretFieldOffset);
    }

    private double normalize(double angle) {
        angle %= 360.0;
        if (angle < 0) {
            angle += 360.0;
        }
        return angle;
    }
}
