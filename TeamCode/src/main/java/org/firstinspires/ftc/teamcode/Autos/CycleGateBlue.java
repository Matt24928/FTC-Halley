package org.firstinspires.ftc.teamcode.Autos;

import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.SubSystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.SubSystems.Intake;
import org.firstinspires.ftc.teamcode.SubSystems.Outtake;
import org.firstinspires.ftc.teamcode.SubSystems.PedroFollowPath;
import org.firstinspires.ftc.teamcode.SubSystems.PushIntoGateCommand;
import org.firstinspires.ftc.teamcode.SubSystems.TimerCommand;
import org.firstinspires.ftc.teamcode.SubSystems.Turret;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;


@Autonomous
public class CycleGateBlue extends CommandOpMode {

    private Follower follower;
    private Outtake outtake;
    private Intake intake;
    private Turret turret;
    private DriveSubsystem drive;

    private Pose startingPose = new Pose(19.2, 114.7, Math.toRadians(180));
    private Pose Shoot = new Pose(59.4, 83.6);
    private Pose Spike1 = new Pose(24.4, 83.7);

    private Pose Spike2 = new Pose(18.7, 56);
    private Pose Spike2Control = new Pose(65.8, 60.3);

    private Pose Gate1 = new Pose(11.5,64.4);//11.5 64.4
    private Pose Gate2 = new Pose(13,63.9);
    private Pose Gate3 = new Pose(10.9, 64.9);
    private Pose Gate4 = new Pose(9.9, 65.9);
    private Pose Gate_Control = new Pose(17.1, 48.9);

    private static final double TARGET_X = 11.1;
    private static final double TARGET_Y = 137.8;

    private SequentialCommandGroup Cycle;

    private PathChain scorePreload, Get1, Get2, Get_Gate1, Leave_Gate1,Leave_Gate2,Leave_Gate3,Get_Gate2,Get_Gate3, Get_Gate4, Leave_Gate4;
    @Override
    public void initialize() {
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(startingPose);
        outtake = new Outtake(hardwareMap);
        intake = new Intake(hardwareMap);
        turret = new Turret(hardwareMap);
        drive = new DriveSubsystem(hardwareMap);
        outtake.angler.setPosition(0.4);

        scorePreload = follower.pathBuilder()
                .addPath(new BezierLine(startingPose, Shoot))
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .addParametricCallback(0.02, ()->outtake.Shoot_Apr())
                .addParametricCallback(0.1, ()-> outtake.Clapita_Sus())
                .build();

        Get1 = follower.pathBuilder()
                .addPath(new BezierLine(Shoot, Spike1))
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .addParametricCallback(0.05, ()->outtake.Clapita_Jos())
                .addPath(new BezierLine(Spike1, Shoot))
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .addParametricCallback(0.8, ()-> intake.Stop())
                .addParametricCallback(0.9, ()-> outtake.Clapita_Sus())
                .build();

        Get2 = follower.pathBuilder()
                .addPath(new BezierCurve(Shoot, Spike2Control, Spike2))
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .addParametricCallback(0.05, ()-> outtake.Clapita_Jos())
                .addPath(new BezierLine(Spike2, Shoot))
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .addParametricCallback(0.5, ()-> intake.Stop())
                .addParametricCallback(0.9, ()-> outtake.Clapita_Sus())
                .build();

        Get_Gate1 = follower.pathBuilder()
                .addPath(new BezierCurve(Shoot,Gate_Control, Gate1))
                .setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(150), 0.1)
                .addParametricCallback(0.05, ()-> outtake.Clapita_Jos())
                .build();

        Leave_Gate1 = follower.pathBuilder()
                .addPath(new BezierLine(Gate1, Shoot))
                .setLinearHeadingInterpolation(Math.toRadians(150), Math.toRadians(180))
                .addParametricCallback(0.5, ()-> intake.Stop())
                .addParametricCallback(0.9, ()->outtake.Clapita_Sus())
                .build();

        Get_Gate2 = follower.pathBuilder()
                .addPath(new BezierCurve(Shoot,Gate_Control, Gate2))
                .setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(150), 0.1)
                .addParametricCallback(0.05, ()-> outtake.Clapita_Jos())
                .build();

        Leave_Gate2 = follower.pathBuilder()
                .addPath(new BezierLine(Gate2, Shoot))
                .setLinearHeadingInterpolation(Math.toRadians(150), Math.toRadians(180))
                .addParametricCallback(0.5, ()-> intake.Stop())
                .addParametricCallback(0.9, ()->outtake.Clapita_Sus())
                .build();

        Get_Gate3 = follower.pathBuilder()
                .addPath(new BezierCurve(Shoot,Gate_Control, Gate3))
                .setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(138))
                .addParametricCallback(0.05, ()-> outtake.Clapita_Jos())
                .build();

        Leave_Gate3 = follower.pathBuilder()
                .addPath(new BezierLine(Gate3, Shoot))
                .setLinearHeadingInterpolation(Math.toRadians(138), Math.toRadians(180))
                .addParametricCallback(0.5, ()-> intake.Stop())
                .addParametricCallback(0.9, ()->outtake.Clapita_Sus())
                .build();

        Get_Gate4 = follower.pathBuilder()
                .addPath(new BezierCurve(Shoot, Gate_Control, Gate4))
                .setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(138))
                .addParametricCallback(0.05, ()-> outtake.Clapita_Jos())
                .build();

        Leave_Gate4 = follower.pathBuilder()
                .addPath(new BezierLine(Gate4, Shoot))
                .setLinearHeadingInterpolation(Math.toRadians(138), Math.toRadians(180))
                .addParametricCallback(0.5, ()-> intake.Stop())
                .addParametricCallback(0.9, ()->outtake.Clapita_Sus())
                .build();




        schedule(new SequentialCommandGroup(
                new PedroFollowPath(follower, scorePreload),
                new InstantCommand(intake::Eat),
                new TimerCommand(400),
//                new PedroFollowPath(follower, Get2),
//                new InstantCommand(intake::Eat),
//                new TimerCommand(350),
                new PedroFollowPath(follower,Get_Gate1),
                new PushIntoGateCommand(drive, 0.0, 0.12, 0.0, 500),
                new PushIntoGateCommand(drive, 0.0, 0.06, 0.0, 1000),
                new PedroFollowPath(follower,Leave_Gate1),
                new InstantCommand(intake::Eat),
                new TimerCommand(350),
                new PedroFollowPath(follower,Get_Gate1),
                new PushIntoGateCommand(drive, 0.0, 0.12, 0.0, 500),
                new PushIntoGateCommand(drive, 0.0, 0.06, 0.0, 1000),
                new PedroFollowPath(follower,Leave_Gate1),
                new InstantCommand(intake::Eat),
                new TimerCommand(350)
//                new PedroFollowPath(follower,Get_Gate2),
//                new TimerCommand(1500),
//                new PedroFollowPath(follower,Leave_Gate2),
//                new InstantCommand(intake::Eat),
//                new TimerCommand(350)
//                new PedroFollowPath(follower,Get_Gate3),
//                new TimerCommand(1500),
//                new PedroFollowPath(follower,Leave_Gate3),
//                new InstantCommand(intake::Eat),
//                new TimerCommand(350),
//                new PedroFollowPath(follower,Get_Gate4),
//                new TimerCommand(1500),
//                new PedroFollowPath(follower,Leave_Gate4),
//                new InstantCommand(intake::Eat),
//                new TimerCommand(350),
//                new PedroFollowPath(follower,Get1),
//                new InstantCommand(intake::Eat)
        ));
    }



    @Override
    public void run(){
        super.run();
        follower.update();

        double robotX = follower.getPose().getX();
        double robotY = follower.getPose().getY();
        double robotHeading = Math.toDegrees(follower.getPose().getHeading());

        double targetAngle = calculateAngleToPoint(
                robotX,
                robotY,
                TARGET_X,
                TARGET_Y
        );

        turret.setFieldTarget(targetAngle);
        turret.update(robotHeading);

//        outtake.updateShootFromAnywhere(follower,turret);


        telemetry.addData("Robot X", robotX);
        telemetry.addData("Robot Y", robotY);
        telemetry.addData("Robot Heading", robotHeading);
        telemetry.addData("Turret Field Target", turret.getFieldTarget());

        turret.telemetry(telemetry, robotHeading);

        telemetry.update();

        telemetry.addData("path",follower.getCurrentPath());
    }

    private double calculateAngleToPoint(double robotX, double robotY, double targetX, double targetY) {
        double dx = targetX - robotX;
        double dy = targetY - robotY;

        double angle = Math.toDegrees(Math.atan2(dy, dx));

        return normalize(angle);
    }

    private double normalize(double angle) {
        angle %= 360;

        if (angle < 0) {
            angle += 360;
        }

        return angle;
    }


}
