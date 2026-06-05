package org.firstinspires.ftc.teamcode.Autos;

import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;

import org.firstinspires.ftc.teamcode.SubSystems.Intake;
import org.firstinspires.ftc.teamcode.SubSystems.Outtake;
import org.firstinspires.ftc.teamcode.SubSystems.PedroFollowPath;
import org.firstinspires.ftc.teamcode.SubSystems.TimerCommand;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

public class CycleGateBlue extends CommandOpMode {

    private Follower follower;
    private Outtake outtake;
    private Intake intake;

    private Pose startingPose = new Pose(18.4, 123.4, Math.toRadians(180));
    private Pose Shoot = new Pose(59.4, 83.6);
    private Pose Spike1 = new Pose(18.4, 83.7);

    private Pose Spike2 = new Pose(15.7, 59.9);
    private Pose Spike2Control = new Pose(65.8, 60.3);

    private Pose Gate = new Pose(8.1,63.4);

    private PathChain scorePreload, Get1, Get2, Get_Gate;
    @Override
    public void initialize() {
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(startingPose);
        outtake = new Outtake(hardwareMap);
        intake = new Intake(hardwareMap);
        outtake.angler.setPosition(0.3);

        scorePreload = follower.pathBuilder()
                .addPath(new BezierLine(startingPose, Shoot))
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .addParametricCallback(0.05, ()-> outtake.Shoot_Apr())
                .addParametricCallback(0.1, ()-> outtake.Clapita_Sus())
                .build();

        Get1 = follower.pathBuilder()
                .addPath(new BezierLine(Shoot, Spike1))
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .addParametricCallback(0.1, ()-> intake.Eat())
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
                .addParametricCallback(0.1, ()-> intake.Eat())
                .addPath(new BezierLine(Spike2, Shoot))
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .addParametricCallback(0.8, ()-> intake.Stop())
                .addParametricCallback(0.9, ()-> outtake.Clapita_Sus())
                .build();

        Get_Gate = follower.pathBuilder()
                .addPath(new BezierLine(Shoot, Gate))
                .setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(130))
                .addParametricCallback(0.05, ()-> outtake.Clapita_Jos())
                .addParametricCallback(0.1, ()-> intake.Eat())
                .build();

        schedule(new SequentialCommandGroup(
                new PedroFollowPath(follower, scorePreload),
                new TimerCommand(250),
                new PedroFollowPath(follower, Get1),
                new TimerCommand(250),
                new PedroFollowPath(follower, Get2),
                new TimerCommand(250),
                new PedroFollowPath(follower, Get_Gate),
                new TimerCommand(2500)
        ));
    }

    @Override
    public void run(){
        super.run();
        follower.update();

        telemetry.addData("path",follower.getCurrentPath());
    }


}
