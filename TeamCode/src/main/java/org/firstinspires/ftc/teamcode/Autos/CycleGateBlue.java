package org.firstinspires.ftc.teamcode.Autos;

import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.Path;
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


@Configurable
@Autonomous
public class CycleGateBlue extends CommandOpMode {

    public static boolean clearTurretHandoffOnInit = true;
    public static boolean useThroughBoreEncoderInAuto = false;
    public static boolean resyncTurretThroughBoreOnInit = true;
    public static boolean resyncTurretThroughBoreAtStart = true;
    public static boolean runShooterManualInAuto = true;
    public static boolean useAlternateTurretRelativeAngleInAuto = false;
    public static double autoTurretRelativeAngleDegrees = -47.5;
    public static double alternateAutoTurretRelativeAngleDegrees = -35.0;
    public static double autoShooterVelocityTicksPerSecond = 950;
    public static boolean setHoodServoPositionInAuto = true;
    public static double autoHoodServoPosition = 0.67;
    public static double scorePreloadMaxPower = 0.8;

    private Follower follower;
    private Outtake outtake;
    private Intake intake;
    private Turret turret;
    private DriveSubsystem drive;

    private Pose startingPose = new Pose(19.2, 114.7, Math.toRadians(180));
    private Pose Shoot = new Pose(51, 92);
    private Pose Spike1 = new Pose(30.4, 83.7);

    private Pose Spike2 = new Pose(24.7, 58.3);
    private Pose Spike2Control = new Pose(65.8, 60.3);

    private Pose Gate1 = new Pose(10.7,58.6);
    private Pose Gate_Control = new Pose(17.1, 48.9);

    private Pose Leave = new Pose(26.4, 83.7);

    private SequentialCommandGroup Cycle;

    private PathChain scorePreload, Get1, Get2, Get_Gate1, Leave_Gate1, Leeave;
    private Path Shoot_Spike1,Spiker1_Shoot,startingpose_shoot;
    @Override
    public void initialize() {
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(startingPose);
        outtake = new Outtake(hardwareMap);
        intake = new Intake(hardwareMap);
        Turret.useThroughBoreEncoder = useThroughBoreEncoderInAuto;
        if (clearTurretHandoffOnInit) {
            Turret.clearHandoff();
        }
        turret = new Turret(hardwareMap);
        if (useThroughBoreEncoderInAuto && resyncTurretThroughBoreOnInit) {
            turret.resyncThroughBoreFromAnalog();
        }
        drive = new DriveSubsystem(hardwareMap);


        scorePreload = follower.pathBuilder()
                .addPath(new BezierLine(startingPose, Shoot))
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .addParametricCallback(0.02, this::applyManualOuttakeSettings)
                .addParametricCallback(0.1, ()-> outtake.Clapita_Sus())
                .setBrakingStrength(2.5)
                .setBrakingStart(0.9)
                .setHeadingConstraint(0.069)
                .build();

        Get1 = follower.pathBuilder()
                .addPath(new BezierLine(Shoot, Spike1)).setBrakingStrength(2.5)
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .addParametricCallback(0.05, ()->outtake.Clapita_Jos())
                .addPath(new BezierLine(Spike1, Shoot)).setBrakingStrength(1.5)
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .addParametricCallback(0.8, ()-> intake.Stop())
                .addParametricCallback(0.9, ()-> outtake.Clapita_Sus())
                .setBrakingStart(0.95)
                .setHeadingConstraint(0.069)
                .build();

        Get2 = follower.pathBuilder()
                .addPath(new BezierCurve(Shoot, Spike2Control, Spike2)).setBrakingStrength(3)
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .addParametricCallback(0.05, ()-> outtake.Clapita_Jos())
                .addPath(new BezierLine(Spike2, Shoot)).setBrakingStrength(1.5)
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .addParametricCallback(0.5, ()-> intake.Stop())
                .addParametricCallback(0.9, ()-> outtake.Clapita_Sus())
                .setBrakingStart(0.95)
                .setHeadingConstraint(0.069)
                .build();

        Get_Gate1 = follower.pathBuilder()
                .addPath(new BezierCurve(Shoot,Gate_Control, Gate1))
                .setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(142), 0.1)
                .addParametricCallback(0.05, ()-> outtake.Clapita_Jos())
                .setBrakingStrength(1.3)
                .setBrakingStart(0.8)
                .build();

        Leave_Gate1 = follower.pathBuilder()
                .addPath(new BezierLine(Gate1, Shoot))
                .setLinearHeadingInterpolation(Math.toRadians(142), Math.toRadians(180), 0.3)
                .addParametricCallback(0.5, ()-> intake.Stop())
                .addParametricCallback(0.9, ()->outtake.Clapita_Sus())
                .setBrakingStrength(2.5)
                .setBrakingStart(0.95)
                .setHeadingConstraint(0.069)
                .build();

        Leeave = follower.pathBuilder()
                .addPath(new BezierLine(Shoot, Leave))
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .setBrakingStart(1)
                .setBrakingStrength(3)
                .build();





        schedule(new SequentialCommandGroup(
                new InstantCommand(()->{
                    if (useThroughBoreEncoderInAuto && resyncTurretThroughBoreAtStart) {
                        turret.resyncThroughBoreFromAnalog();
                        setInitialTurretRelativeTarget();
                    }
                }),
                new PedroFollowPath(follower, scorePreload),
                new InstantCommand(intake::Eat),
                new TimerCommand(200),
                new PedroFollowPath(follower, Get2),
                new InstantCommand(intake::Eat),
                new TimerCommand(200),
                new PedroFollowPath(follower,Get_Gate1),
                new PushIntoGateCommand(drive, 0.0, 0.12, 0.0, 200),
                new PushIntoGateCommand(drive, 0.0, 0.06, 0.0, 200),
                new PedroFollowPath(follower,Leave_Gate1),
                new InstantCommand(intake::Eat),
                new TimerCommand(200),
                new PedroFollowPath(follower,Get_Gate1),
                new PushIntoGateCommand(drive, 0.0, 0.12, 0.0, 200),//500
                new PushIntoGateCommand(drive, 0.0, 0.06, 0.0, 200),//600
                new PedroFollowPath(follower,Leave_Gate1),
                new InstantCommand(intake::Eat),
                new TimerCommand(200),
                new PedroFollowPath(follower,Get_Gate1),
                new PushIntoGateCommand(drive, 0.0, 0.12, 0.0, 200),
                new PushIntoGateCommand(drive, 0.0, 0.06, 0.0, 200),
                new PedroFollowPath(follower,Leave_Gate1),
                new InstantCommand(intake::Eat),
                new TimerCommand(200),
                new PedroFollowPath(follower,Get1),
                new InstantCommand(intake::Eat)
               // new TimerCommand(250),
                //new PedroFollowPath(follower, Leeave)
        ));
    }



    @Override
    public void run(){
        super.run();
        follower.update();

        double robotX = follower.getPose().getX();
        double robotY = follower.getPose().getY();
        double robotHeading = Math.toDegrees(follower.getPose().getHeading());

        turret.update(robotHeading);
        applyManualOuttakeSettings();


        telemetry.addData("Robot X", robotX);
        telemetry.addData("Robot Y", robotY);
        telemetry.addData("Robot Heading", robotHeading);
        telemetry.addData("Use Through Bore Auto", useThroughBoreEncoderInAuto);
        telemetry.addData("Run Shooter Manual Auto", runShooterManualInAuto);
        telemetry.addData("Use Alternate Turret Angle Auto", useAlternateTurretRelativeAngleInAuto);
        telemetry.addData("Auto Turret Relative Target", "%.1f", getSelectedTurretRelativeAngle());
        telemetry.addData("Auto Shooter Velocity", "%.1f ticks/s", autoShooterVelocityTicksPerSecond);
        telemetry.addData("Set Hood Servo Auto", setHoodServoPositionInAuto);
        telemetry.addData("Auto Hood Servo Position", "%.3f", autoHoodServoPosition);
        telemetry.addData("Score Preload Max Power", "%.2f", scorePreloadMaxPower);
        telemetry.addData("Turret Field Target", turret.getFieldTarget());

        turret.telemetry(telemetry, robotHeading);
        outtake.OuttakeData(telemetry);

        telemetry.update();

        telemetry.addData("path",follower.getCurrentPath());
    }

    private void setInitialTurretRelativeTarget() {
        turret.setRelativeTarget(getSelectedTurretRelativeAngle());
    }

    private double getSelectedTurretRelativeAngle() {
        return useAlternateTurretRelativeAngleInAuto
                ? alternateAutoTurretRelativeAngleDegrees
                : autoTurretRelativeAngleDegrees;
    }

    private void applyManualOuttakeSettings() {
        if (runShooterManualInAuto) {
            outtake.SetVelocity(autoShooterVelocityTicksPerSecond);
        }

        if (setHoodServoPositionInAuto) {
            outtake.SetHoodServoPosition(autoHoodServoPosition);
        }
    }

}
