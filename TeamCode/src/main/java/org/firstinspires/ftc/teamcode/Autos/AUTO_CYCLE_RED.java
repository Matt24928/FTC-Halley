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
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.SubSystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.SubSystems.Intake;
import org.firstinspires.ftc.teamcode.SubSystems.Outtake;
import org.firstinspires.ftc.teamcode.SubSystems.PedroFollowPath;
import org.firstinspires.ftc.teamcode.SubSystems.PushIntoGateCommand;
import org.firstinspires.ftc.teamcode.SubSystems.TimerCommand;
import org.firstinspires.ftc.teamcode.SubSystems.Turret;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import java.util.List;


@Configurable
@Autonomous
public class AUTO_CYCLE_RED extends CommandOpMode {

    public static boolean clearTurretHandoffOnInit = true;
    public static boolean useThroughBoreEncoderInAuto = false;
    public static boolean resyncTurretThroughBoreOnInit = true;
    public static boolean resyncTurretThroughBoreAtStart = true;
    public static boolean runShooterManualInAuto = true;
    public static double autoTurretToleranceDegrees = 3.5;
    public static double autoTurretRelativeAngleDegrees = 46;//51
    public static  double autoTurretRelativeAngleDegrees2 = 45.5;//48
    public static double finishAuto = 0;
    public static double autoShooterVelocityTicksPerSecond = 915;
    public static boolean setHoodServoPositionInAuto = true;
    public static double autoHoodServoPosition = 0.6;
    public static double scorePreloadMaxPower = 0.8;

    private Follower follower;
    private Outtake outtake;
    private Intake intake;
    private Turret turret;
    private DriveSubsystem drive;

    private Pose startingPose = new Pose(125.9, 114.73, Math.toRadians(0));//125, 114.7
    private Pose Shoot = new Pose(93, 92);
    private Pose Shoot2 = new Pose(84.8,78.5);
//    private Pose ControlShoot2 = new Pose(62.7,58.1);
    private Pose Spike1 = new Pose(116.3, 85);
    private  Pose Spike1Control = new Pose(98.8, 86.8);
    private Pose Touche_Gate = new Pose(18,74);

    private Pose Spike2 = new Pose(127, 60.3);
    private Pose Spike2Control = new Pose(95.08, 58.13);//65.8 60.3 //43.2 61.5

    private Pose Gate1 = new Pose(132.44,60.06);//131.5 62.6
    private Pose Gate2 = new Pose(133.5, 63.8);
    private Pose Gate_Control = new Pose(108.57, 48.1); //126.9, 48.9

    private Pose Leave = new Pose(115.6, 83.7);
    public static Pose lastpose;

    private SequentialCommandGroup Cycle;

    private PathChain scorePreload, Get1, Get2, Get_Gate1, Leave_Gate1, Leeave, Get_Gate2, Leave_Gate2;
    private Path Shoot_Spike1,Spiker1_Shoot,startingpose_shoot;
    private List<LynxModule> allHubs;

    @Override
    public void initialize() {
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(startingPose);
        outtake = new Outtake(hardwareMap);
        intake = new Intake(hardwareMap);
        allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule module : allHubs) {
            module.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        Turret.useThroughBoreEncoder = useThroughBoreEncoderInAuto;
        Turret.tolerance = autoTurretToleranceDegrees;

        if (clearTurretHandoffOnInit) {
            Turret.clearHandoff();
        }
        turret = new Turret(hardwareMap);
        if (useThroughBoreEncoderInAuto && resyncTurretThroughBoreOnInit) {
            turret.resyncThroughBoreFromAnalog();
        }
        setInitialTurretRelativeTarget();

        drive = new DriveSubsystem(hardwareMap);


        scorePreload = follower.pathBuilder()
                .addPath(new BezierLine(startingPose, Shoot2))
                .setConstantHeadingInterpolation(Math.toRadians(0))
                .addParametricCallback(0.02, this::applyManualOuttakeSettings)
                .addParametricCallback(0.1, ()-> outtake.Clapita_Sus())
                .addParametricCallback(0.85, ()-> intake.Eat())
                .setBrakingStrength(5)
                .setBrakingStart(0.6)
                .setHeadingConstraint(0.069)
                .build();

        Get1 = follower.pathBuilder()
                .addPath(new BezierCurve(Shoot2, Spike1Control, Spike1))
                .setConstantHeadingInterpolation(Math.toRadians(0))
                .addParametricCallback(0.2, ()->outtake.Clapita_Jos())
                .addPath(new BezierLine(Spike1, Shoot2))
                .setConstantHeadingInterpolation(Math.toRadians(0))
                .addParametricCallback(0.8, ()-> intake.Stop())
                .addParametricCallback(0.9, ()-> outtake.Clapita_Sus())
                .setBrakingStrength(5)
                .setBrakingStart(0.6)
                .setHeadingConstraint(0.069)
                .build();

        Get2 = follower.pathBuilder()
                .addPath(new BezierCurve(Shoot2, Spike2Control,Spike2))
                .setConstantHeadingInterpolation(Math.toRadians(0))
                .addParametricCallback(0.05, ()-> outtake.Clapita_Jos())
                .addPath(new BezierLine(Spike2, Shoot2))
                .setConstantHeadingInterpolation(Math.toRadians(0))
                .addParametricCallback(0.7, ()-> intake.Stop())
                .addParametricCallback(0.8, ()-> outtake.Clapita_Sus())
                .setHeadingConstraint(0.069)
                .build();

        Get_Gate1 = follower.pathBuilder()
                .addPath(new BezierCurve(Shoot2,Gate_Control, Gate1))
                .setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(33.4), 0.1)//33.4
                .addParametricCallback(0.4, ()-> outtake.Clapita_Jos())
                .setBrakingStrength(2)
                .build();

        Leave_Gate1 = follower.pathBuilder()
                .addPath(new BezierLine(Gate1,Shoot2))
                .setLinearHeadingInterpolation(Math.toRadians(33.4), Math.toRadians(0), 0.2)
                .addParametricCallback(0.8, ()-> intake.Stop())
                .addParametricCallback(0.8, ()->outtake.Clapita_Sus())
                .build();

//        Get_Gate2 = follower.pathBuilder()
//                .addPath(new BezierCurve(Shoot2, Gate_Control, Gate2))
//                .setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(36.38), 0.1)
//                .addParametricCallback(0.4, ()-> outtake.Clapita_Jos())
//                .build();
//
//        Leave_Gate2 = follower.pathBuilder()
//                .addPath(new BezierLine(Gate2,Shoot2))
//                .setLinearHeadingInterpolation(Math.toRadians(36.38), Math.toRadians(0), 0.2)
//                .addParametricCallback(0.5, ()-> intake.Stop())
//                .addParametricCallback(0.8, ()->outtake.Clapita_Sus())
//                .build();

        Leeave = follower.pathBuilder()
                .addPath(new BezierLine(Shoot2, Leave))
                .setConstantHeadingInterpolation(Math.toRadians(0))
                .addParametricCallback(0.02, ()->outtake.Clapita_Jos())
                .setBrakingStart(1)
                .setBrakingStrength(3)
                .build();

//        Cycle = new SequentialCommandGroup(
//                new PedroFollowPath(follower,Get_Gate1),
//                new PushIntoGateCommand(drive, 0.0, 0.12, 0.0, 200),//500
//                new PushIntoGateCommand(drive, 0.0, 0.06, 0.0, 200),//600
//                new PedroFollowPath(follower,Leave_Gate1),
////                new InstantCommand(intake::Eat),
//                new TimerCommand(200)
//        );



        schedule(new SequentialCommandGroup(
                new InstantCommand(()->{
                    if (useThroughBoreEncoderInAuto && resyncTurretThroughBoreAtStart) {
                        turret.resyncThroughBoreFromAnalog();
                    }
                    setInitialTurretRelativeTarget();
                }),
                new PedroFollowPath(follower, scorePreload),
//                new InstantCommand(intake::Eat),
//                new TimerCommand(175),
//                new PedroFollowPath(follower, Get1),
//                new InstantCommand(intake::Eat),
//                new TimerCommand(200),
//                new InstantCommand(()-> { setInitialTurretRelativeTarget2(); }),
                new PedroFollowPath(follower,Get2, 0.8),
                new InstantCommand(intake::Eat),
                new TimerCommand(250),
                new PedroFollowPath(follower,Get_Gate1),
                new PushIntoGateCommand(drive, 0.0, 0.12, 0.0, 600),//500
                new PushIntoGateCommand(drive, 0.0, 0.06, 0.0, 600),//600
                new PedroFollowPath(follower,Leave_Gate1),
                new InstantCommand(intake::Eat),
                new TimerCommand(300),
                new PedroFollowPath(follower,Get_Gate1),
                new PushIntoGateCommand(drive, 0.0, 0.12, 0.0, 600),
                new PushIntoGateCommand(drive, 0.0, 0.06, 0.0, 600),
                new PedroFollowPath(follower,Leave_Gate1),
                new InstantCommand(intake::Eat),
                new TimerCommand(300),
                new PedroFollowPath(follower,Get_Gate1),
                new PushIntoGateCommand(drive, 0.0, 0.12, 0.0, 600),
                new PushIntoGateCommand(drive, 0.0, 0.06, 0.0, 600),
                new PedroFollowPath(follower,Leave_Gate1),
                new InstantCommand(intake::Eat),
                new TimerCommand(300),
                new PedroFollowPath(follower,Get1),
                new InstantCommand(intake::Eat),
//                new PedroFollowPath(follower,Get_Gate1),
//                new PushIntoGateCommand(drive, 0.0, 0.12, 0.0, 175),
//                new PushIntoGateCommand(drive, 0.0, 0.06, 0.0, 200),
//                new PedroFollowPath(follower,Leave_Gate1),
//                new InstantCommand(intake::Eat),
                new TimerCommand(400),
                new InstantCommand( ()->{setInitialTurretRelativeTarget3();}),
                new PedroFollowPath(follower, Leeave)
        ));
    }


    @Override
    public void runOpMode() throws InterruptedException {
        initialize();

        while (!isStarted() && !isStopRequested()) {
            updateTurretBeforeStart();
            idle();
        }

        while (!isStopRequested() && opModeIsActive()) {
            run();
            idle();
        }

        reset();
    }

    private void updateTurretBeforeStart() {
        double robotHeading = Math.toDegrees(follower.getPose().getHeading());

        turret.update(robotHeading);

        telemetry.addData("Init Turret Target", "%.1f", getSelectedTurretRelativeAngle());
        telemetry.addData("Init Turret Relative", "%.1f", turret.getRelativeAngle());
        telemetry.addData("Init Turret Error", "%.1f", turret.getRelativeTarget() - turret.getRelativeAngle());
        telemetry.update();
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

        lastpose = follower.getPose();


        telemetry.addData("Robot X", robotX);
        telemetry.addData("Robot Y", robotY);
        telemetry.addData("Robot Heading", robotHeading);
        telemetry.addData("Use Through Bore Auto", useThroughBoreEncoderInAuto);
        telemetry.addData("Run Shooter Manual Auto", runShooterManualInAuto);
        telemetry.addData("Auto Turret Tolerance", "%.2f deg", autoTurretToleranceDegrees);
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

    private void setInitialTurretRelativeTarget2() {
        turret.setRelativeTarget(getSelectedTurretRelativeAngle2());
    }

    private void setInitialTurretRelativeTarget3() {
        turret.setRelativeTarget(finishAuto);
    }

    private double getSelectedTurretRelativeAngle() {
        return autoTurretRelativeAngleDegrees;
    }

    private double getSelectedTurretRelativeAngle2() {
        return autoTurretRelativeAngleDegrees2;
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

