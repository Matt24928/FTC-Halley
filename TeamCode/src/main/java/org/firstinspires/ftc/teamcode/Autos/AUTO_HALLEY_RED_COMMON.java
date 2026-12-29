package org.firstinspires.ftc.teamcode.Autos;

import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.SubSystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.SubSystems.Intake;
import org.firstinspires.ftc.teamcode.SubSystems.Laimlaigt;
import org.firstinspires.ftc.teamcode.SubSystems.Outtake;
import org.firstinspires.ftc.teamcode.SubSystems.PedroFollowPath;
import org.firstinspires.ftc.teamcode.SubSystems.TimerCommand;
import org.firstinspires.ftc.teamcode.SubSystems.Turret;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import java.util.List;
@Configurable
@Autonomous
public class AUTO_HALLEY_RED_COMMON extends CommandOpMode {

    public static boolean clearTurretHandoffOnInit = true;
    public static boolean useThroughBoreEncoderInAuto = false;
    public static boolean resyncTurretThroughBoreOnInit = true;
    public static boolean resyncTurretThroughBoreAtStart = true;
    public static boolean runShooterManualInAuto = true;
    public static double autoTurretToleranceDegrees = 2;
    public static double autoTurretRelativeAngleDegrees = -96.5;//48.5
    public static  double autoTurretRelativeAngleDegrees2 = -48.8;//51.2
    public static double autoShooterVelocityTicksPerSecond = 1055;
    public static boolean setHoodServoPositionInAuto = true;
    public static double autoHoodServoPosition = 0.66;
    public static double scorePreloadMaxPower = 0.8;
    public static double finishAuto = 0;

    private Follower follower;
    private Outtake outtake;
    private Intake intake;
    private Turret turret;
    private Laimlaigt vision;
    private DriveSubsystem drive;
    private ElapsedTime blocked;

    private Pose startingPose = new Pose(90.8, 0, Math.toRadians(0));//90.8 7.6
    private Pose Shoot = new Pose(85, -19.7);
    private Pose Spike = new Pose(118, 29);
    private Pose Spike_Mirror = new Pose(120, -36);

    private Pose SpikeControl_Mirror = new Pose(84.7, -37.3);
    private  Pose SpikeControl = new Pose(84.7, 37.3);

    private Pose  Corner = new Pose(134.7,10.3);

    private Pose Stalk = new Pose(100, -6.7);
    private Pose ArtefactPose;
    private Pose Leave = new Pose(115, 9.9);

    private boolean I_got_out, reset = true, iesit = true;

    private SequentialCommandGroup Cycle;

    private PathChain scorePreload, GetSpike, Get_Corner, Go_Stalk, GoGetArtefact, GoShoot, GoStalk, GoStalk1, PLeaca, GetSpikeMirrored;
    private List<LynxModule> allHubs;

    private ElapsedTime Countdown, AutoTimer;
    public enum AutoState {
        IDLE,
        WAITING,
        STALKING,
        GETTING_ARTEFACT,
        GOT_ARTEFACT,
        GOING_TO_SHOOT,
        STILL_SHOOTING,
        SHOOTING,
        SHOT,
        GOING_TO_STALK;

    }
    AutoState autoState = AutoState.IDLE;
    public static Pose lastpose;

    @Override
    public void initialize(){

        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(startingPose);
        outtake = new Outtake(hardwareMap);
        intake = new Intake(hardwareMap);
        allHubs = hardwareMap.getAll(LynxModule.class);
        Countdown = new ElapsedTime();
        AutoTimer = new ElapsedTime();
        blocked = new ElapsedTime();
        vision = new Laimlaigt(hardwareMap);
        vision.limelightswitchpipeline();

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
                .addPath(new BezierLine(startingPose, Shoot))
                .setConstantHeadingInterpolation(Math.toRadians(0))
                .addParametricCallback(0.02, this::applyManualOuttakeSettings)
                .addParametricCallback(0.1, ()-> outtake.Clapita_Sus())
                .setBrakingStrength(5)
                .setBrakingStart(0.6)
                .setHeadingConstraint(0.069)
                .build();

        GetSpike = follower.pathBuilder()
                .addPath(new BezierCurve(Shoot, SpikeControl, Spike))
                .setConstantHeadingInterpolation(Math.toRadians(0))
                .addParametricCallback(0.2, ()->outtake.Clapita_Jos())
                .addPath(new BezierLine(Spike, Shoot))
                .setConstantHeadingInterpolation(Math.toRadians(0))
                .addParametricCallback(0.8, ()-> intake.Stop())
                .addParametricCallback(0.9, ()-> outtake.Clapita_Sus())
                .setHeadingConstraint(0.069)
                .build();

        GetSpikeMirrored = follower.pathBuilder()
                .addPath(new BezierCurve(Shoot, SpikeControl_Mirror, Spike_Mirror))
                .setConstantHeadingInterpolation(Math.toRadians(0))
                .addParametricCallback(0.2, ()->outtake.Clapita_Jos())
                .addPath(new BezierLine(Spike_Mirror, Shoot))
                .setConstantHeadingInterpolation(Math.toRadians(0))
                .addParametricCallback(0.8, ()-> intake.Stop())
                .addParametricCallback(0.9, ()-> outtake.Clapita_Sus())
                .setHeadingConstraint(0.069)
                .build();


        Get_Corner = follower.pathBuilder()
                .addPath(new BezierLine(Shoot, Corner))
                .setConstantHeadingInterpolation(Math.toRadians(0))
                .addParametricCallback(0.05, ()-> outtake.Clapita_Jos())
                .addPath(new BezierLine(Corner, Shoot))
                .setConstantHeadingInterpolation(Math.toRadians(0))
                .addParametricCallback(0.8, ()-> intake.Stop())
                .addParametricCallback(0.9, ()-> outtake.Clapita_Sus())
                .setBrakingStrength(2)
                .setBrakingStart(0.6)
                .setHeadingConstraint(0.069)
                .build();


        Go_Stalk = follower.pathBuilder()
                .addPath(new BezierLine(Shoot, Stalk))
                .addParametricCallback(0.8,()->{AutoTimer.reset();})
                .addParametricCallback(0.5,()->{intake.Stop();})
                .addParametricCallback(0.4, () -> outtake.Clapita_Jos())
                .addParametricCallback(0.95, ()->{vision.limelight.start();})
                .setConstantHeadingInterpolation(Math.toRadians(0))
                .setBrakingStart(1)
                .setBrakingStrength(1.5)
                .build();


        schedule(new SequentialCommandGroup(
                new InstantCommand(()->{
                    if (useThroughBoreEncoderInAuto && resyncTurretThroughBoreAtStart) {
                        turret.resyncThroughBoreFromAnalog();
                    }
                    setInitialTurretRelativeTarget();
                }),
                new PedroFollowPath(follower, scorePreload),
                new TimerCommand(800),
                new InstantCommand(intake::Eat),
                new TimerCommand(300),
                new PedroFollowPath(follower,GetSpike),
                new TimerCommand(200),
                new InstantCommand(intake::Eat),
                new TimerCommand(300),
                new PedroFollowPath(follower,GetSpikeMirrored),
                new TimerCommand(200),
                new InstantCommand(intake::Eat),
                new TimerCommand(300),
                new PedroFollowPath(follower, Get_Corner),
                new TimerCommand(200),
                new InstantCommand(intake::Eat),
                new TimerCommand(300),
                new PedroFollowPath(follower, Go_Stalk),
                new InstantCommand(()->{autoState = AutoState.WAITING;}),
                new InstantCommand(()->{AutoTimer.reset();})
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

    public void UpdateArtefactPose(){
        Pose detectedArtefactPose = vision.computeArtefactPose_BLUE(follower.getPose());
        if (detectedArtefactPose == null) {
            return;
        }

        ArtefactPose = detectedArtefactPose;
        GoGetArtefact = follower.pathBuilder()
                .addPath(new BezierLine(follower.getPose(),ArtefactPose))
                .setConstantHeadingInterpolation(Math.toRadians(0))
                .addParametricCallback(0.01,()-> {intake.Eat();})

//                .addPath(new BezierLine(ArtefactPose,Go_To_HalfTunnel))
//                .setConstantHeadingInterpolation(Math.toRadians(-90))
                .addParametricCallback(0.9,()->{autoState = AutoState.GOT_ARTEFACT;})
                .setBrakingStrength(2.5)
                .build();
    }

    public void BuildPaths(){
        GoShoot = follower.pathBuilder()
                .addPath(new BezierLine(ArtefactPose,Shoot))
                .setConstantHeadingInterpolation(Math.toRadians(0))
                .addParametricCallback(0.7,()->{intake.Stop();})
                .addParametricCallback(0.8,()->{outtake.Clapita_Sus();})
                .addParametricCallback(0.9, ()->{autoState = AutoState.SHOOTING;})
                .build();

        PLeaca = follower.pathBuilder()
                .addPath(new BezierLine(follower.getPose(), Leave))
                .setConstantHeadingInterpolation(Math.toRadians(0))
                .addParametricCallback(0.01, ()-> outtake.Clapita_Jos())
                .build();

        GoStalk1 = follower.pathBuilder()
                .addPath(new BezierLine(Shoot, Stalk))
                .setConstantHeadingInterpolation(Math.toRadians(0))
                .addParametricCallback(0.8,()->{AutoTimer.reset();})
                .addParametricCallback(0.5,()->{intake.Stop();})
                .addParametricCallback(0.4, () -> outtake.Clapita_Jos())
                .addParametricCallback(0.95, ()->{vision.limelight.start();})
                .setBrakingStart(1)
                .setBrakingStrength(3)
                .build();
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
        vision.periodic();
        vision.GetResults();

        double robotX = follower.getPose().getX();
        double robotY = follower.getPose().getY();
        double robotHeading = Math.toDegrees(follower.getPose().getHeading());

        lastpose = follower.getPose();

        turret.update(robotHeading);
        applyManualOuttakeSettings();

        if(reset)  {
            Countdown.reset();
            reset = false;
        }

        if(blocked.seconds() > 1.5 && autoState == AutoState.GETTING_ARTEFACT && I_got_out) {
            I_got_out = false;
            autoState = AutoState.GOING_TO_SHOOT;
        }

        if(Countdown.seconds()<29) {
            switch (autoState) {
                case IDLE:
                    break;
                case WAITING: {
                    if (vision.hasTarget() && AutoTimer.seconds() > 0.2) {
                        UpdateArtefactPose();
                        vision.limelight.stop();
                        autoState = AutoState.STALKING;

                    }
//                if(AutoTimer.seconds()>5){
//
//                }
                    break;
                }
                case STALKING: {
                    if (ArtefactPose != null) {
                        blocked.reset();
                        I_got_out = true;
                        follower.followPath(GoGetArtefact);
                    }
                    autoState = AutoState.GETTING_ARTEFACT;
                    break;
                }
                case GETTING_ARTEFACT:
                    AutoTimer.reset(); // ia stai ca am gasit ceva si pt case ul asta :)))
                    //in teorie nu ar trebui sa existe case-ul asta dar daca e deja facut :))
                    break;
                case GOT_ARTEFACT: {
                    if (AutoTimer.seconds() > 0.2) {
                        autoState = AutoState.GOING_TO_SHOOT;
                    }
                    break;
                }
                case GOING_TO_SHOOT: {
                    AutoTimer.reset();
                    BuildPaths();
                    follower.followPath(GoShoot);
                    autoState = AutoState.STILL_SHOOTING;
                    break;
                }
                case STILL_SHOOTING: {
                    AutoTimer.reset();
                    break;
                }
                case SHOOTING: {
                    if (AutoTimer.seconds() > 0.5) {
                        intake.Eat();
                    }
                    if (AutoTimer.seconds() > 0.8) {
                        autoState = AutoState.SHOT;
                    }
                    break;
                }
                case SHOT: {
                    follower.followPath(GoStalk1);
                    autoState = AutoState.GOING_TO_STALK;
                    break;
                }
                case GOING_TO_STALK: {
                    if (!follower.isBusy()) {
                        autoState = AutoState.WAITING;
                        AutoTimer.reset();
                    }
                }
            }

        }

//        if(Countdown.seconds() > 28 && iesit) {
//            BuildPaths();
//            follower.followPath(PLeaca);
//            setInitialTurretRelativeTarget3();
//            iesit = false;
//            vision.limelight.stop();
//        }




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

    private double getSelectedTurretRelativeAngle() {
        return autoTurretRelativeAngleDegrees;
    }

    private double getSelectedTurretRelativeAngle2() {
        return autoTurretRelativeAngleDegrees2;
    }
    private void setInitialTurretRelativeTarget3() {
        turret.setRelativeTarget(finishAuto);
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

