package org.firstinspires.ftc.teamcode.SubSystems;

import com.arcrobotics.ftclib.command.CommandBase;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.SubSystems.DriveSubsystem;


public class PushIntoGateCommand extends CommandBase {

    private final DriveSubsystem drive;
    private final ElapsedTime timer = new ElapsedTime();

    private final double strafe;
    private final double forward;
    private final double turn;
    private final double timeMs;

    public PushIntoGateCommand(
            DriveSubsystem drive,
            double strafe,
            double forward,
            double turn,
            double timeMs
    ) {
        this.drive = drive;
        this.strafe = strafe;
        this.forward = forward;
        this.turn = turn;
        this.timeMs = timeMs;

        addRequirements(drive);
    }

    @Override
    public void initialize() {
        timer.reset();
    }

    @Override
    public void execute() {
        drive.drive(strafe, forward, turn);
    }

    @Override
    public boolean isFinished() {
        return timer.milliseconds() >= timeMs;
    }

    @Override
    public void end(boolean interrupted) {
        drive.stop();
    }
}