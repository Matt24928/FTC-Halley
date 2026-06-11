package org.firstinspires.ftc.teamcode.SubSystems;

import com.arcrobotics.ftclib.command.CommandBase;
import com.pedropathing.follower.Follower;
import com.pedropathing.paths.PathChain;

public class PedroFollowPath extends CommandBase {

    private final Follower follower;
    private final PathChain path;
    private final double maxPower;
    private final boolean holdEnd;

    public PedroFollowPath(Follower follower, PathChain path) {
        this(follower, path, 1.0, true);
    }

    public PedroFollowPath(Follower follower, PathChain path, double maxPower) {
        this(follower, path, maxPower, true);
    }

    public PedroFollowPath(Follower follower, PathChain path, double maxPower, boolean holdEnd) {
        this.follower = follower;
        this.path = path;
        this.maxPower = Math.max(0.0, Math.min(1.0, maxPower));
        this.holdEnd = holdEnd;
    }

    @Override
    public void initialize() {
        follower.followPath(path, maxPower, holdEnd);
    }

    @Override
    public boolean isFinished() {
        return !follower.isBusy();
    }
}
