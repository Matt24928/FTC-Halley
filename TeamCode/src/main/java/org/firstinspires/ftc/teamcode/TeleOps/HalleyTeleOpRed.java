package org.firstinspires.ftc.teamcode.TeleOps;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.SubSystems.OuttakeConstants;

@Configurable
@TeleOp(name = "Halley TeleOp Red")
public class HalleyTeleOpRed extends HalleyTeleOp {

    @Override
    protected Pose getTargetGoalPose() {
        return OuttakeConstants.GOAL_POS_RED;
    }

    @Override
    protected Pose getTargetGoalPose(Pose robotPose) {
        if (robotPose.getY() < OuttakeConstants.FAR_BLUE_GOAL_Y_THRESHOLD) {
            return OuttakeConstants.FAR_GOAL_POSE_RED;
        }

        return OuttakeConstants.GOAL_POS_RED;
    }

    @Override
    protected String getAllianceName() {
        return "RED";
    }
}
