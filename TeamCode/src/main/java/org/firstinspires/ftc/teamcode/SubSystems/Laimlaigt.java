package org.firstinspires.ftc.teamcode.SubSystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.field.FieldManager;
import com.bylazar.field.PanelsField;
import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import java.util.ArrayList;
import java.util.List;
@Configurable
public class Laimlaigt extends SubsystemBase {
    public Limelight3A limelight;

    double tx, ty, txOffset, tyOffset, XF, YF, DY, DX, camForwardOffsetIn, sideXTrimIn, sideYTrimIn;
    public static double H = 8.7566535433, CameraAngle = 79, camSidewaysOffset = 4.7637795276;
    LLResult result;

    private final FieldManager panelsField = PanelsField.INSTANCE.getField();

    private static final double CM_TO_IN = 1.0 / 2.54;

    public static double BALL_RADIUS_IN = 2.5;
    public static double BALL_OUTLINE_WIDTH = 1.2;

    public static double ROBOT_LENGTH_IN = 18.0;
    public static double ROBOT_WIDTH_IN = 27.0 * CM_TO_IN;
    public static double PIVOT_FROM_BACK_IN = 14.0 * CM_TO_IN;
    public static double PIVOT_MARK_RADIUS_IN = 0.8;
    public static double ROBOT_OUTLINE_WIDTH = 2.0;
    public static double PIVOT_OUTLINE_WIDTH = 1.0;
    public static double HEADING_LINE_EXTRA_IN = 2.0;

    public List<Pose> lastBallPoses = new ArrayList<>();
    public List<DetectedBall> lastDetectedBalls = new ArrayList<>();

    public static class DetectedBall {
        public final Pose pose;
        public final String className;

        public DetectedBall(Pose pose, String className) {
            this.pose = pose;
            this.className = className;
        }
    }

    private static class XY {
        public final double x;
        public final double y;

        public XY(double x, double y) {
            this.x = x;
            this.y = y;
        }
    }

    public Laimlaigt(HardwareMap hw) {
        limelight = hw.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.start();
        limelight.pipelineSwitch(0);

        panelsField.setOffsets(PanelsField.INSTANCE.getPresets().getPEDRO_PATHING());
    }

    @Override
    public void periodic() {
        result = limelight.getLatestResult();
    }

    public void GetResults() {
        result = limelight.getLatestResult();
        if (result == null || !result.isValid()) return;

        List<LLResultTypes.DetectorResult> detections = result.getDetectorResults();
        if (detections == null) return;

        for (LLResultTypes.DetectorResult detection : detections) {
            tx = detection.getTargetXDegrees();
            ty = detection.getTargetYDegrees();
            break;
        }
    }

    public boolean hasTarget() {
        return result != null && result.isValid();
    }

    public Pose computeArtefactPose_BLUE(Pose robot) {
        return computeArtefactPose_BLUE(robot, tx, ty);
    }

    private Pose computeArtefactPose_BLUE(Pose robot, double targetTx, double targetTy) {
        if (robot == null) return null;

        double robotHeading = robot.getHeading();
        double robotX = robot.getX();
        double robotY = robot.getY();

        double correctedTx = targetTx + txOffset;
        double correctedTy = targetTy + tyOffset;

        double localDY = H * Math.tan(Math.toRadians(CameraAngle + correctedTy));
        double localDX = localDY * Math.tan(Math.toRadians(correctedTx));

        DY = localDY;
        DX = localDX;

        double dxCam;
        double dyCam = localDY;

        if (localDX < 0) dxCam = Math.abs(localDX) - camSidewaysOffset;
        else dxCam = -localDX - camSidewaysOffset;

        double dxRobot = dxCam;
        double dyRobot = dyCam - camForwardOffsetIn;

        double dxField = -Math.sin(robotHeading) * dxRobot + Math.cos(robotHeading) * dyRobot;
        double dyField = Math.cos(robotHeading) * dxRobot + Math.sin(robotHeading) * dyRobot;

        XF = dxField;
        YF = dyField;

        double fieldX = robotX + dxField + sideXTrimIn;
        double fieldY = robotY + dyField + sideYTrimIn;

        if (fieldX < 3) fieldX = 3;

        return new Pose(fieldX, fieldY);
    }

    public List<DetectedBall> getDetectedBalls(Pose robot) {
        List<DetectedBall> balls = new ArrayList<>();
        List<Pose> posesOnly = new ArrayList<>();

        result = limelight.getLatestResult();
        if (robot == null || result == null || !result.isValid()) {
            lastDetectedBalls = balls;
            lastBallPoses = posesOnly;
            return balls;
        }

        List<LLResultTypes.DetectorResult> detections = result.getDetectorResults();
        if (detections == null || detections.isEmpty()) {
            lastDetectedBalls = balls;
            lastBallPoses = posesOnly;
            return balls;
        }

        boolean first = true;
        for (LLResultTypes.DetectorResult detection : detections) {
            double targetTx = detection.getTargetXDegrees();
            double targetTy = detection.getTargetYDegrees();

            if (first) {
                tx = targetTx;
                ty = targetTy;
                first = false;
            }

            Pose pose = computeArtefactPose_BLUE(robot, targetTx, targetTy);
            if (pose != null) {
                balls.add(new DetectedBall(pose, detection.getClassName()));
                posesOnly.add(pose);
            }
        }

        lastDetectedBalls = balls;
        lastBallPoses = posesOnly;
        return balls;
    }

    public List<Pose> getBallPoses(Pose robot) {
        List<Pose> poses = new ArrayList<>();
        List<DetectedBall> balls = getDetectedBalls(robot);

        for (DetectedBall ball : balls) {
            if (ball != null && ball.pose != null) {
                poses.add(ball.pose);
            }
        }

        lastBallPoses = poses;
        return poses;
    }

    private double halfRobotWidthIn() {
        return ROBOT_WIDTH_IN / 2.0;
    }

    private double pivotFromFrontIn() {
        return ROBOT_LENGTH_IN - PIVOT_FROM_BACK_IN;
    }

    private XY robotOffsetToFieldPoint(Pose robot, double forwardIn, double leftIn) {
        if (robot == null) return null;

        double h = robot.getHeading();
        double x = robot.getX() + forwardIn * Math.cos(h) - leftIn * Math.sin(h);
        double y = robot.getY() + forwardIn * Math.sin(h) + leftIn * Math.cos(h);

        return new XY(x, y);
    }

    private String colorFromClassName(String className) {
        if (className == null) return "white";

        String c = className.toLowerCase();
        if (c.contains("green")) return "green";
        if (c.contains("purple") || c.contains("violet")) return "purple";

        return "white";
    }

    private String outlineForFill(String fill) {
        if (fill == null) return "white";
        if (fill.equalsIgnoreCase("white")) return "black";
        return fill;
    }

    public void drawOnField(Pose robot) {
        if (robot == null) return;

        List<DetectedBall> balls = getDetectedBalls(robot);

        XY backLeft = robotOffsetToFieldPoint(robot, -PIVOT_FROM_BACK_IN, halfRobotWidthIn());
        XY frontLeft = robotOffsetToFieldPoint(robot, pivotFromFrontIn(), halfRobotWidthIn());
        XY frontRight = robotOffsetToFieldPoint(robot, pivotFromFrontIn(), -halfRobotWidthIn());
        XY backRight = robotOffsetToFieldPoint(robot, -PIVOT_FROM_BACK_IN, -halfRobotWidthIn());
        XY frontCenter = robotOffsetToFieldPoint(robot, pivotFromFrontIn() + HEADING_LINE_EXTRA_IN, 0.0);

        if (backLeft == null || frontLeft == null || frontRight == null || backRight == null || frontCenter == null) {
            return;
        }

        panelsField.setStyle("none", "lime", ROBOT_OUTLINE_WIDTH);

        panelsField.moveCursor(backLeft.x, backLeft.y);
        panelsField.line(frontLeft.x, frontLeft.y);

        panelsField.moveCursor(frontLeft.x, frontLeft.y);
        panelsField.line(frontRight.x, frontRight.y);

        panelsField.moveCursor(frontRight.x, frontRight.y);
        panelsField.line(backRight.x, backRight.y);

        panelsField.moveCursor(backRight.x, backRight.y);
        panelsField.line(backLeft.x, backLeft.y);

        panelsField.moveCursor(robot.getX(), robot.getY());
        panelsField.line(frontCenter.x, frontCenter.y);

        panelsField.setStyle("lime", "lime", PIVOT_OUTLINE_WIDTH);
        panelsField.moveCursor(robot.getX(), robot.getY());
        panelsField.circle(PIVOT_MARK_RADIUS_IN);

        for (DetectedBall ball : balls) {
            if (ball == null || ball.pose == null) continue;

            String fillColor = colorFromClassName(ball.className);
            String outlineColor = outlineForFill(fillColor);

            panelsField.setStyle(fillColor, outlineColor, BALL_OUTLINE_WIDTH);
            panelsField.moveCursor(ball.pose.getX(), ball.pose.getY());
            panelsField.circle(BALL_RADIUS_IN);
        }

        panelsField.update();
    }

    public void limelightswitchpipeline(){
        limelight.pipelineSwitch(6);
    }
}
