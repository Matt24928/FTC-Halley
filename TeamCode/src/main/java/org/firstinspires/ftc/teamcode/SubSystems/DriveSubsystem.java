package org.firstinspires.ftc.teamcode.SubSystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public class DriveSubsystem extends SubsystemBase {

    private final double maxAngularVelocity = 0;
    private final double maxVoltage = 13.4;

    private final DcMotorEx fl;
    private final DcMotorEx fr;
    private final DcMotorEx bl;
    private final DcMotorEx br;

    private final IMU imu;
    private final VoltageSensor batteryVoltageSensor;

    public ElapsedTime timer = new ElapsedTime();
    public double desiredHeading;

    public DriveSubsystem(HardwareMap hardwareMap) {
        batteryVoltageSensor = hardwareMap.voltageSensor.iterator().next();

        imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters parameters = new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP));
        imu.initialize(parameters);
        imu.resetYaw();

        fl = hardwareMap.get(DcMotorEx.class, "motor_lf");
        bl = hardwareMap.get(DcMotorEx.class, "motor_lb");
        fr = hardwareMap.get(DcMotorEx.class, "motor_rf");
        br = hardwareMap.get(DcMotorEx.class, "motor_rb");

        fl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        bl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        fr.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        br.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        fl.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        bl.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        fr.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        br.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        fl.setDirection(DcMotorSimple.Direction.REVERSE);
        bl.setDirection(DcMotorSimple.Direction.REVERSE);
        fr.setDirection(DcMotorSimple.Direction.FORWARD);
        br.setDirection(DcMotorSimple.Direction.FORWARD);
    }

    public double getHeadingDegrees() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }

    public double getHeadingRadians() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
    }

    public void brake() {
        fl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        bl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        fr.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        br.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void drive(double strafe, double fwd, double rot) {
        desiredHeading += batteryVoltageSensor.getVoltage()
                * maxAngularVelocity / maxVoltage
                * rot
                * timer.seconds();

        double denominator = Math.max(Math.abs(fwd) + Math.abs(strafe) + Math.abs(rot), 1.0);

        double frontLeftPower = (fwd + strafe + rot) / denominator;
        double frontRightPower = (fwd - strafe - rot) / denominator;
        double backLeftPower = (fwd - strafe + rot) / denominator;
        double backRightPower = (fwd + strafe - rot) / denominator;

        fl.setPower(Range.clip(frontLeftPower, -1.0, 1.0));
        fr.setPower(Range.clip(frontRightPower, -1.0, 1.0));
        bl.setPower(Range.clip(backLeftPower, -1.0, 1.0));
        br.setPower(Range.clip(backRightPower, -1.0, 1.0));

        timer.reset();
    }

    public void stop() {
        drive(0.0, 0.0, 0.0);
    }}
