package org.firstinspires.ftc.teamcode.SubSystems;

import android.annotation.SuppressLint;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.util.ElapsedTime;

public class RTPAxon {

    private final CRServo servo;
    private final AnalogInput encoder;

    // mechanical encoder zero
    /**
     *
     */
    private final double encoderOffset;
    private double encoderMinVoltage = 0.0;
    private double encoderMaxVoltage = 3.3;
    private double encoderScale = 1.0;

    private boolean reverseServo = false;
    private boolean reverseEncoder = false;
    private boolean rtpEnabled = true;

    private double currentAngle;
    private double previousAngle;

    // continuous tracking
    private double totalRotation;

    // target
    private double targetRotation;
    private double gearRatio;

    // power
    private double power = 0;
    private double maxPower = 0.3;

    // PID
    private double kP = 0.006;
    private double kI = 0.0;
    private double kD = 0.00005;

    private double integralSum = 0;
    private double lastError = 0;

    private double integralLimit = 100;

    // IMPORTANT
    private double tolerance = 3.0;

    private final ElapsedTime timer = new ElapsedTime();

    // ------------------------------------------------

    public RTPAxon(
            CRServo servo,
            AnalogInput encoder,
            double encoderOffset
    ) {
        this(servo, encoder, encoderOffset, 3.3);
    }

    public RTPAxon(
            CRServo servo,
            AnalogInput encoder,
            double encoderOffset,
            double encoderMaxVoltage
    ) {
        this(servo, encoder, encoderOffset, 0.0, encoderMaxVoltage);
    }

    public RTPAxon(
            CRServo servo,
            AnalogInput encoder,
            double encoderOffset,
            double encoderMinVoltage,
            double encoderMaxVoltage
    ) {

        this.servo = servo;
        this.encoder = encoder;
        this.encoderOffset = encoderOffset;
        setEncoderVoltageRange(encoderMinVoltage, encoderMaxVoltage);

        servo.setPower(0);

        try {
            Thread.sleep(100);
        } catch (InterruptedException ignored) {}

        currentAngle = getRawAngle();
        previousAngle = currentAngle;

        totalRotation = wrap(currentAngle) * encoderScale;
        targetRotation = totalRotation;

        timer.reset();
    }

    // ------------------------------------------------

    public void reverseServo(boolean reverse) {
        reverseServo = reverse;
    }

    public void reverseEncoder(boolean reverse) {
        reverseEncoder = reverse;
    }

    public void setPID(double p, double i, double d) {

        kP = p;
        kI = i;
        kD = d;
    }

    public void setMaxPower(double maxPower) {
        this.maxPower = Math.abs(maxPower);
    }

    public void setTolerance(double tolerance) {
        this.tolerance = tolerance;
    }

    public void setRtpEnabled(boolean enabled) {

        rtpEnabled = enabled;

        if (enabled) {
            resetPID();
        }
    }

    public void setEncoderMaxVoltage(double encoderMaxVoltage) {
        if (encoderMaxVoltage > 0) {
            this.encoderMaxVoltage = encoderMaxVoltage;
        }
    }

    public void setEncoderVoltageRange(double encoderMinVoltage, double encoderMaxVoltage) {
        if (encoderMaxVoltage > encoderMinVoltage) {
            this.encoderMinVoltage = encoderMinVoltage;
            this.encoderMaxVoltage = encoderMaxVoltage;
        }
    }

    public void setEncoderScale(double encoderScale) {
        if (encoderScale > 0) {
            this.encoderScale = encoderScale;
            totalRotation = wrap(currentAngle) * encoderScale;
            targetRotation = totalRotation;
        }
    }

    // ------------------------------------------------

    /**
     *
     * @return current servo angle in [0, 360]
     */
    public double getRawAngle() {

        double angle = getEncoderAngle();

        if (reverseEncoder) {
            angle = 360.0 - angle;
        }

        angle -= encoderOffset;

        return normalize(angle);
    }

    public double getEncoderAngle() {
        double voltage = Math.max(
                encoderMinVoltage,
                Math.min(encoderMaxVoltage, encoder.getVoltage())
        );

        return normalize(
                ((voltage - encoderMinVoltage) /
                        (encoderMaxVoltage - encoderMinVoltage)) * 360.0
        );
    }

    public double getPosition() {
        return totalRotation;
    }

    public double getTargetRotation() {
        return targetRotation;
    }

    public void setTargetRotation(double target) {

        // IMPORTANT:
        // NO resetPID() here

        targetRotation = target;
    }

    public boolean atTarget() {

        double error =
                targetRotation - getPosition();

        return Math.abs(error) < tolerance;
    }

    // ------------------------------------------------

    public void setPower(double power) {

        power = Math.max(
                -maxPower,
                Math.min(maxPower, power)
        );

        // REAL deadzone
        if (Math.abs(power) < 0.04) {
            power = 0;
        }

        this.power = power;

        if (reverseServo) {
            servo.setPower(-power);
        } else {
            servo.setPower(power);
        }
    }

    public double getPower() {
        return power;
    }

    // ------------------------------------------------

    public synchronized void update() {

        // ---------- POSITION TRACKING ----------

        currentAngle = getRawAngle();

        double delta = wrap(currentAngle - previousAngle);

        totalRotation += delta * encoderScale;

        previousAngle = currentAngle;

        // ---------- RTP ----------

        if (!rtpEnabled) {
            return;
        }

        double dt = timer.seconds();
        timer.reset();

        if (dt <= 0 || dt > 0.5) {
            return;
        }

        double error =
                targetRotation - getPosition();

        // stop near target
        if (Math.abs(error) < tolerance) {

            setPower(0);

            // bleed integral
            integralSum *= 0.9;

            return;
        }

        // ---------- PID ----------

        integralSum += error * dt;

        integralSum = Math.max(
                -integralLimit,
                Math.min(integralLimit, integralSum)
        );

        double derivative =
                (error - lastError) / dt;

        lastError = error;

        double output =
                (kP * error) +
                        (kI * integralSum) +
                        (kD * derivative);

        output = Math.max(
                -maxPower,
                Math.min(maxPower, output)
        );

        setPower(output);
    }

    // ------------------------------------------------

    public void resetPID() {

        integralSum = 0;
        lastError = 0;

        timer.reset();
    }

    // ------------------------------------------------

    /**
     *
     * @param angle
     * @return  angle in [0, 360]
     */
    private double normalize(double angle) {

        angle %= (360);

        if (angle < 0) {
            angle += (360);
        }

        return angle;
    }

    /**
     *
     * @param angle
     * @return shortest path rotationally
     */
    private double wrap(double angle) {

        while (angle > 180) {
            angle -= 360;
        }

        while (angle < -180) {
            angle += 360;
        }

        return angle;
    }

    // ------------------------------------------------

    @SuppressLint("DefaultLocale")
    public String telemetry() {

        double error =
                targetRotation - getPosition();

        return String.format(
                "Pos: %.2f\n" +
                        "Target: %.2f\n" +
                        "Error: %.2f\n" +
                        "Power: %.2f",
                getPosition(),
                targetRotation,
                error,
                power
        );
    }
}
