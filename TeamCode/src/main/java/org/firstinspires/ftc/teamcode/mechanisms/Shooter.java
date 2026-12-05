package org.firstinspires.ftc.teamcode.mechanisms;

import com.pedropathing.ivy.Command;

import org.firstinspires.ftc.teamcode.data.Config;

import dev.nextftc.hardware.RobotController;
import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.hardware.actuators.NextServo;
import dev.nextftc.robot.Mechanism;
import dev.nextftc.units.Units;

public class Shooter implements Mechanism {
    public static final double TICKS_PER_REV = 28.0; // Typical 6000 RPM bare motor (e.g. REV HD Hex 1:1)
    public static final double MAX_RPM = 3000;
    public static double RPM_TOLERANCE = 150.0; // Target velocity tolerance for auto-opening gate

    // Tuned Feedforward & PID constants
    public static double kP = 0.01;
    public static double kI = 0.00001;
    public static double kD = 0.0001;
    public static double kV = 0.01;
    public static double kS = 0.71;

    // Valid FTC Servo Positions in range [0.0, 1.0]
    public static double GATE_OPEN_POS = 0.2;
    public static double GATE_CLOSED_POS = 0.45;
    public static double ADJ_UP_POS = .9;
    public static double ADJ_DOWN_POS = 0.4;

    public final NextServo servo = new NextServo(RobotController.controlHub(), Config.gate);
    public final NextMotor motor = new NextMotor(RobotController.expansionHub(), Config.shooter);
    public final NextServo servo2 = new NextServo(RobotController.controlHub(), Config.adj);

    private double targetRpm = 0.0;
    private boolean autoGateEnabled = false;

    public Shooter() {
        // Set encoder conversion: 1 revolution per 28 encoder counts
        motor.setAnglePerCount(Units.getRotations(1.0 / TICKS_PER_REV));

        // Uncomment if your shooter motor needs to be reversed (your test class used -power)
        // motor.setDirection(NextMotor.Direction.REVERSE);

        // Set zero power behavior to FLOAT so the flywheel coasts naturally when stopping
        motor.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.FLOAT);

        motor.getVelocityConstants()
                .withP(kP)
                .withI(kI)
                .withD(kD)
                .withV(kV)
                .withS(kS);
    }

    @Override
    public void periodic() {
        if (autoGateEnabled) {
            if (isReadyToShoot()) {
                servo.setPosition(GATE_OPEN_POS);
            } else {
                servo.setPosition(GATE_CLOSED_POS);
            }
        }
        motor.update();
    }

    public void setVelocityRPM(double targetRpm) {
        this.targetRpm = targetRpm;
        motor.setVelocitySetpoint(Units.getRpm(targetRpm));
    }

    public void spinUp() {
        setVelocityRPM(MAX_RPM);
    }

    /** Spin up flywheel and automatically open gate when desired RPM is reached */
    public void spinUpWithAutoGate() {
        spinUp();
        this.autoGateEnabled = true;
    }

    public void stopFlywheel() {
        this.targetRpm = 0.0;
        this.autoGateEnabled = false;
        motor.setThrottle(0.0);
        closeGate();
    }

    public void setAutoGateEnabled(boolean enabled) {
        this.autoGateEnabled = enabled;
    }

    public double getCurrentRPM() {
        return motor.getEncoderVelocity().into(Units.getRpm(1.0).getUnit());
    }

    public double getTargetRPM() {
        return targetRpm;
    }

    public boolean isAtTargetVelocity(double targetRpm, double toleranceRpm) {
        return Math.abs(getCurrentRPM() - targetRpm) <= toleranceRpm;
    }

    /** Returns true once flywheel speed is within RPM_TOLERANCE of targetRpm */
    public boolean isReadyToShoot() {
        return targetRpm > 0 && getCurrentRPM() >= (targetRpm - RPM_TOLERANCE);
    }

    public void openGate() {
        this.autoGateEnabled = false;
        servo.setPosition(GATE_OPEN_POS);
    }

    public void closeGate() {
        this.autoGateEnabled = false;
        servo.setPosition(GATE_CLOSED_POS);
    }

    public void setUp() {
        servo2.setPosition(ADJ_UP_POS);
    }

    public void setDown() {
        servo2.setPosition(ADJ_DOWN_POS);
    }

    public Command shoot() {
        return instant(this::spinUpWithAutoGate);
    }

    public Command runFlywheel(double rpm) {
        return instant(() -> setVelocityRPM(rpm));
    }

    public Command stop() {
        return instant(this::stopFlywheel);
    }

    public Command open() {
        return instant(this::openGate);
    }

    public Command close() {
        return instant(this::closeGate);
    }

    public Command up() {
        return instant(this::setUp);
    }

    public Command down() {
        return instant(this::setDown);
    }
}