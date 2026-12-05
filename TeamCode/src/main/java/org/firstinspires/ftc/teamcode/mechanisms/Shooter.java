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
    public static double MAX_RPM = 3375;
    public static double RPM_TOLERANCE = 30; // Tight window (+/- 30 RPM) prevents early/overshot feeding

    // Valid FTC Servo Positions in range [0.0, 1.0]
    public static double GATE_OPEN_POS = 0.2;
    public static double GATE_CLOSED_POS = 0.45;
    public static double ADJ_UP_POS = .95;
    public static double ADJ_DOWN_POS = 0.4;

    public final NextServo servo = new NextServo(RobotController.controlHub(), Config.gate);
    public final NextMotor motor = new NextMotor(RobotController.expansionHub(), Config.shooter);
    public final NextServo servo2 = new NextServo(RobotController.controlHub(), Config.adj);

    private double targetRpm = 0.0;
    private boolean autoGateEnabled = false;

    public Shooter() {
        // Set encoder conversion: 1 revolution per 28 encoder counts
        motor.setAnglePerCount(Units.getRotations(1.0 / TICKS_PER_REV));

        // Set zero power behavior to FLOAT so the flywheel coasts naturally when stopping
        motor.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.FLOAT);

        motor.getVelocityConstants()
                .withP(0.0065)
                .withI(0.00005)
                .withD(0.00025)
                .withV(0.00018)
                .withS(0.02);
    }

    /**
     * Called periodically during OpMode loop to automatically open the gate
     * once the flywheel reaches desired target speed.
     */
    @Override
    public void periodic() {
        if (autoGateEnabled) {
            if (isReadyToShoot()) {
                servo.setPosition(GATE_OPEN_POS); // Auto-open gate when target RPM is reached
            } else {
                servo.setPosition(GATE_CLOSED_POS); // Keep gate closed while spinning up or recovering speed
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

    /** Returns true only when flywheel is within +/- RPM_TOLERANCE of target speed */
    public boolean isReadyToShoot() {
        return targetRpm > 0 && isAtTargetVelocity(targetRpm, RPM_TOLERANCE);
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
