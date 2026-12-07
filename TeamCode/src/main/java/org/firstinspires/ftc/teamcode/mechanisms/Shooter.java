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
    public static double MAX_RPM = 3415; // Bumped from 3375 to fix slight undershoot on later shots
    public static double RPM_TOLERANCE = 30;
    public static double test = 3250;

    // Valid FTC Servo Positions in range [0.0, 1.0]
    public static double GATE_OPEN_POS = 0.35;
    public static double GATE_CLOSED_POS = 0.45;
    public static double ADJ_UP_POS = .95;
    public static double ADJ_MIDDLE_POS = .6;
    public static double ADJ_DOWN_POS = 0.4;

    public final NextServo servo = new NextServo(RobotController.controlHub(), Config.gate);
    public final NextMotor motor = new NextMotor(RobotController.expansionHub(), Config.shooter);
    public final NextServo servo2 = new NextServo(RobotController.controlHub(), Config.adj);

    private double targetRpm = 0.0;

    public Shooter() {
        // Set encoder conversion: 1 revolution per 28 encoder counts
        motor.setAnglePerCount(Units.getRotations(1.0 / TICKS_PER_REV));

        // Set zero power behavior to FLOAT so the flywheel coasts naturally when stopping
        motor.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.FLOAT);

        motor.getVelocityConstants()
                .withP(0.0008)
                .withI(0.0)
                .withD(0.0)
                .withV(0.00024)
                .withS(0.02);
    }

    @Override
    public void periodic() {
        motor.update();
    }

    public void setVelocityRPM(double targetRpm) {
        this.targetRpm = targetRpm;
        motor.setVelocitySetpoint(Units.getRpm(targetRpm));
    }

    public void spinUp() {
        setVelocityRPM(MAX_RPM);
    }

    public void stopFlywheel() {
        this.targetRpm = 0.0;
        motor.setThrottle(0.0);
        closeGate();
    }

    public void test() {
        this.targetRpm = .5;
        setVelocityRPM(test);
        motor.update();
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

    public boolean isReadyToShoot() {
        return targetRpm > 0 && isAtTargetVelocity(targetRpm, RPM_TOLERANCE);
    }

    public void openGate() {
        servo.setPosition(GATE_OPEN_POS);
    }

    public void closeGate() {
        servo.setPosition(GATE_CLOSED_POS);
    }

    public void setUp() {
        servo2.setPosition(ADJ_UP_POS);
    }

    public void setMidlle(){
        servo2.setPosition(ADJ_MIDDLE_POS);
    }

    public void setDown() {
        servo2.setPosition(ADJ_DOWN_POS);
    }

    public Command shoot() {
        return instant(this::spinUp);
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
