package org.firstinspires.ftc.teamcode.mechanisms;

import com.pedropathing.ivy.Command;

import org.firstinspires.ftc.teamcode.data.Config;

import dev.nextftc.hardware.RobotController;
import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;

public class Intake implements Mechanism {
    public final NextMotor motor = new NextMotor(RobotController.expansionHub(), Config.Intake);

    public Intake() {
        motor.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.BRAKE);
    }

    public void runForward() {
        motor.setThrottle(1.0);
        motor.update();
    }

    /** Run intake reverse / eject at -1.0 power */
    public void runReverse() {
        motor.setThrottle(-1.0);
        motor.update();
    }

    /** Stop intake motor */
    public void stopIntake() {
        motor.setThrottle(0.0);
        motor.update();
    }

    public void halt() {
        stopIntake();
    }

    @Override
    public void periodic() {
        motor.update();
    }

    public Command run() {
        return instant(this::runForward);
    }

    public Command out() {
        return instant(this::runReverse);
    }

    public Command stop() {
        return instant(this::stopIntake);
    }
}


