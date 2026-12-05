package org.firstinspires.ftc.teamcode.mechanisms;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.gamepad1;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.Gamepad;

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
    }

    /** Run intake reverse / eject at -1.0 power */
    public void runReverse() {
        motor.setThrottle(-1.0);
    }

    /** Stop intake motor */
    public void stopIntake() {
        motor.setThrottle(0.0);
    }


    public void halt() {
        stopIntake();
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

