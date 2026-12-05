package org.firstinspires.ftc.teamcode.mechanisms;

import org.firstinspires.ftc.teamcode.data.Config;

import dev.nextftc.hardware.RobotController;
import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;

public class Drive implements Mechanism {
    public final NextMotor frontLeft = new NextMotor(RobotController.controlHub(), Config.fl);
    public final NextMotor backLeft = new NextMotor(RobotController.controlHub(), Config.bl);
    public final NextMotor frontRight = new NextMotor(RobotController.controlHub(), Config.fr);
    public final NextMotor backRight = new NextMotor(RobotController.controlHub(), Config.br);

    public Drive() {
        // Reverse right-side motors to match standard mecanum drive hardware configuration
        frontRight.setDirection(NextMotor.Direction.REVERSE);
        backRight.setDirection(NextMotor.Direction.REVERSE);

        frontLeft.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.BRAKE);
    }

    /**
     * Field-Centric drive matching exact proven robot mecanum kinematics.
     *
     * @param forward    Forward/backward (-gamepad1.left_stick_y)
     * @param strafe     Left/right (gamepad1.left_stick_x)
     * @param turn       Turn CCW/CW (gamepad1.right_stick_x)
     * @param botHeading Current robot heading in radians from IMU
     */
    public void driveFieldCentric(double forward, double strafe, double turn, double botHeading) {
        // Field-centric coordinate rotation
        double rotX = strafe * Math.cos(-botHeading) - forward * Math.sin(-botHeading);
        double rotY = strafe * Math.sin(-botHeading) + forward * Math.cos(-botHeading);

        rotX *= 1.1; // Counteract Mecanum strafe ratio losses

        double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(turn), 1.0);
        double fl = (rotY + rotX + turn) / denominator;
        double bl = (rotY - rotX + turn) / denominator;
        double fr = (rotY - rotX - turn) / denominator;
        double br = (rotY + rotX - turn) / denominator;

        frontLeft.setThrottle(fl);
        backLeft.setThrottle(bl);
        frontRight.setThrottle(fr);
        backRight.setThrottle(br);

        updateMotors();
    }

    /** Force NextMotor wrappers to update power writes to hardware */
    public void updateMotors() {
        frontLeft.update();
        backLeft.update();
        frontRight.update();
        backRight.update();
    }

    @Override
    public void periodic() {
        updateMotors();
    }

    public void stop() {
        frontLeft.setThrottle(0);
        backLeft.setThrottle(0);
        frontRight.setThrottle(0);
        backRight.setThrottle(0);
        updateMotors();
    }
}


