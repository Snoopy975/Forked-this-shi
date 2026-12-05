package org.firstinspires.ftc.teamcode.mechanisms;

import com.pedropathing.ivy.Command;

import org.firstinspires.ftc.teamcode.data.Config;

import dev.nextftc.hardware.RobotController;
import dev.nextftc.hardware.actuators.NextMotor;
import dev.nextftc.robot.Mechanism;

public class Drive implements Mechanism {
    public final NextMotor frontLeft = new NextMotor(RobotController.controlHub(), Config.fl);
    public final NextMotor backLeft = new NextMotor(RobotController.controlHub(), Config.bl);
    public final NextMotor frontRight = new NextMotor(RobotController.controlHub(), Config.fr);
    public final NextMotor backRight = new NextMotor(RobotController.controlHub(), Config.br);

    // --- Championship Tuning Constants ---
    public static double DEADBAND = 0.05;
    public static double TRANSLATION_EXPONENT = 1.6; // Smooth micro-adjustments near stick center
    public static double TURN_EXPONENT = 2.0;        // Finer rotational aiming for shooting
    public static double STRAFE_MULTIPLIER = 1.1;    // Counteracts Mecanum 45-degree roller losses
    public static double SKEW_COMPENSATION = 0.12;   // Prevents curving when translating + turning simultaneously

    // Speed Multipliers (Normal vs. Precision/Slow Mode)
    public static double NORMAL_SPEED = 1.0;
    public static double SLOW_MODE_TRANSLATION = 0.35;
    public static double SLOW_MODE_TURN = 0.30;

    // Heading Lock & Snap-to-Angle PID Gains
    public static double HEADING_kP = 1.6;
    public static double HEADING_kD = 0.09;
    public static double HEADING_TOLERANCE_RAD = Math.toRadians(1.2);

    private boolean slowMode = false;
    private boolean headingLockEnabled = false;
    private double targetHeadingRad = 0.0;
    private double lastHeadingError = 0.0;
    private double headingOffsetRad = 0.0;

    public Drive() {
        frontRight.setDirection(NextMotor.Direction.REVERSE);

        frontLeft.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(NextMotor.ZeroPowerBehavior.BRAKE);
    }

    /**
     * Championship Field-Centric Drive with input shaping, skew compensation,
     * slow-mode scaling, and automatic/snap heading hold.
     *
     * @param rawForward Forward/backward (-gamepad1.left_stick_y)
     * @param rawStrafe  Left/right (gamepad1.left_stick_x)
     * @param rawTurn    Turn CCW/CW (gamepad1.right_stick_x)
     * @param botHeading Current robot heading in radians from IMU
     */
    public void driveFieldCentric(double rawForward, double rawStrafe, double rawTurn, double botHeading) {
        double adjustedHeading = normalizeAngle(botHeading - headingOffsetRad);

        // 1. Apply deadband & exponential response curves
        double forward = shapeInput(rawForward, DEADBAND, TRANSLATION_EXPONENT);
        double strafe = shapeInput(rawStrafe, DEADBAND, TRANSLATION_EXPONENT);
        double turn = shapeInput(rawTurn, DEADBAND, TURN_EXPONENT);

        // 2. Apply precision slow-mode scaling if active
        double transScale = slowMode ? SLOW_MODE_TRANSLATION : NORMAL_SPEED;
        double turnScale = slowMode ? SLOW_MODE_TURN : NORMAL_SPEED;
        forward *= transScale;
        strafe *= transScale;
        turn *= turnScale;

        // 3. Heading Lock / Snap-to-Angle override when driver isn't manually turning
        if (Math.abs(turn) > 0.0) {
            targetHeadingRad = adjustedHeading;
            lastHeadingError = 0.0;
        } else if (headingLockEnabled) {
            double error = normalizeAngle(targetHeadingRad - adjustedHeading);
            if (Math.abs(error) > HEADING_TOLERANCE_RAD) {
                double derivative = error - lastHeadingError;
                turn = clamp((error * HEADING_kP) + (derivative * HEADING_kD), -0.85, 0.85);
            }
            lastHeadingError = error;
        }

        // 4. Skew compensation (keeps straight-line driving accurate while spinning)
        double compensatedHeading = adjustedHeading + (turn * SKEW_COMPENSATION);

        // 5. Field-centric coordinate rotation
        double rotX = strafe * Math.cos(-compensatedHeading) - forward * Math.sin(-compensatedHeading);
        double rotY = strafe * Math.sin(-compensatedHeading) + forward * Math.cos(-compensatedHeading);

        rotX *= STRAFE_MULTIPLIER;

        // 6. Mecanum inverse kinematics & power normalization
        double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(turn), 1.0);
        double fl = (rotY + rotX + turn) / denominator;
        double bl = (rotY - rotX + turn) / denominator;
        double fr = (rotY - rotX - turn) / denominator;
        double br = (rotY + rotX - turn) / denominator;

        frontLeft.setThrottle(fl);
        backLeft.setThrottle(bl);
        frontRight.setThrottle(fr);
        backRight.setThrottle(br);
    }

    /** Reset driver-oriented "forward" direction mid-match without resetting hardware IMU */
    public void resetFieldCentricHeading(double currentBotHeadingRad) {
        this.headingOffsetRad = currentBotHeadingRad;
        this.targetHeadingRad = 0.0;
    }

    /** Snap the robot to a specific field angle (e.g., 0 for straight ahead, Math.PI for intake) */
    public void snapToHeading(double angleRadians) {
        this.headingLockEnabled = true;
        this.targetHeadingRad = normalizeAngle(angleRadians);
    }

    public void setHeadingLock(boolean enabled, double currentBotHeadingRad) {
        this.headingLockEnabled = enabled;
        this.targetHeadingRad = normalizeAngle(currentBotHeadingRad - headingOffsetRad);
    }

    public boolean isHeadingLockEnabled() {
        return headingLockEnabled;
    }

    public void setSlowMode(boolean enabled) {
        this.slowMode = enabled;
    }

    private double shapeInput(double input, double deadband, double exponent) {
        if (Math.abs(input) < deadband) return 0.0;
        double scaled = (Math.abs(input) - deadband) / (1.0 - deadband);
        return Math.copySign(Math.pow(scaled, exponent), input);
    }

    private double normalizeAngle(double angle) {
        while (angle > Math.PI) angle -= 2.0 * Math.PI;
        while (angle < -Math.PI) angle += 2.0 * Math.PI;
        return angle;
    }

    private double clamp(double val, double min, double max) {
        return Math.max(min, Math.min(max, val));
    }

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

    public Command enableSlowMode() {
        return instant(() -> setSlowMode(true));
    }

    public Command disableSlowMode() {
        return instant(() -> setSlowMode(false));
    }

    public Command snapHeading(double angleRadians) {
        return instant(() -> snapToHeading(angleRadians));
    }
}