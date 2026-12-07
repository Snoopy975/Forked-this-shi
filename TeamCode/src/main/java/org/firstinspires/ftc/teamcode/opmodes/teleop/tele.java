package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.pedropathing.ivy.Scheduler;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.robot.Robot;

@TeleOp(name = "tele", group = "TeleOp")
public class tele extends LinearOpMode {

    private boolean lastXState = false;

    @Override
    public void runOpMode() {
        Scheduler.reset();

        // Initialize Robot
        Robot robot = new Robot();

        // Initialize IMU for Field-Centric drive
        IMU imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters parameters = new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.DOWN,
                RevHubOrientationOnRobot.UsbFacingDirection.LEFT));
        imu.initialize(parameters);

        waitForStart();
        if (isStopRequested()) return;

        // Reset IMU yaw so field-centric heading aligns with robot's initial position at start
        imu.resetYaw();

        while (opModeIsActive()) {
            double y = -gamepad1.left_stick_y;  // Forward / Backward
            double x = gamepad1.left_stick_x;   // Strafe Left / Right
            double rx = -gamepad1.right_stick_x; // Turn CCW / CW

            double botHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

            // 1. Slow-Mode Precision Trigger (Hold Left Trigger on Gamepad 1)
            robot.drive.setSlowMode(gamepad1.left_trigger > 0.2);

            // 2. Reset Field-Centric Forward Direction (Gamepad 1 Y)
            if (gamepad1.y) {
                imu.resetYaw();
                robot.drive.resetFieldCentricHeading(0.0);
            }

            // 3. Toggle Heading Lock (Gamepad 1 X)
            if (gamepad1.x && !lastXState) {
                robot.drive.setHeadingLock(!robot.drive.isHeadingLockEnabled(), botHeading);
            }
            lastXState = gamepad1.x;

            // 4. Quick Snap-to-Angle Presets on Gamepad 1 D-Pad
            if (gamepad1.dpad_up) {
                robot.drive.snapToHeading(0.0); // Straight forward (0 deg)
            } else if (gamepad1.dpad_down) {
                robot.drive.snapToHeading(Math.PI); // Straight backward (180 deg)
            } else if (gamepad1.dpad_left) {
                robot.drive.snapToHeading(Math.toRadians(45)); // 45 deg left shot angle
            } else if (gamepad1.dpad_right) {
                robot.drive.snapToHeading(Math.toRadians(-45)); // 45 deg right shot angle
            }

            robot.drive.driveFieldCentric(y, x, rx, botHeading);

            // --- Intake Mechanism Controls ---
            if (gamepad2.a) {
                robot.intake.runForward();
            } else if (gamepad2.b) {
                robot.intake.runReverse();
            } else {
                robot.intake.stopIntake();
            }
            robot.intake.periodic();

            // --- Shooter Flywheel & Manual Gate Controls ---
            if (gamepad2.right_bumper) {
                robot.shooter.test();
            } else {
                robot.shooter.stopFlywheel();
            }

            // Manual Gate Control (Hold Gamepad 2 Right Trigger OR Gamepad 1 A to feed balls)
            if (gamepad2.right_trigger > 0.2 || gamepad1.a) {
                robot.shooter.openGate();
            } else {
                robot.shooter.closeGate();
            }

            // Hood / Angle Adjustment
            if (gamepad2.dpad_up) {
                robot.shooter.setUp();
            }
            if (gamepad2.dpad_left){
                robot.shooter.setMidlle();
            }
            if (gamepad2.dpad_down) {
                robot.shooter.setDown();
            }

            // Run periodic loops for mechanisms
            robot.drive.periodic();
            robot.shooter.periodic();

            // Execute NextFTC / Ivy scheduled commands
            Scheduler.execute();

            // Championship Drivers Telemetry
            telemetry.addData("Heading (deg)", String.format("%.1f°", Math.toDegrees(botHeading)));
            telemetry.addData("Heading Lock", robot.drive.isHeadingLockEnabled() ? "ON" : "OFF");
            telemetry.addData("Flywheel RPM", String.format("%.0f / %.0f", robot.shooter.getCurrentRPM(), robot.shooter.getTargetRPM()));
            telemetry.addData("Ready to Shoot?", robot.shooter.isReadyToShoot());
            telemetry.update();
        }
    }
}
