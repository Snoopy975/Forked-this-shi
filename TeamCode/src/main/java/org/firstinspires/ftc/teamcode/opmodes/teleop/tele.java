package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.pedropathing.ivy.Scheduler;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Robot;

@TeleOp(name = "tele", group = "TeleOp")
public class tele extends LinearOpMode {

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
            double rx = gamepad1.right_stick_x; // Turn CCW / CW

            double botHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

            if (gamepad1.y) {
                imu.resetYaw();
            }

            robot.drive.driveFieldCentric(y, x, rx, botHeading);

            // Intake Mechanism Controls (A to intake forward; B to reverse/eject; stopped by default)
            if (gamepad2.a) {
                robot.intake.runForward();
            } else if (gamepad2.b) {
                robot.intake.runReverse();
            } else {
                robot.intake.stopIntake();
            }

            // Run intake periodic loop to monitor current and auto-stop when full
            robot.intake.periodic();

            // Shooter Flywheel Controls (Auto-Opens Gate Once Ready)
            if (gamepad2.right_bumper) {
                robot.shooter.spinUpWithAutoGate();
            } else if (!gamepad1.a) {
                robot.shooter.stopFlywheel();
            }

            // Manual gate override on Gamepad 1 A
            if (gamepad1.a) {
                robot.shooter.openGate();
            }

            if (gamepad2.dpad_up) {
                robot.shooter.setUp();
            }
            if (gamepad2.dpad_down) {
                robot.shooter.setDown();
            }

            // Run periodic loops for mechanisms
            robot.drive.periodic();
            robot.shooter.periodic();

            // Execute NextFTC / Ivy scheduled commands
            Scheduler.execute();

            // Drivers Telemetry
            telemetry.addData("Heading (deg)", Math.toDegrees(botHeading));
            telemetry.addData("Flywheel Velocity (RPM)", robot.shooter.getCurrentRPM());
            telemetry.addData("Ready to Shoot?", robot.shooter.isReadyToShoot());
            telemetry.update();
        }
    }
}





