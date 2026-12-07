package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.mechanisms.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.Shooter;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

@Autonomous(name = "blue", group = "Autonomous")
public class Auto_Blue extends LinearOpMode {

    private Follower follower;
    private Shooter shooter;
    private Intake intake;

    // Mirrors all X coordinates and headings across the Blue/Red field centerline
    private final PoseFactory poseFactory = PoseFactory.degrees().mirrorX(70.75);

    // Waypoints (automatically mirrored for Blue)
    private final Pose startPose = poseFactory.of(56, 8, 90);
    private final Pose shootPose = poseFactory.of(56, 24, 90);
    private final Pose parkControl = poseFactory.of(18.9373, 35.0497, 0);
    private final Pose parkPose = poseFactory.of(8.4753, 92.4558, 180);

    // Path 1: Drive to shooting position
    public Path moveToShootPath() {
        return Paths.line(startPose, shootPose)
                .constant(shootPose);
    }

    // Path 2: Curve to park
    public Path parkPath() {
        return Paths.curve(shootPose, parkControl, parkPose)
                .linear(shootPose, parkPose);
    }

    public Command autoRoutine() {
        return sequential(
                // 1. Close gate & spin up flywheel while driving to shoot spot
                shooter.close(),
                parallel(
                        follow(follower, moveToShootPath()),
                        shooter.shoot(),
                        shooter.down()
                ),

                // 2. Wait for target RPM, open gate, and feed with intake
                waitUntil(shooter::isReadyToShoot),
                shooter.open(),
                shooter.up(),
                waitMs(1000),
                intake.run(),
                waitMs(5000),

                // 3. Stop shooter (closes gate) & stop intake
                shooter.stop(),
                intake.stop(),
                shooter.close(),

                // 4. Drive to park
                follow(follower, parkPath())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();

        shooter = new Shooter();
        intake = new Intake();

        // Limit follower to 50% max path speed for this auto
        Constants.foresightConfig.maxPathSpeed.set(0.5);

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            shooter.periodic();
            intake.periodic();
            follower.update();
            Scheduler.execute();

            telemetry.addData("X", "%.2f", follower.pose().x());
            telemetry.addData("Y", "%.2f", follower.pose().y());
            telemetry.addData("Heading (deg)", "%.1f", Math.toDegrees(follower.pose().heading()));
            telemetry.addData("Shooter RPM", "%.0f / %.0f", shooter.getCurrentRPM(), shooter.getTargetRPM());
            telemetry.addData("Ready to Shoot", shooter.isReadyToShoot());

            if (follower.currentPath() != null) {
                telemetry.addData("Remaining Dist", "%.2f", follower.distanceToEndpoint());
                telemetry.addData("Path Index", follower.pathIndex());
            }

            telemetry.update();
        }

        shooter.stopFlywheel();
        intake.stopIntake();
    }
}
