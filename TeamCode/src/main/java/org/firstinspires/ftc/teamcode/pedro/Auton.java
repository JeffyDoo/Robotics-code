package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import static com.pedropathing.api.Paths.line;

@Autonomous(name = "Autonomous", group = "Autonomous")
public class Auton extends LinearOpMode {

    @Override
    public void runOpMode() {
        Follower follower = Constants.create(hardwareMap);
        Drivetrain drivetrain = Constants.createDrivetrain(hardwareMap);

        // Define Poses: Start (0,0) and Target (24 inches forward)
        Pose startPose = new Pose(0, 0, Math.toRadians(0));
        Pose targetPose = new Pose(18, 0, Math.toRadians(0));

        // Create Path: Drive 18 inches forward
        Path driveForward = line(startPose, targetPose).constant(Math.toRadians(0));

        waitForStart();

        if (follower != null) {
            // Pedro Pathing Drive
            follower.setPose(startPose);
            follower.follow(driveForward);

            while (opModeIsActive() && !isStopRequested()) {
                follower.update();
            }
        } else {
            // Simple Fallback: Drive forward at 40% power for 2 seconds
            double startTime = getRuntime();
            while (opModeIsActive() && (getRuntime() - startTime) < 2.0) {
                drivetrain.drive(new DrivePowers(0.40, 0.0, 0.0), true);
            }
        }

        drivetrain.stop();
    }
}
