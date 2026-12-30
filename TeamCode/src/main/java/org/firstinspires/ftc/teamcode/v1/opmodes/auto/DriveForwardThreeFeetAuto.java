package org.firstinspires.ftc.teamcode.v1.opmodes.auto;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.v1.config.DriveForwardThreeFeetConfig;

@Autonomous(name = "V1 Drive Forward 3 Feet", group = "Auto-v1")
public class DriveForwardThreeFeetAuto extends AutonomousBase {

    private Path forwardPath;
    private double plannedDistanceIn;

    @Override
    protected void buildPath() {
        Pose startPose = robot.drive.getPose();
        if (startPose == null) {
            forwardPath = null;
            return;
        }

        plannedDistanceIn = DriveForwardThreeFeetConfig.THREE_FEET_DISTANCE_IN;
        Pose endPose = new Pose(
                startPose.x() + plannedDistanceIn * Math.cos(startPose.heading()),
                startPose.y() + plannedDistanceIn * Math.sin(startPose.heading()),
                startPose.heading()
        );
        forwardPath = Paths.line(startPose, endPose).linear(startPose, endPose);
    }

    @Override
    public void runOpMode() {
        initRobot();

        while (opModeInInit() && !isStopRequested()) {
            robot.hardware.clearBulkCache();
            robot.drive.update();
            telemetry.addData("Drive Available", robot.drive.isAvailable());
            telemetry.addData("Starting Pose", robot.drive.getPose());
            telemetry.update();
            idle();
        }

        buildPath();
        waitForStart();
        if (isStopRequested()) {
            stopRobot();
            return;
        }

        if (!robot.drive.isAvailable()) {
            telemetry.addLine("Drive unavailable; check drivetrain and Pinpoint configuration.");
            telemetry.update();
            saveFinalState();
            stopRobot();
            return;
        }

        if (forwardPath == null) {
            telemetry.addLine("Starting pose unavailable; cannot build drive path.");
            telemetry.update();
            saveFinalState();
            stopRobot();
            return;
        }

        robot.drive.followPath(forwardPath);
        ElapsedTime pathTimer = new ElapsedTime();

        while (opModeIsActive() && robot.drive.isFollowing()) {
            robot.hardware.clearBulkCache();
            robot.drive.update();

            Pose currentPose = robot.drive.getPose();
            telemetry.addData("Target Distance (in)", "%.1f", plannedDistanceIn);
            telemetry.addData("Pose", currentPose);
            telemetry.addData("Elapsed (s)", "%.2f / %.2f",
                    pathTimer.seconds(),
                    DriveForwardThreeFeetConfig.THREE_FEET_MAX_AUTO_TIME_S);

            if (pathTimer.seconds() >= DriveForwardThreeFeetConfig.THREE_FEET_MAX_AUTO_TIME_S) {
                telemetry.addLine("Path timed out; stopping drive.");
                telemetry.update();
                robot.drive.stop();
                break;
            }

            telemetry.update();
            idle();
        }

        saveFinalState();
        stopRobot();
    }
}
