package org.firstinspires.ftc.teamcode.v1.opmodes.auto;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.v1.testing.pedroPathing.pedro.Constants;

@Autonomous(name = "TestAuto1", group = "Autonomous")
public class TestAuto1 extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(58.5, 8.3781, -90);
    private final Pose path1 = poseFactory.of(58.5, 13.5, -90);
    private final Pose point2Start = poseFactory.of(58.5, 13.5, -90);
    private final Pose point2 = poseFactory.of(15.8798, 8.8141, -170);
    private final Pose point2Control1 = poseFactory.of(35, 35.9297, 0);
    private final Pose point3Start = poseFactory.of(15.8798, 8.8141, -170);
    private final Pose point3 = poseFactory.of(8.9271, 9.2976, -170);
    private final Pose point4Start = poseFactory.of(8.9271, 9.2976, -170);
    private final Pose point4 = poseFactory.of(16.979, 13.816, -150);
    private final Pose point5Start = poseFactory.of(16.979, 13.816, -150);
    private final Pose point5 = poseFactory.of(58.5, 13.5, 270);
    private final Pose point5Control1 = poseFactory.of(35.3643, 23.4877, 0);
    private final Pose point6Start = poseFactory.of(58.5, 13.5, -90);
    private final Pose point6 = poseFactory.of(14, 95, 90);
    private final Pose point6Control1 = poseFactory.of(20.66, 12.5514, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                follow(follower, path2()),
                follow(follower, path3()),
                follow(follower, path4()),
                follow(follower, path5()),
                follow(follower, path6())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.createFollower(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.curve(point2Start, point2Control1, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.line(point4Start, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.curve(point5Start, point5Control1, point5).linear(point5Start, point5);
    }

    public Path path6() {
        return Paths.curve(point6Start, point6Control1, point6).linear(point6Start, point6);
    }
}
