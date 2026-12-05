
package org.firstinspires.ftc.teamcode.v1.opmodes.auto;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import com.pedropathing.ivy.Scheduler;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.v1.config.ShootingConfig;
import org.firstinspires.ftc.teamcode.v1.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.v1.services.PedroPathingConstants;
import org.firstinspires.ftc.teamcode.v1.services.VisionService;
import org.firstinspires.ftc.teamcode.v1.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.v1.subsystems.ShootingSubsystem;

@Autonomous(name = "newAuto3", group = "Autonomous")
public class newAuto3 extends LinearOpMode {

    private Follower follower;
    private ShootingSubsystem shooting;
    private IntakeSubsystem intake;
    private VisionService vision;

    private static final long SPIN_UP_DURATION_MS = 2500;
    private static final long SHOOTING_DURATION_MS = 2000;
    private static final long SHOOTING_PAUSE_MS = 5000;
    private static final long TAG_SCAN_DURATION_MS = 1500;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(58.5, 8.75, 90);
    private final Pose path1End = poseFactory.of(58.5, 13.5, 90);

    private final Pose point2Start = poseFactory.of(58.5, 13.5, 90);
    private final Pose point2 = poseFactory.of(9, 9, 270);
    private final Pose point2Control1 = poseFactory.of(35, 35, 0);

    private final Pose point3Start = poseFactory.of(9, 9, 270);
    private final Pose point3 = poseFactory.of(58.5, 13.5, 90);
    private final Pose point3Control1 = poseFactory.of(35.3643, 23.4877, 0);

    private final Pose point4Start = poseFactory.of(58.5, 13.5, 90);
    private final Pose point4 = poseFactory.of(14, 95, 90);
    private final Pose point4Control1 = poseFactory.of(20.66, 12.5514, 0);
    private final Pose path4fromPickupControl = poseFactory.of(22.33, 47.3, 0);


    // --------------------------------
    // PATH DEFINITIONS
    // --------------------------------

    public Path path1() {
        return Paths.line(start, path1End).linear(start, path1End);
    }

    // Pickup path
    public Path path2() {
        return Paths.curve(point2Start, point2Control1, point2)
                .linear(point2Start, point2);
    }

    // Return to shooting position
    public Path path3() {
        return Paths.curve(point3Start, point3Control1, point3)
                .linear(point3Start, point3);
    }

    // Park when returning from the shooting position
    public Path path4() {
        return Paths.curve(point4Start, point4Control1, point4)
                .linear(point4Start, point4);
    }

    // Park directly from the pickup endpoint when no tag was detected.
    public Path path4FromPickup() {
        return Paths.curve(point2, path4fromPickupControl, point4)
                .linear(point2, point4);
    }


    // --------------------------------
    // SHOOTER CONTROL
    // --------------------------------

    private void maintainShooter() {
        shooting.startPollenShooter(
                ShootingConfig.TARGET_POLLEN_RPM
        );
    }

    private void closeBothGates() {
        shooting.pollenGatePosition(
                ShootingConfig.POLLEN_GATE_CLOSE
        );

        shooting.nectarGatePosition(
                ShootingConfig.NECTAR_GATE_CLOSE
        );
    }

    private void openBothGates() {
        shooting.pollenGatePosition(
                ShootingConfig.POLLEN_GATE_OPEN
        );

        shooting.nectarGatePosition(
                ShootingConfig.NECTAR_GATE_OPEN
        );
    }

    // Wait while keeping the flywheel PID running.
    private void waitWithShooter(long durationMs, String state) {

        long startTime = System.currentTimeMillis();

        while (opModeIsActive()
                && System.currentTimeMillis() - startTime < durationMs) {

            maintainShooter();

            telemetry.addData("State", state);
            telemetry.addData(
                    "Pollen RPM",
                    shooting.getPollenLauncherRpm()
            );
            telemetry.update();

            idle();
        }
    }

    // Complete one shooting cycle.
    private void shootForDuration() {

        closeBothGates();

        telemetry.addLine("At Shooting Position");
        telemetry.addLine("Waiting 5 Seconds Before Shooting");
        telemetry.update();

        waitWithShooter(
                SHOOTING_PAUSE_MS,
                "Preparing to Shoot"
        );

        if (!opModeIsActive()) {
            closeBothGates();
            return;
        }

        openBothGates();

        long startTime = System.currentTimeMillis();

        while (opModeIsActive()
                && System.currentTimeMillis() - startTime
                < SHOOTING_DURATION_MS) {

            maintainShooter();

            telemetry.addData("State", "Shooting");
            telemetry.addData(
                    "Pollen RPM",
                    shooting.getPollenLauncherRpm()
            );
            telemetry.update();

            idle();
        }

        closeBothGates();
    }


    // --------------------------------
    // FOLLOW PATH WHILE MAINTAINING SHOOTER
    // --------------------------------

    private void followPath(Path path, String state) {

        schedule(follow(follower, path));

        while (opModeIsActive() && follower.isBusy()) {

            follower.update();
            Scheduler.execute();

            maintainShooter();

            telemetry.addData("State", state);
            telemetry.addData("X", follower.pose().x());
            telemetry.addData("Y", follower.pose().y());
            telemetry.addData("Heading", follower.pose().heading());
            telemetry.addData(
                    "Pollen RPM",
                    shooting.getPollenLauncherRpm()
            );

            telemetry.update();
            idle();
        }
    }


    // --------------------------------
    // SCAN FOR BLUE AUDIENCE APRILTAG
    // --------------------------------

    private boolean scanForBlueAudienceTag() {

        long scanStart = System.currentTimeMillis();

        while (opModeIsActive()
                && System.currentTimeMillis() - scanStart
                < TAG_SCAN_DURATION_MS) {

            maintainShooter();

            VisionService.TagTarget target =
                    vision.getAprilTagClusterTarget(false);

            telemetry.addData("State", "Scanning for Blue Audience Tag");
            telemetry.addData("Tag Visible", target.isVisible);

            if (target.isVisible) {

                telemetry.addData("Detected Tag", target.targetName);
                telemetry.addLine("BLUE AUDIENCE TAG FOUND");
                telemetry.update();

                return true;
            }

            telemetry.addLine("Searching...");
            telemetry.update();

            idle();
        }

        return false;
    }


    // --------------------------------
    // MAIN AUTONOMOUS
    // --------------------------------

    @Override
    public void runOpMode() {

        Scheduler.reset();

        // Initialize hardware.
        RobotHardware hardware = new RobotHardware();
        hardware.initialize(hardwareMap);

        shooting = new ShootingSubsystem(hardwareMap, hardware);
        shooting.initialize();

        intake = new IntakeSubsystem(hardwareMap, hardware);
        intake.initialize();

        vision = new VisionService(hardware, telemetry);
        vision.initialize();

        // Initialize Pedro.
        follower = PedroPathingConstants.createFollower(hardwareMap);
        follower.setPose(start);
        follower.update();

        closeBothGates();

        telemetry.addLine("newAuto3 READY");
        telemetry.addLine("Vision Initialized");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            closeBothGates();
            shooting.stop();
            intake.stop();
            return;
        }


        // =================================
        // 1. SPIN UP SHOOTER
        // =================================

        waitWithShooter(
                SPIN_UP_DURATION_MS,
                "Spinning Up Shooter"
        );

        if (!opModeIsActive()) {
            closeBothGates();
            shooting.stop();
            intake.stop();
            return;
        }


        // =================================
        // 2. INITIAL FORWARD MOVEMENT
        // =================================

        followPath(path1(), "Moving Forward");

        if (!opModeIsActive()) {
            closeBothGates();
            shooting.stop();
            intake.stop();
            return;
        }


        // =================================
        // 3. FIRST SHOOTING SEQUENCE
        // ALWAYS SHOOT, NO TAG CHECK NEEDED
        // =================================

        telemetry.addLine("FIRST SHOOTING SEQUENCE");
        telemetry.update();

        shootForDuration();

        if (!opModeIsActive()) {
            closeBothGates();
            shooting.stop();
            intake.stop();
            return;
        }


        // =================================
        // 4. SCAN AFTER FIRST SHOT
        // TAG ONLY CONTROLS SECOND SHOT
        // =================================

        boolean blueAudienceFound = scanForBlueAudienceTag();

        if (!opModeIsActive()) {
            closeBothGates();
            shooting.stop();
            intake.stop();
            return;
        }


        // =================================
        // 5. INTAKE AND PICK UP BALLS
        // ALWAYS HAPPENS, WITH OR WITHOUT TAG
        // =================================

        telemetry.addLine("STARTING PICKUP");
        telemetry.addLine("Intake Enabled");
        telemetry.update();

        intake.speed(1.0);

        followPath(path2(), "Moving to Audience Pickup");

        intake.stop();

        if (!opModeIsActive()) {
            closeBothGates();
            shooting.stop();
            intake.stop();
            return;
        }


        // =================================
        // 6. RETURN AND SECOND SHOT
        // ONLY IF TAG WAS DETECTED
        // =================================

        if (blueAudienceFound) {

            telemetry.addLine("BLUE AUDIENCE TAG FOUND");
            telemetry.addLine("Returning for Second Shot");
            telemetry.update();

            followPath(path3(), "Returning to Shooting Position");

            if (!opModeIsActive()) {
                closeBothGates();
                shooting.stop();
                intake.stop();
                return;
            }

            telemetry.addLine("SECOND SHOOTING SEQUENCE");
            telemetry.update();

            shootForDuration();

        } else {

            telemetry.addLine("BLUE AUDIENCE TAG NOT FOUND");
            telemetry.addLine("Skipping Return Path");
            telemetry.addLine("Skipping Second Shot");
            telemetry.addLine("Proceeding Directly to Park");
            telemetry.update();
        }


        // =================================
        // 7. PARK
        // =================================

        intake.stop();

        if (opModeIsActive()) {

            if (blueAudienceFound) {
                // Robot returned to the shooting position.
                followPath(path4(), "Parking from Shooting Position");

            } else {
                // Robot is still at the pickup endpoint.
                followPath(path4FromPickup(), "Parking from Pickup Position");
            }
        }


        // =================================
        // 8. FINISH
        // =================================

        closeBothGates();
        shooting.stop();
        intake.stop();

        telemetry.addLine("AUTONOMOUS FINISHED");
        telemetry.update();
    }
}
