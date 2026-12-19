package org.firstinspires.ftc.teamcode.v1.opmodes.auto;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.v1.config.ShootingConfig;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import java.util.List;

@Autonomous(name = "FTC26_AUTO_far_camera", group = "Auto-v2")
public class FTC26_AUTO_far_camera extends AutonomousBase {
    private static final double DRIVE_POWER = 0.30;
    private static final double STRAFE_POWER = 0.45;

    private static final double INITIAL_BACKUP_DISTANCE_IN = -0.5;
    private static final double POST_SHOOT_BACKUP_DISTANCE_IN = -10.0;
    private static final double NO_TAG_BACKUP_DISTANCE_IN = -7.5;
    private static final double STRAFE_LEFT_DISTANCE_IN = 47.0;

    private static final double TAG_WAIT_TIMEOUT_SEC = 25.0;
    private static final double GATE_OPEN_DURATION_SEC = 5.0;

    private Pose plannedStartPose;
    private Pose segmentStartPose;
    private Double segmentPinpointStartXIn;
    private Double segmentPinpointStartYIn;
    private boolean isInitialBackupComplete;
    private boolean hasSeenAprilTag;

    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime tagWaitTimer = new ElapsedTime();

    private enum AutoState {
        INITIAL_BACKUP_AND_SCAN,
        SHOOT_WITH_GATE_OPEN,
        BACKUP_AFTER_SHOOT,
        STRAFE_AFTER_SHOOT,
        BACKUP_NO_TAG,
        STRAFE_NO_TAG,
        DONE
    }

    private AutoState autoState = AutoState.INITIAL_BACKUP_AND_SCAN;

    private static Pose startPose() {
        return PoseFactory.degrees().of(58.5, 8.75, 90);
    }

    @Override
    protected void buildPath() {
        plannedStartPose = startPose();
    }

    private void seedLocalizationToPlannedStart() {
        GoBildaPinpointDriver pinpoint = robot.hardware.getPinpoint();
        if (pinpoint != null) {
            pinpoint.setPosition(new Pose2D(
                    DistanceUnit.INCH,
                    plannedStartPose.x(),
                    plannedStartPose.y(),
                    AngleUnit.RADIANS,
                    plannedStartPose.heading()
            ));
            pinpoint.update();
        }
        robot.drive.setPose(plannedStartPose);
        robot.drive.setStartingPose(plannedStartPose);
    }

    @Override
    public void runOpMode() {
        initRobot();
        buildPath();
        seedLocalizationToPlannedStart();

        while (opModeInInit() && !isStopRequested()) {
            robot.hardware.clearBulkCache();
            robot.drive.update();
            telemetry.addData("Drive Available", robot.drive.isAvailable());
            telemetry.addData("Vision Available", robot.vision.isAvailable());
            telemetry.addData("Live Pose", robot.drive.getPose());
            telemetry.update();
            idle();
        }

        waitForStart();
        if (isStopRequested()) {
            stopRobot();
            return;
        }

        if (!robot.drive.isAvailable()) {
            telemetry.addLine("Drive unavailable.");
            telemetry.update();
            while (opModeIsActive() && !isStopRequested()) {
                idle();
            }
            saveFinalState();
            stopRobot();
            return;
        }

        seedLocalizationToPlannedStart();
        robot.drive.update();

        autoState = AutoState.INITIAL_BACKUP_AND_SCAN;
        isInitialBackupComplete = false;
        hasSeenAprilTag = false;
        tagWaitTimer.reset();
        stateTimer.reset();
        resetSegmentTracking();
        robot.shooting.pollenGatePosition(ShootingConfig.POLLEN_GATE_CLOSE);
        robot.shooting.nectarGatePosition(ShootingConfig.NECTAR_GATE_CLOSE);

        while (opModeIsActive() && !isStopRequested()) {
            robot.hardware.clearBulkCache();
            robot.drive.update();
            runStateMachine();
            telemetry.addData("State", autoState);
            telemetry.addData("Tag Seen", hasSeenAprilTag);
            telemetry.addData("Tag Wait (s)", "%.1f / %.1f", tagWaitTimer.seconds(), TAG_WAIT_TIMEOUT_SEC);
            telemetry.addData("State Timer (s)", "%.1f", stateTimer.seconds());
            telemetry.addData("Visible Tags", robot.vision.describeVisibleTagIds());
            telemetry.addData("Pose", robot.drive.getPose());
            telemetry.update();
        }

        saveFinalState();
        stopRobot();
    }

    private void runStateMachine() {
        switch (autoState) {
            case INITIAL_BACKUP_AND_SCAN:
                robot.shooting.startPollenShooter(ShootingConfig.TARGET_POLLEN_RPM);
                hasSeenAprilTag = hasSeenAprilTag || isAnyAprilTagVisible();

                if (!isInitialBackupComplete) {
                    if (runDistanceSegment(DRIVE_POWER, 0.0, INITIAL_BACKUP_DISTANCE_IN)) {
                        robot.drive.setTeleOpDrive(0.0, 0.0, 0.0);
                        isInitialBackupComplete = true;
                        resetSegmentTracking();
                    }
                } else {
                    robot.drive.setTeleOpDrive(0.0, 0.0, 0.0);
                }

                if (isInitialBackupComplete && hasSeenAprilTag) {
                    autoState = AutoState.SHOOT_WITH_GATE_OPEN;
                    stateTimer.reset();
                    break;
                }

                if (tagWaitTimer.seconds() >= TAG_WAIT_TIMEOUT_SEC) {
                    robot.shooting.stopPollenShooter();
                    robot.shooting.pollenGatePosition(ShootingConfig.POLLEN_GATE_CLOSE);
                    autoState = AutoState.BACKUP_NO_TAG;
                    resetSegmentTracking();
                }
                break;

            case SHOOT_WITH_GATE_OPEN:
                robot.drive.setTeleOpDrive(0.0, 0.0, 0.0);
                robot.shooting.startPollenShooter(ShootingConfig.TARGET_POLLEN_RPM);
                robot.shooting.pollenGatePosition(ShootingConfig.POLLEN_GATE_OPEN);

                if (stateTimer.seconds() >= GATE_OPEN_DURATION_SEC) {
                    robot.shooting.pollenGatePosition(ShootingConfig.POLLEN_GATE_CLOSE);
                    robot.shooting.stopPollenShooter();
                    autoState = AutoState.BACKUP_AFTER_SHOOT;
                    resetSegmentTracking();
                }
                break;

            case BACKUP_AFTER_SHOOT:
                if (runDistanceSegment(DRIVE_POWER, 0.0, POST_SHOOT_BACKUP_DISTANCE_IN)) {
                    robot.drive.setTeleOpDrive(0.0, 0.0, 0.0);
                    autoState = AutoState.STRAFE_AFTER_SHOOT;
                    resetSegmentTracking();
                }
                break;

            case STRAFE_AFTER_SHOOT:
                if (runDistanceSegment(0.0, STRAFE_POWER, STRAFE_LEFT_DISTANCE_IN)) {
                    autoState = AutoState.DONE;
                }
                break;

            case BACKUP_NO_TAG:
                if (runDistanceSegment(DRIVE_POWER, 0.0, NO_TAG_BACKUP_DISTANCE_IN)) {
                    robot.drive.setTeleOpDrive(0.0, 0.0, 0.0);
                    autoState = AutoState.STRAFE_NO_TAG;
                    resetSegmentTracking();
                }
                break;

            case STRAFE_NO_TAG:
                if (runDistanceSegment(0.0, STRAFE_POWER, STRAFE_LEFT_DISTANCE_IN)) {
                    autoState = AutoState.DONE;
                }
                break;

            case DONE:
            default:
                robot.drive.setTeleOpDrive(0.0, 0.0, 0.0);
                robot.drive.stop();
                robot.shooting.pollenGatePosition(ShootingConfig.POLLEN_GATE_CLOSE);
                robot.shooting.stopPollenShooter();
                break;
        }
    }

    private boolean isAnyAprilTagVisible() {
        List<AprilTagDetection> detections = robot.vision.getAprilTagDetections();
        return detections != null && !detections.isEmpty();
    }

    private boolean runDistanceSegment(double forwardCommand, double strafeCommand, double distanceInches) {
        double directionMultiplier = distanceInches < 0.0 ? -1.0 : 1.0;
        double commandedForward = forwardCommand * directionMultiplier;
        double commandedStrafe = strafeCommand * directionMultiplier;
        double targetDistanceInches = Math.abs(distanceInches);

        if (targetDistanceInches == 0.0) {
            return true;
        }

        Pose currentPose = robot.drive.getPose();
        if (segmentStartPose == null && currentPose != null) {
            segmentStartPose = currentPose;
        }

        if (currentPose == null || segmentStartPose == null) {
            robot.drive.setTeleOpDrive(commandedForward, commandedStrafe, 0.0);
            return false;
        }

        double distanceMovedInches = getSegmentDistanceMovedInches(currentPose);
        if (distanceMovedInches >= targetDistanceInches) {
            return true;
        }

        robot.drive.setTeleOpDrive(commandedForward, commandedStrafe, 0.0);
        return false;
    }

    private double getSegmentDistanceMovedInches(Pose currentPose) {
        GoBildaPinpointDriver pinpoint = robot.hardware.getPinpoint();
        if (pinpoint != null) {
            pinpoint.update();
            Pose2D pinpointPose = pinpoint.getPosition();
            double currentXIn = pinpointPose.getX(DistanceUnit.INCH);
            double currentYIn = pinpointPose.getY(DistanceUnit.INCH);

            if (segmentPinpointStartXIn == null || segmentPinpointStartYIn == null) {
                segmentPinpointStartXIn = currentXIn;
                segmentPinpointStartYIn = currentYIn;
            }

            return Math.hypot(currentXIn - segmentPinpointStartXIn, currentYIn - segmentPinpointStartYIn);
        }

        return Math.hypot(
                currentPose.x() - segmentStartPose.x(),
                currentPose.y() - segmentStartPose.y()
        );
    }

    private void resetSegmentTracking() {
        segmentStartPose = null;
        segmentPinpointStartXIn = null;
        segmentPinpointStartYIn = null;
    }
}
