package org.firstinspires.ftc.teamcode.v1.services;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.v1.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.v1.subsystems.DriveSubsystem;

/**
 * LocalizationService — owns robot localization lifecycle.
 *
 * Planned responsibilities:
 * - initialize and validate Pinpoint / odometry hardware
 * - seed follower pose from persisted or sensor pose
 * - provide safe fallback behavior if localization hardware is unavailable
 */
public class LocalizationService {

    private static final String TAG = "LocalizationService";

    private final RobotHardware hardware;
    private final DriveSubsystem drive;
    private final PreferencesService preferences;
    private final Telemetry telemetry;
    private boolean usingPinpoint;
    private String status = "Not initialized";

    public LocalizationService(RobotHardware hardware,
                               DriveSubsystem drive,
                               PreferencesService preferences,
                               Telemetry telemetry) {
        this.hardware = hardware;
        this.drive = drive;
        this.preferences = preferences;
        this.telemetry = telemetry;
    }

    /**
     * Initializes localization hardware and seeds the follower pose.
     * This method is intentionally fail-safe; startup continues even if Pinpoint is unavailable.
     */
    public void initialize() {
        usingPinpoint = false;
        try {
            GoBildaPinpointDriver pinpoint = hardware.getPinpoint();
            Pose savedPose = preferences.getSavedPose();
            if (savedPose != null) {
                if (pinpoint != null) {
                    pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, savedPose.x(), savedPose.y(), AngleUnit.RADIANS, savedPose.heading()));
                    pinpoint.update();
                }
                if (drive.isAvailable()) {
                    drive.setStartingPose(savedPose);
                }
                status = "Seeded from saved pose (Pinpoint missing)";
                usingPinpoint = (pinpoint != null);
                return;
            }

            Pose defaultStart = new Pose(8.5,8.5,0.0);
            if (pinpoint != null) {
                pinpoint.setPosition(new Pose2D(
                        DistanceUnit.INCH,
                        8.5,
                        8.5,
                        AngleUnit.DEGREES,
                        0.0));
                pinpoint.update();
                usingPinpoint = true;
            }
            //pinpoint.resetPosAndIMU();
            if (drive.isAvailable()) {
                drive.setStartingPose(defaultStart);
            }
            status = (pinpoint != null)
                    ? "Seeded from default start pose (8.5, 8.5, 0)"
                    : "Seeded from default start pose (Pinpoint Missing)";
        } catch (Throwable t) {
            RobotLog.ee(TAG, t, "Localization init failed; continuing without localization service");
            telemetry.addLine("[WARN] Localization init failed; using fallback behavior.");
            status = "Fallback after init error";
        }
    }

    /**
     * Resets the robot's tracked pose to the field origin (0 in, 0 in, 0°).
     *
     * <p>Call this at the start of a TeleOp OpMode (after {@code initRobot()}, before
     * {@code waitForStart()}) so the robot always begins tracking from a known reference
     * point regardless of any pose that was saved during Autonomous.
     *
     * <p>If the Pinpoint is available it is also reset so its internal odometer
     * and IMU both restart from zero, keeping the hardware and software in sync.
     */
    public void resetToOrigin() {
        try {
            // 1. Reset the pinpoint odometry position
            GoBildaPinpointDriver pinpoint = hardware.getPinpoint();
            if (pinpoint != null) {
                pinpoint.setPosition(new Pose2D(
                        DistanceUnit.INCH,
                        8.5,
                        8.5,
                        AngleUnit.DEGREES,
                        0
                ));
                pinpoint.update();
            }
            // 2. set pedropathing
            Pose origin = new Pose(8.5, 8.5, 0);
            //if (drive.isAvailable()) {
                drive.setPose(origin);

            //}
            status = "Reset to origin (8.5, 8.5, 0°)";
            RobotLog.ii(TAG, "Pose reset to field origin");
        } catch (Throwable t) {
            RobotLog.ee(TAG, t, "resetToOrigin failed; pose may be stale");
            status = "resetToOrigin failed: " + t.getMessage();
        }
    }

    public boolean isUsingPinpoint() {
        return usingPinpoint;
    }

    public String getStatus() {
        return status;
    }

    /** Stops localization resources if needed. */
    public void stop() {
        // TODO: add pinpoint stream/telemetry shutdown here if future SDK versions require it.
    }
}

