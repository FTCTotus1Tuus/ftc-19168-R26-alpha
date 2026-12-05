
package org.firstinspires.ftc.teamcode.v1.config;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.teamcode.v1.hardware.RobotHardwareNames;

/**
 * VisionConfig — camera + AprilTag tuning constants.
 * Keep this class constants-only; vision behavior belongs in VisionService.
 */
@Config
public final class VisionConfig {

    private VisionConfig() {
    }

    // Camera name mirrors the canonical hardware name used by RobotHardware.
    // public static String CAMERA_NAME = RobotHardwareNames.WEBCAM_NAME;

    // BIOBUZZ AprilTag Clusters (FTC SDK 12.0+)
    // Clusters are identified by their metadata name, not individual tag IDs.

    public static String APRILTAG_CLUSTER_RED_SCORING = "RED SCORING";
    public static String APRILTAG_CLUSTER_RED_AUDIENCE = "RED AUDIENCE";

    public static String APRILTAG_CLUSTER_BLUE_AUDIENCE = "BLUE AUDIENCE";
    public static String APRILTAG_CLUSTER_BLUE_SCORING = "BLUE SCORING";

    // AprilTag decimation: 1 = longest range / slowest, 3 = shortest range / fastest.
    // Applied at INIT only — re-init the OpMode after changing it on the dashboard.
    public static double APRILTAG_DECIMATION = 2;

    // Camera exposure/gain placeholders for future manual tuning.
    public static boolean USE_MANUAL_EXPOSURE = false;
    public static int EXPOSURE_MS = 8;
    public static int GAIN = 120;

    // Vision timeout defaults for fail-safe autonomous logic.
    public static double INIT_TIMEOUT_S = 1.0;
    public static double DETECTION_TIMEOUT_S = 0.5;

    // Ball detection + seek tuning
    public static double BALL_MIN_CONTOUR_AREA_PX = 20; // was 150
    public static double BALL_MAX_CONTOUR_AREA_PX = 20000;
    public static double BALL_MIN_CIRCULARITY = 0.3;

    public static int BALL_CAMERA_WIDTH_PX = 320;

}
