
package org.firstinspires.ftc.teamcode.v1.services;

import android.graphics.Color;
import android.util.Size;

import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.v1.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.v1.hardware.RobotHardwareNames;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.opencv.Circle;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;
import org.firstinspires.ftc.vision.opencv.ColorRange;
import org.firstinspires.ftc.vision.opencv.ImageRegion;
import org.firstinspires.ftc.teamcode.v1.config.VisionConfig;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * VisionService — owns vision lifecycle (camera + processors).
 *
 * Responsibilities:
 * - Open VisionPortal and processors in initialize()
 * - Expose detection snapshots to callers
 * - Close camera resources in stop()
 */
public class VisionService {

    private static final String TAG = "VisionService";

    private final RobotHardware hardware;
    private final Telemetry telemetry;
    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTagProcessor;
    private ColorBlobLocatorProcessor ballProcessor;
    private String initError;

    public VisionService(RobotHardware hardware, Telemetry telemetry) {
        this.hardware = hardware;
        this.telemetry = telemetry;
    }

    /**
     * Initializes vision stack in a fail-safe way.
     * Both processors share one VisionPortal — a webcam can only be opened once.
     */
    public void initialize() {
        initError = null;

        try {
            // Team standard: Logitech webcam only (no phone/device camera fallback).
            WebcamName webcam = hardware.getWebcam();

            if (webcam == null) {
                telemetry.addLine("[WARN] Vision webcam missing; continuing without camera.");
                return;
            }

            // Build both processors up front so they can share one portal.
            // The default SDK library includes BIOBUZZ AprilTag clusters.
            aprilTagProcessor = new AprilTagProcessor.Builder().build();

            aprilTagProcessor.setDecimation(
                    (float) VisionConfig.APRILTAG_DECIMATION
            );

            ballProcessor = new ColorBlobLocatorProcessor.Builder()
                    .setTargetColorRange(ColorRange.ARTIFACT_PURPLE)
                    .setContourMode(ColorBlobLocatorProcessor.ContourMode.EXTERNAL_ONLY)
                    .setRoi(ImageRegion.entireFrame())
                    .setDrawContours(true)
                    .setBoxFitColor(0)
                    .setCircleFitColor(Color.rgb(255, 255, 0))
                    .setBlurSize(5)
                    .setDilateSize(15)
                    .setErodeSize(15)
                    .setMorphOperationType(
                            ColorBlobLocatorProcessor.MorphOperationType.CLOSING
                    )
                    .build();

            // One portal, one camera open — add every processor here.
            visionPortal = new VisionPortal.Builder()
                    .setCamera(webcam)
                    .addProcessor(aprilTagProcessor)
                    .addProcessor(ballProcessor)
                    .setCameraResolution(new Size(320, 240))
                    .build();

        } catch (Throwable t) {
            RobotLog.ee(TAG, t, "Vision init failed; continuing without vision");

            telemetry.addLine(
                    "[WARN] Vision init failed; check webcam name/config and USB connection."
            );

            initError = t.getClass().getSimpleName() + ": " + t.getMessage();

            aprilTagProcessor = null;
            ballProcessor = null;
            visionPortal = null;
        }
    }

    /** Portal is up and ball processor is ready. AprilTag is a bonus — don't gate on it. */
    public boolean isAvailable() {
        return visionPortal != null && ballProcessor != null;
    }

    public String getInitError() {
        return initError;
    }

    public List<AprilTagDetection> getAprilTagDetections() {
        if (aprilTagProcessor == null) {
            return Collections.emptyList();
        }

        return Collections.unmodifiableList(
                new ArrayList<>(aprilTagProcessor.getDetections())
        );
    }

    /** Snapshot of one AprilTag or AprilTag cluster as seen this loop. */
    public static final class TagTarget {
        public final boolean isVisible;
        public final int id;
        public final String targetName;
        public final double normalizedXError;
        public final boolean hasPose;
        public final double rangeIn;
        public final double bearingDeg;

        public TagTarget(
                boolean isVisible,
                int id,
                double normalizedXError,
                boolean hasPose,
                double rangeIn,
                double bearingDeg
        ) {
            this(
                    isVisible,
                    id,
                    normalizedXError,
                    hasPose,
                    rangeIn,
                    bearingDeg,
                    isVisible ? "AprilTag " + id : "none"
            );
        }

        public TagTarget(
                boolean isVisible,
                int id,
                double normalizedXError,
                boolean hasPose,
                double rangeIn,
                double bearingDeg,
                String targetName
        ) {
            this.isVisible = isVisible;
            this.id = id;
            this.normalizedXError = normalizedXError;
            this.hasPose = hasPose;
            this.rangeIn = rangeIn;
            this.bearingDeg = bearingDeg;
            this.targetName = targetName;
        }

        public static TagTarget notVisible(int id) {
            return new TagTarget(
                    false,
                    id,
                    0.0,
                    false,
                    0.0,
                    0.0,
                    "none"
            );
        }
    }

    /**
     * Finds the tag with the given ID in the latest frame.
     * Kept for compatibility with code that still targets individual tags.
     */
    public TagTarget getAprilTagTarget(int tagId) {
        if (aprilTagProcessor == null) {
            return TagTarget.notVisible(tagId);
        }

        List<AprilTagDetection> detections = aprilTagProcessor.getDetections();

        if (detections == null) {
            return TagTarget.notVisible(tagId);
        }

        for (AprilTagDetection detection : detections) {
            if (!(detection instanceof AprilTagSingleDetection)) {
                continue;
            }

            AprilTagSingleDetection singleDetection =
                    (AprilTagSingleDetection) detection;

            if (singleDetection.id != tagId) {
                continue;
            }

            double frameCenterX = VisionConfig.BALL_CAMERA_WIDTH_PX * 0.5;

            double normalizedXError =
                    (singleDetection.center.x - frameCenterX) / frameCenterX;

            boolean hasPose =
                    singleDetection.metadata != null
                            && singleDetection.ftcPose != null;

            String name = singleDetection.metadata != null
                    ? singleDetection.metadata.name
                    : "AprilTag " + tagId;

            return new TagTarget(
                    true,
                    singleDetection.id,
                    normalizedXError,
                    hasPose,
                    hasPose ? singleDetection.ftcPose.range : 0.0,
                    hasPose ? singleDetection.ftcPose.bearing : 0.0,
                    name
            );
        }

        return TagTarget.notVisible(tagId);
    }

    /**
     * Finds the best scorable BIOBUZZ cluster for the selected alliance.
     *
     * Red alliance considers:
     * - RED SCORING
     * - RED AUDIENCE
     *
     * Blue alliance considers:
     * - BLUE AUDIENCE
     * - BLUE SCORING
     *
     * A cluster is considered scorable when its roll is between -90 and +90
     * degrees. If both alliance clusters are visible and scorable, the one
     * with the highest percentage of visible member tags is preferred.
     * If tied, the cluster closest to the camera center is preferred.
     */
    public TagTarget getAprilTagClusterTarget(boolean isRedAlliance) {
        if (aprilTagProcessor == null) {
            return TagTarget.notVisible(-1);
        }

        List<AprilTagDetection> detections = aprilTagProcessor.getDetections();

        if (detections == null || detections.isEmpty()) {
            return TagTarget.notVisible(-1);
        }

        String alliancePrefix = isRedAlliance ? "RED" : "BLUE";

        AprilTagClusterDetection bestCluster = null;
        double bestBearingAbs = Double.MAX_VALUE;

        for (AprilTagDetection detection : detections) {

            if (!(detection instanceof AprilTagClusterDetection)) {
                continue;
            }

            AprilTagClusterDetection cluster =
                    (AprilTagClusterDetection) detection;

            if (cluster.metadata == null || detection.ftcPose == null) {
                continue;
            }

            String clusterName = cluster.metadata.name;

            // Ignore clusters belonging to the opposing alliance.
            if (clusterName == null ||
                    !clusterName.startsWith(alliancePrefix)) {
                continue;
            }

            // Ignore upside-down cells.
            if (Math.abs(detection.ftcPose.roll) >= 90.0) {
                continue;
            }

            double bearingAbs = Math.abs(detection.ftcPose.bearing);

            // Prefer more visible member tags.
            // If tied, prefer the cluster nearest the center of the camera view.
            if (bestCluster == null
                    || cluster.percentClusterFound > bestCluster.percentClusterFound
                    || (cluster.percentClusterFound == bestCluster.percentClusterFound
                    && bearingAbs < bestBearingAbs)) {

                bestCluster = cluster;
                bestBearingAbs = bearingAbs;
            }
        }

        if (bestCluster == null) {
            return TagTarget.notVisible(-1);
        }

        double bearingDeg = bestCluster.ftcPose.bearing;

        // Positive error means the target is to the right.
        // sin(bearing) converts the angle into a normalized lateral error.
        double normalizedXError =
                Math.sin(Math.toRadians(bearingDeg));

        return new TagTarget(
                true,
                -1, // A cluster does not have one individual tag ID.
                normalizedXError,
                true,
                bestCluster.ftcPose.range,
                bearingDeg,
                bestCluster.metadata.name
        );
    }

    /** Comma-separated IDs/names of every tag or cluster in view. */
    public String describeVisibleTagIds() {
        List<AprilTagDetection> detections = getAprilTagDetections();

        if (detections.isEmpty()) {
            return "none";
        }

        StringBuilder ids = new StringBuilder();

        for (AprilTagDetection detection : detections) {
            if (ids.length() > 0) {
                ids.append(", ");
            }

            if (detection instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection single =
                        (AprilTagSingleDetection) detection;

                ids.append(single.id);

            } else if (detection instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection cluster =
                        (AprilTagClusterDetection) detection;

                ids.append(cluster.metadata.name);
            }
        }

        return ids.toString();
    }

    public static final class BallTarget {
        public final boolean isVisible;
        public final double normalizedXError;
        public final double radiusPx;
        public final double circularity;
        public final double circleFitX;
        public final double circleFitY;

        public BallTarget(
                boolean isVisible,
                double normalizedXError,
                double radiusPx,
                double circularity,
                double circleFitX,
                double circleFitY
        ) {
            this.isVisible = isVisible;
            this.normalizedXError = normalizedXError;
            this.radiusPx = radiusPx;
            this.circularity = circularity;
            this.circleFitX = circleFitX;
            this.circleFitY = circleFitY;
        }

        public static BallTarget notVisible() {
            return new BallTarget(
                    false,
                    0.0,
                    0.0,
                    0.0,
                    0.0,
                    0.0
            );
        }
    }

    public BallTarget getBallTarget() {
        if (ballProcessor == null) {
            return BallTarget.notVisible();
        }

        List<ColorBlobLocatorProcessor.Blob> blobs =
                new ArrayList<>(ballProcessor.getBlobs());

        ColorBlobLocatorProcessor.Util.filterByCriteria(
                ColorBlobLocatorProcessor.BlobCriteria.BY_CONTOUR_AREA,
                VisionConfig.BALL_MIN_CONTOUR_AREA_PX,
                VisionConfig.BALL_MAX_CONTOUR_AREA_PX,
                blobs
        );

        ColorBlobLocatorProcessor.Util.filterByCriteria(
                ColorBlobLocatorProcessor.BlobCriteria.BY_CIRCULARITY,
                VisionConfig.BALL_MIN_CIRCULARITY,
                1.0,
                blobs
        );

        if (blobs.isEmpty()) {
            return BallTarget.notVisible();
        }

        ColorBlobLocatorProcessor.Blob best = blobs.get(0);
        Circle circle = best.getCircle();

        double frameCenterX = VisionConfig.BALL_CAMERA_WIDTH_PX * 0.5;

        double normalizedXError =
                (circle.getX() - frameCenterX) / frameCenterX;

        return new BallTarget(
                true,
                normalizedXError,
                circle.getRadius(),
                best.getCircularity(),
                circle.getX(),
                circle.getY()
        );
    }

    /** Stops and releases vision resources. */
    public void stop() {
        if (visionPortal != null) {
            visionPortal.close();
            visionPortal = null;
        }

        aprilTagProcessor = null;
        ballProcessor = null;
    }
}
