
package org.firstinspires.ftc.teamcode.v1.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

public class AimingSubsystem {

    // =====================================================
    // GOAL COORDINATES
    // =====================================================

    // Fixed Blue CELL goal for initial testing.
    private static final double GOAL_X = 60.0;
    private static final double GOAL_Y = 54.0;


    // =====================================================
    // MOTOR AND ENCODER SETTINGS
    // =====================================================

    // Encoder counts for one motor revolution.
    private static final double COUNTS_PER_REVOLUTION = 538.0;

    // Motor revolutions per aiming gear revolution.
    // Leave at 1.0 until the gear ratio is measured.
    private static final double GEAR_RATIO = 1.0;

    // Set to -1 if the motor turns opposite to the
    // calculated aiming direction.
    private static final double DIRECTION_SIGN = 1.0;

    // Motor power while moving to target.
    private static final double MOTOR_POWER = 0.20;

    // Ignore tiny target changes.
    private static final int TARGET_UPDATE_THRESHOLD = 2;

    // One full revolution of total available travel,
    // centered around the zero position.
    private static final int MAX_COUNTS =
            (int) (COUNTS_PER_REVOLUTION * GEAR_RATIO / 2.0);


    // =====================================================
    // INTERNAL STATE
    // =====================================================

    private final DcMotorEx aimMotor;

    private boolean enabled = false;
    private boolean poseInitialized = false;

    private int targetCounts = 0;
    private double alpha = 0;
    private double beta = 0;
    private double deltaX = 0;
    private double deltaY = 0;
    private double targetAngle = 0;

    private double lastRobotX = 0.0;
    private double lastRobotY = 0.0;
    private double lastRobotHeading = 0.0;


    // =====================================================
    // CONSTRUCTOR
    // =====================================================

    public AimingSubsystem(DcMotorEx aimMotor) {

        this.aimMotor = aimMotor;

        aimMotor.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE
        );

        aimMotor.setPower(0);

        aimMotor.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER
        );
    }


    // =====================================================
    // ZEROING
    // =====================================================

    // Call this ONLY when the arrow is physically pointing
    // straight forward.
    public void homeAtZero() {

        aimMotor.setPower(0);

        aimMotor.setMode(
                DcMotor.RunMode.STOP_AND_RESET_ENCODER
        );

        aimMotor.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER
        );

        targetCounts = 0;
        poseInitialized = false;
    }


    // =====================================================
    // ENABLE / DISABLE
    // =====================================================

    public void enable() {

        enabled = true;

        aimMotor.setTargetPosition(
                aimMotor.getCurrentPosition()
        );

        aimMotor.setMode(
                DcMotor.RunMode.RUN_TO_POSITION
        );

        aimMotor.setPower(MOTOR_POWER);
    }


    public void disable() {

        enabled = false;

        aimMotor.setPower(0);

        aimMotor.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER
        );
    }


    // =====================================================
    // INITIALIZE FROM ROBOT POSE
    // =====================================================

    public void initializeFromPose(
            double robotX,
            double robotY,
            double robotHeadingDegrees) {

        if (!validPose(robotX, robotY, robotHeadingDegrees)) {
            return;
        }

        poseInitialized = true;

        update(
                robotX,
                robotY,
                robotHeadingDegrees
        );
    }


    // =====================================================
    // MAIN AIMING UPDATE
    // =====================================================

    public void update(
            double robotX,
            double robotY,
            double robotHeadingDegrees) {

        poseInitialized = true;
        // -------------------------------------------------
        // STEP 1: Calculate distance components to goal
        // -------------------------------------------------
        deltaX = GOAL_X - robotX;
        deltaY = GOAL_Y - robotY;

        // -------------------------------------------------
        // STEP 2: Calculate Beta
        // -------------------------------------------------

        // Signed angle from robot-forward (+Y) direction.
        // Positive = right.
        // Negative = left.

        beta = Math.toDegrees(
                Math.atan2(deltaX, deltaY)
        );


        // -------------------------------------------------
        // STEP 3: Calculate Alpha
        // -------------------------------------------------

        alpha = 90.0 - robotHeadingDegrees;


        // -------------------------------------------------
        // STEP 4: Calculate turret correction
        // -------------------------------------------------

        // Relative correction = Beta - Alpha.

        targetAngle = beta - alpha;


        // -------------------------------------------------
        // STEP 5: Normalize angle
        // -------------------------------------------------

        targetAngle = normalizeAngle(targetAngle);


        // -------------------------------------------------
        // STEP 6: Convert angle to motor encoder counts
        // -------------------------------------------------

        double countsPerDegree =
                (COUNTS_PER_REVOLUTION * GEAR_RATIO) / 360.0;

        int calculatedTargetCounts = (int) Math.round(
                targetAngle
                        * countsPerDegree
                        * DIRECTION_SIGN
        );


        // -------------------------------------------------
        // STEP 7: Apply mechanical travel limits
        // -------------------------------------------------

        calculatedTargetCounts = Math.max(
                -MAX_COUNTS,
                Math.min(MAX_COUNTS, calculatedTargetCounts)
        );


        // -------------------------------------------------
        // STEP 8: Update motor target
        // -------------------------------------------------

        if (Math.abs(calculatedTargetCounts - targetCounts)
                >= TARGET_UPDATE_THRESHOLD) {

            targetCounts = calculatedTargetCounts;

            aimMotor.setTargetPosition(targetCounts);
        }

        if (aimMotor.getMode() != DcMotor.RunMode.RUN_TO_POSITION) {
            aimMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        }

        aimMotor.setPower(MOTOR_POWER);
    }


    // =====================================================
    // ANGLE NORMALIZATION
    // =====================================================

    private double normalizeAngle(double angle) {

        while (angle > 180.0) {
            angle -= 360.0;
        }

        while (angle < -180.0) {
            angle += 360.0;
        }

        return angle;
    }


    // =====================================================
    // POSE VALIDATION
    // =====================================================

    private boolean validPose(
            double x,
            double y,
            double heading) {

        return !Double.isNaN(x)
                && !Double.isNaN(y)
                && !Double.isNaN(heading)
                && !Double.isInfinite(x)
                && !Double.isInfinite(y)
                && !Double.isInfinite(heading);
    }


    // =====================================================
    // GETTERS FOR TELEMETRY
    // =====================================================

    public boolean isEnabled() {
        return enabled;
    }

    public boolean isPoseInitialized() {
        return poseInitialized;
    }

    public int getEncoderCounts() {
        return aimMotor.getCurrentPosition();
    }

    public int getTargetCounts() {
        return targetCounts;
    }

    public int getPositionError() {
        return targetCounts - aimMotor.getCurrentPosition();
    }

    public double getTurretPosition() {
        return aimMotor.getCurrentPosition()
                / (COUNTS_PER_REVOLUTION * GEAR_RATIO);
    }

    public double getTargetAngleDegrees() {
        return targetCounts
                * 360.0
                / (COUNTS_PER_REVOLUTION * GEAR_RATIO)
                * DIRECTION_SIGN;
    }

    public double getLastRobotX() {
        return lastRobotX;
    }

    public double getLastRobotY() {
        return lastRobotY;
    }

    public double getLastRobotHeading() {
        return lastRobotHeading;
    }
    public double getRobotAlpha() {
        return alpha;
    }

    public double getRobotBeta() {
        return beta;
    }
    public double getRobotDeltaX() {
        return deltaX;
    }
    public double getRobotDeltaY() {
        return deltaY;
    }
    public double getRobotTargetAngle() {
        return targetAngle;
    }

    public boolean isAtTarget() {
        return Math.abs(getPositionError()) <= 2;
    }
}
