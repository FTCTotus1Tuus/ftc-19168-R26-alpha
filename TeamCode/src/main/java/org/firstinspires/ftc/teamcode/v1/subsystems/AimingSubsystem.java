package org.firstinspires.ftc.teamcode.v1.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.v1.config.AimingConfig;
import org.firstinspires.ftc.teamcode.v1.hardware.RobotHardware;

public class AimingSubsystem {

    // =========================================
    // HARDWARE
    // =========================================

    private final RobotHardware hardware;


    // =========================================
    // INTERNAL STATE
    // =========================================

    private boolean enabled = false;
    private boolean poseInitialized = false;

    private int targetCounts = 0;

    private double goalX = 0.0;
    private double goalY = 0.0;

    private String selectedGoal = "NONE";

    private double alpha = 0.0;
    private double beta = 0.0;

    private double deltaX = 0.0;
    private double deltaY = 0.0;

    private double targetAngle = 0.0;

    private double lastRobotX = 0.0;
    private double lastRobotY = 0.0;
    private double lastRobotHeading = 0.0;


    // =========================================
    // CONSTRUCTOR
    // =========================================

    public AimingSubsystem(
            HardwareMap hardwareMap,
            RobotHardware hardware) {

        this.hardware = hardware;
    }


    // =========================================
    // HARDWARE ACCESS
    // =========================================

    private DcMotorEx getAimMotor() {
        return hardware.getAimingMotor();
    }


    // =========================================
    // INITIALIZATION
    // =========================================

    public void initialize() {

        DcMotorEx aimMotor = getAimMotor();

        aimMotor.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE
        );

        aimMotor.setPower(0);

        aimMotor.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER
        );

        enabled = false;
        poseInitialized = false;
        targetCounts = 0;
    }


    // =========================================
    // ZEROING
    // =========================================

    // Call ONLY when the turret arrow is physically
    // pointing straight forward.

    public void homeAtZero() {

        DcMotorEx aimMotor = getAimMotor();

        aimMotor.setPower(0);

        aimMotor.setMode(
                DcMotor.RunMode.STOP_AND_RESET_ENCODER
        );

        aimMotor.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER
        );

        targetCounts = 0;
        targetAngle = 0.0;
        poseInitialized = false;
    }


    // =========================================
    // ENABLE / DISABLE
    // =========================================

    public void enable() {

        DcMotorEx aimMotor = getAimMotor();

        enabled = true;

        // Hold the current position until the first
        // valid aiming update arrives.
        targetCounts = aimMotor.getCurrentPosition();

        aimMotor.setTargetPosition(targetCounts);

        aimMotor.setMode(
                DcMotor.RunMode.RUN_TO_POSITION
        );

        aimMotor.setPower(getMotorPower());
    }


    public void disable() {

        enabled = false;

        DcMotorEx aimMotor = getAimMotor();

        aimMotor.setPower(0);

        aimMotor.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER
        );
    }


    // =========================================
    // INITIALIZE FROM ROBOT POSE
    // =========================================

    public void initializeFromPose(
            double robotX,
            double robotY,
            double robotHeadingDegrees) {

        if (!validPose(
                robotX,
                robotY,
                robotHeadingDegrees)) {
            return;
        }

        poseInitialized = true;

        update(
                robotX,
                robotY,
                robotHeadingDegrees
        );
    }


    // =========================================
    // MAIN AIMING UPDATE
    // =========================================

    public void update(
            double robotX,
            double robotY,
            double robotHeadingDegrees) {

        if (!validPose(
                robotX,
                robotY,
                robotHeadingDegrees)) {
            return;
        }

        poseInitialized = true;

        lastRobotX = robotX;
        lastRobotY = robotY;
        lastRobotHeading = robotHeadingDegrees;


        // -----------------------------------------
        // STEP 1: Select the correct goal
        // -----------------------------------------

        selectGoal(robotY);


        // -----------------------------------------
        // STEP 2: Calculate distance components
        // -----------------------------------------

        deltaX = goalX - robotX;
        deltaY = goalY - robotY;


        // -----------------------------------------
        // STEP 3: Calculate Beta
        // -----------------------------------------

        // Signed angle from robot-forward (+Y).
        // Positive = right.
        // Negative = left.

        beta = Math.toDegrees(
                Math.atan2(deltaX, deltaY)
        );


        // -----------------------------------------
        // STEP 4: Calculate Alpha
        // -----------------------------------------

        alpha = 90.0 - robotHeadingDegrees;


        // -----------------------------------------
        // STEP 5: Calculate turret correction
        // -----------------------------------------

        targetAngle = beta - alpha + AimingConfig.ANGLE_OFFSET;


        // -----------------------------------------
        // STEP 6: Normalize angle
        // -----------------------------------------

        targetAngle = normalizeAngle(targetAngle);


        // -----------------------------------------
        // STEP 7: Convert angle to encoder counts
        // -----------------------------------------

        double countsPerDegree =
                (AimingConfig.COUNTS_PER_REVOLUTION
                        * AimingConfig.GEAR_RATIO) / 360.0;

        int calculatedTargetCounts = (int) Math.round(
                targetAngle
                        * countsPerDegree
                        * AimingConfig.DIRECTION_SIGN
        );


        // -----------------------------------------
        // STEP 8: Apply mechanical travel limits
        // -----------------------------------------

        int maxCounts = getMaxCounts();

        calculatedTargetCounts = Math.max(
                -maxCounts,
                Math.min(maxCounts, calculatedTargetCounts)
        );


        // -----------------------------------------
        // STEP 9: Update motor target
        // -----------------------------------------

        if (Math.abs(calculatedTargetCounts - targetCounts)
                >= AimingConfig.TARGET_UPDATE_THRESHOLD) {

            targetCounts = calculatedTargetCounts;

            if (enabled) {
                getAimMotor().setTargetPosition(targetCounts);
            }
        }


        // -----------------------------------------
        // STEP 10: Maintain motor control
        // -----------------------------------------

        if (enabled) {

            DcMotorEx aimMotor = getAimMotor();

            if (aimMotor.getMode()
                    != DcMotor.RunMode.RUN_TO_POSITION) {

                aimMotor.setMode(
                        DcMotor.RunMode.RUN_TO_POSITION
                );
            }

            aimMotor.setPower(getMotorPower());
        }
    }


    // =========================================
    // GOAL SELECTION
    // =========================================

    private void selectGoal(double robotY) {

        boolean isRed =
                AimingConfig.ALLIANCE_COLOR.equalsIgnoreCase("RED");

        boolean isBlue =
                AimingConfig.ALLIANCE_COLOR.equalsIgnoreCase("BLUE");

        boolean isNear =
                robotY < AimingConfig.NEAR_FAR_Y_THRESHOLD;


        if (isRed && isNear) {

            goalX = AimingConfig.RED_NEAR_GOAL_X;
            goalY = AimingConfig.RED_NEAR_GOAL_Y;
            selectedGoal = "RED NEAR";

        } else if (isRed) {

            goalX = AimingConfig.RED_FAR_GOAL_X;
            goalY = AimingConfig.RED_FAR_GOAL_Y;
            selectedGoal = "RED FAR";

        } else if (isBlue && isNear) {

            goalX = AimingConfig.BLUE_NEAR_GOAL_X;
            goalY = AimingConfig.BLUE_NEAR_GOAL_Y;
            selectedGoal = "BLUE NEAR";

        } else if (isBlue) {

            goalX = AimingConfig.BLUE_FAR_GOAL_X;
            goalY = AimingConfig.BLUE_FAR_GOAL_Y;
            selectedGoal = "BLUE FAR";

        } else {

            // Invalid alliance setting: do not silently
            // select an unintended goal.
            selectedGoal = "INVALID ALLIANCE";
        }
    }


    // =========================================
    // CONFIGURATION HELPERS
    // =========================================

    private int getMaxCounts() {

        double countsPerDegree =
                (AimingConfig.COUNTS_PER_REVOLUTION
                        * AimingConfig.GEAR_RATIO) / 360.0;

        return (int) Math.round(
                countsPerDegree
                        * AimingConfig.MAX_AIM_ANGLE_DEGREES
        );
    }


    private double getMotorPower() {

        return Math.max(
                0.0,
                Math.min(1.0, Math.abs(AimingConfig.MOTOR_POWER))
        );
    }


    // =========================================
    // ANGLE NORMALIZATION
    // =========================================

    private double normalizeAngle(double angle) {

        while (angle > 180.0) {
            angle -= 360.0;
        }

        while (angle < -180.0) {
            angle += 360.0;
        }

        return angle;
    }


    // =========================================
    // POSE VALIDATION
    // =========================================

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


    // =========================================
    // TELEMETRY GETTERS
    // =========================================

    public boolean isEnabled() {
        return enabled;
    }

    public boolean isPoseInitialized() {
        return poseInitialized;
    }

    public String getSelectedGoal() {
        return selectedGoal;
    }

    public double getGoalX() {
        return goalX;
    }

    public double getGoalY() {
        return goalY;
    }

    public int getEncoderCounts() {
        return getAimMotor().getCurrentPosition();
    }

    public int getTargetCounts() {
        return targetCounts;
    }

    public int getPositionError() {
        return targetCounts - getEncoderCounts();
    }

    public double getTurretPosition() {

        return getEncoderCounts()
                / (AimingConfig.COUNTS_PER_REVOLUTION
                * AimingConfig.GEAR_RATIO);
    }

    public double getTargetAngleDegrees() {

        return targetCounts
                * 360.0
                / (AimingConfig.COUNTS_PER_REVOLUTION
                * AimingConfig.GEAR_RATIO)
                * AimingConfig.DIRECTION_SIGN;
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

        return Math.abs(getPositionError())
                <= AimingConfig.AT_TARGET_TOLERANCE_COUNTS;
    }


    // =========================================
    // STOP
    // =========================================

    public void stop() {
        disable();
    }
}