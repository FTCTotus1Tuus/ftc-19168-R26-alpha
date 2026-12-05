package org.firstinspires.ftc.teamcode.v1.opmodes;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.v1.config.DriveConfig;
import org.firstinspires.ftc.teamcode.v1.config.AimConfig;
import org.firstinspires.ftc.teamcode.v1.config.IntakeConfig;
import org.firstinspires.ftc.teamcode.v1.config.ShootingConfig;
import org.firstinspires.ftc.teamcode.v1.config.TeleOpMode_ballseekConfig;
import org.firstinspires.ftc.teamcode.v1.services.VisionService;

@TeleOp(name = "TeleOp Pollen Spinner", group = "v1")
public class TeleOp_PollenSpinner extends RobotOpMode {

    // Field-centric mode toggle state.
    private boolean isFieldCentric = false;
    private boolean prevBackPressed = false;
    private boolean isSeekMode = false;

    private boolean prevAButtonPressed = false;
    private boolean prevBButtonPressed = false;
    private boolean prevXButtonPressed = false;
    private boolean isIntakeKillSwitchOn = false;

    private boolean prevBallWasCentered = false;
    private boolean prevBallWasVisible = false;
    private boolean prevBallWasClose = false;
    private boolean isReturnToLocationAMode = false;

    private boolean autoForwardMode = false;
    private boolean isBallDetected = false;
    private boolean isRawBallDetected = false;
    private boolean isBallDetectionCandidate = false;

    private boolean prevStartPressed = false;

    private ElapsedTime autoForwardTimer;
    private ElapsedTime ballVisibleTimer;
    private ElapsedTime ballDetectConfirmTimer;
    private ElapsedTime deliverDwellTimer;

    /*
     * Pollen gate continuous-rotation settings.
     *
     * These are Servo.setPosition() values, not positional servo angles.
     * Adjust POLLEN_GATE_SPEED to control rotation speed.
     * Adjust POLLEN_GATE_STOP until the servo remains completely still.
     * POLLEN_GATE_REVOLUTION_SEC must be measured on the actual robot.
     */
    private static final double POLLEN_GATE_SPEED = 0.65;
    private static final double POLLEN_GATE_STOP = 0.50;
    private static final double POLLEN_GATE_REVOLUTION_SEC = 1.20;

    private ElapsedTime pollenGateRotationTimer;
    private boolean pollenGateRotationActive = false;
    private boolean pollenGateFinishing = false;
    private double pollenGateStopAtSec = 0.0;

    private double forward = 0;
    private double turn = 0;
    private int backButtonState = 0;

    private enum SeekState {
        SEEK_BALL,
        RETURN_TO_LOCATION_A,
        DWELL_AT_LOCATION_A
    }

    private SeekState seekState = SeekState.SEEK_BALL;

    @Override
    public void runOpMode() throws InterruptedException {
        initRobot();

        if (robot.drive.isAvailable()) {
            telemetry.addLine("Ready");
        } else {
            telemetry.addLine("Drive unavailable — check motor config and re-init.");
        }

        telemetry.update();

        autoForwardTimer = new ElapsedTime(ElapsedTime.Resolution.SECONDS);
        ballVisibleTimer = new ElapsedTime(ElapsedTime.Resolution.SECONDS);
        ballDetectConfirmTimer = new ElapsedTime(ElapsedTime.Resolution.SECONDS);
        deliverDwellTimer = new ElapsedTime(ElapsedTime.Resolution.SECONDS);
        pollenGateRotationTimer = new ElapsedTime(ElapsedTime.Resolution.SECONDS);

        waitForStart();

        if (isStopRequested()) {
            stopRobot();
            return;
        }

        // Latch current button levels so held buttons at START do not trigger
        // one-time rising-edge actions on the first loop.
        prevAButtonPressed = gamepad1.a;
        prevBButtonPressed = gamepad2.b;
        prevXButtonPressed = gamepad2.x;
        prevBackPressed = gamepad1.back;
        prevStartPressed = gamepad1.start;

        pollenGateRotationActive = false;
        pollenGateFinishing = false;
        pollenGateStopAtSec = 0.0;
        pollenGateRotationTimer.reset();

        while (opModeIsActive() && !isStopRequested()) {

            // 1. Clear bulk cache.
            robot.hardware.clearBulkCache();

            // 2. Advance Pedro Pathing.
            robot.drive.update();

            // 3. Toggle field-centric mode on rising edge of gamepad1.back.
            boolean backPressed = gamepad1.back;

            if (backPressed && !prevBackPressed) {
                backButtonState++;
            }

            prevBackPressed = backPressed;

            if (backButtonState == 3) {
                backButtonState = 0;
            }

            if (backButtonState == 0) {
                isFieldCentric = false;
            }

            if (backButtonState == 1) {
                isFieldCentric = true;
                DriveConfig.TELEOP_FIELD_CENTRIC_IS_RED_ALLIANCE = false;
            }

            if (backButtonState == 2) {
                isFieldCentric = true;
                DriveConfig.TELEOP_FIELD_CENTRIC_IS_RED_ALLIANCE = true;
            }

            // Gamepad2 Y controls the flower scoop.
            if (gamepad2.y) {
                robot.intake.scoopServoPos(IntakeConfig.FLOWER_SCOOP_UP);
            } else {
                robot.intake.scoopServoPos(IntakeConfig.FLOWER_SCOOP_DOWN);
            }
            // Reset odometry to origin on rising edge of gamepad1.start.
            boolean startPressed = gamepad1.start;

            if (startPressed && !prevStartPressed) {
                robot.localization.resetToOrigin();
            }

            prevStartPressed = startPressed;

            // Toggle ball-seek mode on rising edge of gamepad1.a.
            boolean aPressed = gamepad1.a;

            if (aPressed && !prevAButtonPressed) {
                isSeekMode = !isSeekMode;

                if (isSeekMode) {
                    seekState = SeekState.SEEK_BALL;
                } else {
                    exitSeekMode();
                }
            }

            prevAButtonPressed = aPressed;

            // Intake reverse.
            boolean isIntakeReverseRequested = gamepad2.b;
            prevBButtonPressed = isIntakeReverseRequested;

            // Intake kill switch on rising edge of gamepad2.x.
            boolean xPressed = gamepad2.x;

            if (xPressed && !prevXButtonPressed) {
                isIntakeKillSwitchOn = !isIntakeKillSwitchOn;
            }

            prevXButtonPressed = xPressed;

            // Shooting controls.
            boolean isShootRequested = gamepad2.right_trigger > 0.5 || gamepad1.left_trigger > 0.5;

            // Pollen spinner and Nectar Gate control.
            boolean isGateOpenRequested = gamepad2.left_trigger > 0.1;

            // 4. Ball scanning.
            VisionService.BallTarget target = robot.vision.getBallTarget();

            // Time-based movement when a ball is visible, centered, and close.
            if (isSeekMode && seekState == SeekState.SEEK_BALL) {

                if (target.isVisible) {
                    ballVisibleTimer.reset();
                    prevBallWasVisible = true;

                    // Steering proportional to horizontal error.
                    turn = Range.clip(
                            target.normalizedXError
                                    * TeleOpMode_ballseekConfig.BALL_SEEK_TURN_KP,
                            -TeleOpMode_ballseekConfig.BALL_SEEK_TURN_MAX,
                            TeleOpMode_ballseekConfig.BALL_SEEK_TURN_MAX
                    );

                    // Approach: slow down as the ball appears larger.
                    double radiusError =
                            TeleOpMode_ballseekConfig.BALL_TARGET_RADIUS_PX
                                    - target.radiusPx;

                    forward = Range.clip(
                            radiusError
                                    * TeleOpMode_ballseekConfig.BALL_SEEK_FORWARD_KP,
                            0.0,
                            TeleOpMode_ballseekConfig.BALL_SEEK_FORWARD_MAX
                    );

                    // If close enough, continue forward.
                    if (target.radiusPx
                            >= TeleOpMode_ballseekConfig.BALL_TARGET_RADIUS_PX) {
                        forward = TeleOpMode_ballseekConfig.BALL_SEEK_FORWARD_MAX;
                        prevBallWasClose = true;
                    }

                    // If centered, stop turning.
                    if (Math.abs(target.normalizedXError)
                            <= TeleOpMode_ballseekConfig.BALL_CENTER_TOLERANCE) {
                        turn = 0.0;
                        prevBallWasCentered = true;
                    }

                    if (prevBallWasClose && prevBallWasCentered) {
                        autoForwardMode = true;
                        autoForwardTimer.reset();
                    }

                } else if (ballVisibleTimer.time()
                        > TeleOpMode_ballseekConfig.BALL_VISIBLE_SEC) {

                    prevBallWasVisible = false;
                    prevBallWasCentered = false;
                    prevBallWasClose = false;

                    // Target lost: scan slowly in place.
                    forward = 0.0;

                    if (Math.signum(turn) == 0) {
                        turn = TeleOpMode_ballseekConfig.BALL_SEARCH_TURN;
                    } else {
                        turn = Math.signum(turn)
                                * TeleOpMode_ballseekConfig.BALL_SEARCH_TURN;
                    }
                }

                if (autoForwardMode) {
                    if (autoForwardTimer.time()
                            >= TeleOpMode_ballseekConfig.BALL_TIMER_SEC) {
                        autoForwardMode = false;
                    } else {
                        forward = TeleOpMode_ballseekConfig.BALL_SEEK_FORWARD_MAX;
                        turn = 0.0;
                    }
                }

                /*
                 * Post-intake ball detection can be added here when the
                 * color/distance sensor setup is enabled.
                 */

                // Ball collected: start the return path once.
                if (isBallDetected) {
                    Pose pathStartPose = robot.drive.getPose();
                    Pose locationA = PoseFactory.degrees().of(96, 96, 70);

                    if (pathStartPose != null) {
                        Path parkPath = line(pathStartPose, locationA)
                                .linear(pathStartPose, locationA);

                        robot.drive.followPath(parkPath);

                        seekState = SeekState.RETURN_TO_LOCATION_A;
                        isReturnToLocationAMode = true;
                        autoForwardMode = false;
                        forward = 0.0;
                        turn = 0.0;
                    }
                }
            }

            // Driver override: any stick movement exits ball-seek mode.
            boolean isDriverOverrideRequested =
                    Math.hypot(gamepad1.left_stick_x, gamepad1.left_stick_y)
                            > DriveConfig.TELEOP_DRIVE_DEADZONE
                            || Math.abs(gamepad1.right_stick_x)
                            > DriveConfig.TELEOP_DRIVE_DEADZONE;

            if (isSeekMode && isDriverOverrideRequested) {
                isSeekMode = false;
                exitSeekMode();
            }

            // Auto-aim: hold gamepad1.left_bumper.
            boolean isAimRequested = gamepad1.left_bumper;

            VisionService.TagTarget goalTag =
                    robot.vision.getAprilTagClusterTarget(
                            DriveConfig.TELEOP_FIELD_CENTRIC_IS_RED_ALLIANCE
                    );

            if (isAimRequested && isSeekMode) {
                isSeekMode = false;
                exitSeekMode();
            }

            Double aimTurnOverride = null;
            boolean isAimedAtGoal = false;

            if (isAimRequested && goalTag.isVisible) {
                double aimError =
                        goalTag.normalizedXError - AimConfig.AIM_X_OFFSET;

                isAimedAtGoal =
                        Math.abs(aimError) <= AimConfig.AIM_CENTER_TOLERANCE;

                aimTurnOverride =
                        isAimedAtGoal ? 0.0 : -computeAimTurn(aimError);
            }

            // Drive and mechanism control.
            if (!isSeekMode) {

                applyTeleOpDrive(
                        gamepad1.left_stick_y,
                        gamepad1.left_stick_x,
                        gamepad1.right_stick_x,
                        gamepad1.right_trigger,
                        DriveConfig.TELEOP_DRIVE_DEADZONE,
                        DriveConfig.TELEOP_INPUT_EXPONENT_FORWARD,
                        DriveConfig.TELEOP_INPUT_EXPONENT_STRAFE,
                        DriveConfig.TELEOP_SPEED_SCALE,
                        DriveConfig.TELEOP_SPEED_SCALE_TURN,
                        DriveConfig.TELEOP_ROTATION_SCALE,
                        DriveConfig.TELEOP_PRECISION_SCALE,
                        DriveConfig.TELEOP_FIELD_CENTRIC_IS_RED_ALLIANCE,
                        DriveConfig.TELEOP_FIELD_CENTRIC_RED_OFFSET_RAD,
                        DriveConfig.TELEOP_FIELD_CENTRIC_BLUE_OFFSET_RAD,
                        isFieldCentric,
                        robot.drive.getPose(),
                        false,
                        aimTurnOverride
                );

            } else {

                if (seekState == SeekState.SEEK_BALL) {
                    robot.drive.setTeleOpDrive(forward, 0.0, -turn);

                } else if (seekState == SeekState.RETURN_TO_LOCATION_A) {

                    if (!robot.drive.isFollowing()) {
                        robot.drive.resumeTeleOpDrive();
                        seekState = SeekState.DWELL_AT_LOCATION_A;
                        deliverDwellTimer.reset();
                    }

                } else if (seekState == SeekState.DWELL_AT_LOCATION_A) {

                    robot.drive.setTeleOpDrive(0.0, 0.0, 0.0);

                    if (deliverDwellTimer.time()
                            >= TeleOpMode_ballseekConfig.DELIVER_DWELL_SEC) {
                        seekState = SeekState.SEEK_BALL;
                        isReturnToLocationAMode = false;
                        autoForwardMode = false;
                        forward = 0.0;
                        turn = 0.0;
                        resetBallTrackingState();
                    }
                }
            }

            // Always apply mechanism controls, regardless of drive mode.
            applyIntakeAndShooting(
                    isShootRequested,
                    isGateOpenRequested,
                    isIntakeReverseRequested
            );

            // Vision telemetry.
            telemetry.addData("Tags Seen", robot.vision.describeVisibleTagIds());

            telemetry.addData(
                    "Aim (hold LB)",
                    "%s | %s | %s | err %.3f | %s",
                    isAimRequested ? "ON" : "off",
                    goalTag.targetName,
                    goalTag.isVisible ? "VISIBLE" : "not seen",
                    goalTag.normalizedXError,
                    isAimedAtGoal ? "ON TARGET" : "-"
            );

            if (goalTag.hasPose) {
                telemetry.addData(
                        "Goal Range/Bearing",
                        "%.1f in / %.1f°",
                        goalTag.rangeIn,
                        goalTag.bearingDeg
                );
            }

            telemetry.addData("Ball Visible", target.isVisible);
            telemetry.addData("Ball X Err", "%.3f", target.normalizedXError);
            telemetry.addData("Ball Radius", "%.1f px", target.radiusPx);
            telemetry.addData("Circularity", "%.3f", target.circularity);

            telemetry.addData(
                    "Circle Center X-Y",
                    "(%.1f, %.1f)",
                    target.circleFitX,
                    target.circleFitY
            );

            // Pose and drive telemetry.
            Pose pose = robot.drive.getPose();

            telemetry.addData(
                    "Pose",
                    pose == null
                            ? "N/A"
                            : String.format(
                            "(%.2f, %.2f) %.2f°",
                            pose.x(),
                            pose.y(),
                            Math.toDegrees(pose.heading())
                    )
            );

            telemetry.addData(
                    "Odometry Reset",
                    "gamepad1.start | status: " + robot.localization.getStatus()
            );

            telemetry.addData("Drive OK", robot.drive.isAvailable());

            double allianceOffsetRad =
                    DriveConfig.TELEOP_FIELD_CENTRIC_IS_RED_ALLIANCE
                            ? DriveConfig.TELEOP_FIELD_CENTRIC_RED_OFFSET_RAD
                            : DriveConfig.TELEOP_FIELD_CENTRIC_BLUE_OFFSET_RAD;

            telemetry.addData(
                    "Field-Centric",
                    "%s | Alliance=%s | Offset=%.0f deg",
                    isFieldCentric ? "ON (gamepad1.back to toggle)" : "OFF (robot-centric)",
                    DriveConfig.TELEOP_FIELD_CENTRIC_IS_RED_ALLIANCE ? "RED" : "BLUE",
                    Math.toDegrees(allianceOffsetRad)
            );

            // Flywheel telemetry.
            telemetry.addData(
                    "Pollen Target/Actual RPM",
                    "%.0f / %.0f",
                    ShootingConfig.TARGET_POLLEN_RPM,
                    robot.shooting.getPollenLauncherRpm()
            );

            telemetry.addData(
                    "Pollen PIDuty P/I",
                    "%.4f / %.4f",
                    ShootingConfig.pollenPidOutput[3],
                    ShootingConfig.pollenPidOutput[1]
            );

            telemetry.addData(
                    "Nectar Target/Actual RPM",
                    "%.0f / %.0f",
                    ShootingConfig.TARGET_NECTAR_RPM,
                    robot.shooting.getNectarLauncherRpm()
            );

            telemetry.addData(
                    "Nectar PIDuty P/I",
                    "%.4f / %.4f",
                    ShootingConfig.nectarPidOutput[3],
                    ShootingConfig.nectarPidOutput[1]
            );

            telemetry.addData(
                    "Intake PIDuty P/I",
                    "%.4f / %.4f",
                    IntakeConfig.intakePidOutput[3],
                    IntakeConfig.intakePidOutput[1]
            );

            double intakeTargetRpm = isIntakeKillSwitchOn
                    ? 0.0
                    : (isIntakeReverseRequested
                    ? -IntakeConfig.TARGET_INTAKE_RPM_NORMAL
                    : (isShootRequested
                    ? IntakeConfig.TARGET_INTAKE_RPM_SLOW
                    : IntakeConfig.TARGET_INTAKE_RPM_NORMAL));

            telemetry.addData(
                    "Intake Target/Actual RPM",
                    "%.1f / %.1f",
                    intakeTargetRpm,
                    robot.intake.getIntakeRpm()
            );

            // Ball-seek telemetry.
            telemetry.addData("backButtonState", backButtonState);
            telemetry.addData("Centered", prevBallWasCentered);
            telemetry.addData("Close", prevBallWasClose);
            telemetry.addData("AutoForward", autoForwardMode);
            telemetry.addData("Seek State", seekState);
            telemetry.addData("Return To locationA", isReturnToLocationAMode);
            telemetry.addData("Ball Detect Raw", isRawBallDetected);
            telemetry.addData("Ball Detect Confirmed", isBallDetected);
            telemetry.addData("Ball Detect Candidate", isBallDetectionCandidate);
            telemetry.addData("Ball Detect Timer", ballDetectConfirmTimer.time());
            telemetry.addData("Deliver Dwell Timer", deliverDwellTimer.time());
            telemetry.addData("AutoForward Timer", autoForwardTimer.time());
            telemetry.addData("Ball Visible Timer", ballVisibleTimer.time());

            // Pollen spinner telemetry.
            telemetry.addData(
                    "Pollen Gate",
                    pollenGateFinishing
                            ? "Finishing current revolution"
                            : (pollenGateRotationActive ? "Running" : "Stopped")
            );

            telemetry.addData(
                    "Pollen Gate Rotation Time",
                    "%.2f / %.2f sec",
                    pollenGateRotationTimer.time(),
                    POLLEN_GATE_REVOLUTION_SEC
            );

            telemetry.addData(
                    "Nectar Gate",
                    isGateOpenRequested ? "Open" : "Closed"
            );

            telemetry.addData(
                    "Precision",
                    "%.0f%%",
                    (1.0 - gamepad1.right_trigger
                            * (1.0 - DriveConfig.TELEOP_PRECISION_SCALE)) * 100
            );

            telemetry.addData("RPM LF", "%.1f", robot.drive.getLeftFrontRpm());
            telemetry.addData("RPM LR", "%.1f", robot.drive.getLeftRearRpm());
            telemetry.addData("RPM RF", "%.1f", robot.drive.getRightFrontRpm());
            telemetry.addData("RPM RR", "%.1f", robot.drive.getRightRearRpm());

            double avgFrontRpm =
                    (robot.drive.getLeftFrontRpm()
                            + robot.drive.getRightFrontRpm()) / 2.0;

            double avgRearRpm =
                    (robot.drive.getLeftRearRpm()
                            + robot.drive.getRightRearRpm()) / 2.0;

            telemetry.addData(
                    "Front/Rear RPM Ratio",
                    "%.3f",
                    avgRearRpm > 0.1 ? avgFrontRpm / avgRearRpm : 0.0
            );

            telemetry.addData(
                    "Seek Mode",
                    isSeekMode ? "ON (A to toggle)" : "OFF"
            );

            telemetry.addData(
                    "Intake Kill",
                    isIntakeKillSwitchOn ? "ON (X to toggle)" : "OFF (X to toggle)"
            );
            telemetry.addData(
                    "Pollen Target RPM",
                    robot.shooting.getPollenTargetRPM()
            );

            telemetry.addData(
                    "Pollen Actual RPM",
                    robot.shooting.getPollenLauncherRpm()
            );

            telemetry.addData(
                    "Pollen Power",
                    robot.shooting.getPollenShooterPower()
            );

            telemetry.addData(
                    "Nectar Target RPM",
                    robot.shooting.getNectarTargetRPM()
            );

            telemetry.addData(
                    "Nectar Actual RPM",
                    robot.shooting.getNectarLauncherRpm()
            );

            telemetry.addData(
                    "Nectar Power",
                    robot.shooting.getNectarShooterPower()
            );

            telemetry.update();
            idle();
        }

        stopRobot();
    }

    /**
     * Runs the intake, flywheels, and gates.
     */
    private void applyIntakeAndShooting(
            boolean isShootRequested,
            boolean isGateOpenRequested,
            boolean isIntakeReverseRequested
    ) {

        // Intake control.
        if (isIntakeReverseRequested) {
            robot.intake.reverse();

        } else if (isIntakeKillSwitchOn) {
            robot.intake.stop();

        } else if (isShootRequested) {
            robot.intake.speed(IntakeConfig.TARGET_INTAKE_RPM_SLOW);

        } else {
            robot.intake.speed(IntakeConfig.TARGET_INTAKE_RPM_NORMAL);
        }

        /*
         * Both flywheels are controlled by:
         * Gamepad1 left trigger OR Gamepad2 right trigger.
         *
         * Gamepad2 left trigger does NOT start the flywheels.
         */
        if (isShootRequested) {
            robot.shooting.startPollenShooter(
                    ShootingConfig.TARGET_POLLEN_RPM
            );

            robot.shooting.startNectarShooter(
                    ShootingConfig.TARGET_NECTAR_RPM
            );

        } else {
            robot.shooting.stopPollenShooter();
            robot.shooting.stopNectarShooter();
        }

        // Pollen Gate: continuous rotation with revolution-completion behavior.
        applyPollenGateRotation(isGateOpenRequested);

        // Nectar Gate opens while Gamepad2 left trigger is held.
        if (isGateOpenRequested) {
            robot.shooting.nectarGatePosition(
                    ShootingConfig.NECTAR_GATE_OPEN
            );
        } else {
            robot.shooting.nectarGatePosition(
                    ShootingConfig.NECTAR_GATE_CLOSE
            );
        }
    }

    /**
     * Runs the continuous-rotation Pollen Gate.
     *
     * While requested, the gate spins continuously in one direction.
     * When released, it continues until the next full revolution boundary,
     * then stops. It never commands reverse rotation.
     *
     * If the trigger is pressed again while finishing, finishing is cancelled
     * and the existing revolution timer continues.
     */
    private void applyPollenGateRotation(boolean isRequested) {

        double revolutionSec = Math.max(
                0.01,
                POLLEN_GATE_REVOLUTION_SEC
        );

        if (isRequested) {

            // Start a new timing cycle only if the gate was fully stopped.
            if (!pollenGateRotationActive) {
                pollenGateRotationTimer.reset();
            }

            pollenGateRotationActive = true;
            pollenGateFinishing = false;

            robot.shooting.pollenGatePosition(POLLEN_GATE_SPEED);
            return;
        }

        // Trigger was just released.
        if (pollenGateRotationActive && !pollenGateFinishing) {

            double elapsedSec = pollenGateRotationTimer.time();
            double remainder = elapsedSec % revolutionSec;

            double remainingSec = revolutionSec - remainder;

            // If already extremely close to a revolution boundary, stop now.
            if (remainder < 0.02 || remainingSec < 0.02) {
                remainingSec = 0.0;
            }

            if (remainingSec > 0.0) {
                pollenGateStopAtSec = elapsedSec + remainingSec;
                pollenGateFinishing = true;

            } else {
                pollenGateFinishing = false;
                pollenGateRotationActive = false;

                robot.shooting.pollenGatePosition(POLLEN_GATE_STOP);
                return;
            }
        }

        // Continue forward until the next full revolution boundary.
        if (pollenGateFinishing) {

            if (pollenGateRotationTimer.time() >= pollenGateStopAtSec) {

                robot.shooting.pollenGatePosition(POLLEN_GATE_STOP);

                pollenGateFinishing = false;
                pollenGateRotationActive = false;

            } else {
                robot.shooting.pollenGatePosition(POLLEN_GATE_SPEED);
            }

        } else {
            // Ensure the servo remains stopped when not requested.
            robot.shooting.pollenGatePosition(POLLEN_GATE_STOP);
        }
    }

    private static double normalizeRadians(double angleRad) {
        while (angleRad > Math.PI) {
            angleRad -= 2.0 * Math.PI;
        }

        while (angleRad < -Math.PI) {
            angleRad += 2.0 * Math.PI;
        }

        return angleRad;
    }

    /**
     * Proportional turn toward the target, clamped between AIM_TURN_MIN
     * and AIM_TURN_MAX.
     */
    private static double computeAimTurn(double aimError) {

        double magnitude = Range.clip(
                Math.abs(aimError) * AimConfig.AIM_TURN_KP,
                AimConfig.AIM_TURN_MIN,
                AimConfig.AIM_TURN_MAX
        );

        return Math.signum(aimError) * magnitude;
    }

    private Pose getLocationAPose() {
        return new Pose(
                96,
                96,
                70
        );
    }

    private void resetBallTrackingState() {
        isRawBallDetected = false;
        isBallDetected = false;
        isBallDetectionCandidate = false;
        prevBallWasVisible = false;
        prevBallWasCentered = false;
        prevBallWasClose = false;
        ballDetectConfirmTimer.reset();
    }

    private void exitSeekMode() {
        seekState = SeekState.SEEK_BALL;
        isReturnToLocationAMode = false;
        autoForwardMode = false;
        forward = 0.0;
        turn = 0.0;

        resetBallTrackingState();

        // Abort follower-owned driving and hand control back to TeleOp.
        robot.drive.stop();
        robot.drive.resumeTeleOpDrive();
    }

    public void applyTeleOpDrive(
            double leftStickY,
            double leftStickX,
            double rightStickX,
            double rightTrigger,
            double deadzone,
            double inputExponentForward,
            double inputExponentStrafe,
            double speedScale,
            double speedScaleTurn,
            double rotationScale,
            double precisionScale,
            boolean isRedAlliance,
            double redAllianceOffsetRad,
            double blueAllianceOffsetRad,
            boolean isFieldCentric,
            Pose robotPose,
            boolean isAutoParking,
            Double turnOverride
    ) {

        if (isAutoParking) {
            // Auto-park owns drive commands while active.
            return;
        }

        // Circular deadzone for the translation stick.
        double magnitude = Math.hypot(leftStickX, leftStickY);

        double translationScale = (magnitude <= deadzone || magnitude == 0)
                ? 0
                : (magnitude - deadzone) / (1.0 - deadzone);

        double rawY = (translationScale == 0)
                ? 0
                : (-leftStickY / magnitude) * translationScale;

        double rawX = (translationScale == 0)
                ? 0
                : (-leftStickX / magnitude) * translationScale;

        double rawR = (Math.abs(rightStickX) <= deadzone)
                ? 0
                : -rightStickX;

        // Exponential shaping.
        double shapedY =
                Math.signum(rawY)
                        * Math.pow(Math.abs(rawY), inputExponentForward);

        double shapedX =
                Math.signum(rawX)
                        * Math.pow(Math.abs(rawX), inputExponentStrafe);

        double shapedR =
                Math.signum(rawR)
                        * Math.pow(Math.abs(rawR), inputExponentForward);

        // Reduce forward/strafe speed when turning.
        double driveScale = (rawR != 0)
                ? speedScaleTurn
                : speedScale;

        // Precision mode.
        double precisionMultiplier =
                1.0 - rightTrigger * (1.0 - precisionScale);

        // Field-centric driving.
        double commandX = shapedX;
        double commandY = shapedY;

        if (isFieldCentric && robotPose != null) {

            double allianceOffsetRad =
                    isRedAlliance
                            ? redAllianceOffsetRad
                            : blueAllianceOffsetRad;

            double heading = robotPose.heading() + allianceOffsetRad;

            commandX =
                    shapedX * Math.cos(heading)
                            - shapedY * Math.sin(heading);

            commandY =
                    shapedX * Math.sin(heading)
                            + shapedY * Math.cos(heading);
        }

        // Auto-aim turn passes straight through.
        double turnCommand = (turnOverride != null)
                ? turnOverride
                : shapedR * rotationScale * precisionMultiplier;

        double forwardPower =
                commandY * driveScale * precisionMultiplier;

        double strafePower =
                commandX * driveScale * precisionMultiplier;

        // Pedro manual() expects (forward, strafe, turn).
        robot.drive.setTeleOpDrive(
                forwardPower,
                strafePower,
                turnCommand
        );
    }
}
