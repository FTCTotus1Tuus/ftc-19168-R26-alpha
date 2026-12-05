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

/**
 * TeleOpMode — driver-control OpMode.
 * Reads gamepad input and delegates to subsystems via RobotContainer.
 * Contains no hardware references — everything goes through robot.* fields.
 * Loop order: clear bulk cache → update odometry → read input → queue drive → telemetry.
 */
@TeleOp(name = "V1 TeleOp_ballseek", group = "v1")
public class TeleOpMode_ballseek extends RobotOpMode {

    // Field-centric mode toggle state and edge detection for gamepad1.back.
    private boolean isFieldCentric = false;
    private boolean prevBackPressed = false;
    private boolean isSeekMode = false;


    private boolean prevAButtonPressed = false;
    private boolean prevBButtonPressed = false;
    private boolean prevXButtonPressed = false;
    private boolean isIntakeKillSwitchOn = false;


    private enum IntakeStates {OFF, IN, SLOW}
    private enum ShootingStatesPollen {OFF, SHOOT}
    private enum ShootingStatesNectar {OFF, SHOOT}
    private enum GateMeterPhase {READY_TO_OPEN, OPEN, CLOSED}

    private GateMeterPhase pollenGateMeterPhase = GateMeterPhase.READY_TO_OPEN;
    private GateMeterPhase nectarGateMeterPhase = GateMeterPhase.READY_TO_OPEN;
    private IntakeStates intakeState = IntakeStates.IN;
    private ShootingStatesPollen shootingStatesPollen = ShootingStatesPollen.OFF;
    private ShootingStatesNectar shootingStatesNectar = ShootingStatesNectar.OFF;
    private boolean prevLeftBumperPressed = false;

    private boolean prevBallWasCentered = false;
    private boolean prevBallWasVisible = false;
    private boolean prevBallWasClose = false;
    private boolean isReturnToLocationAMode = false;

    private boolean autoForwardMode = false;
    private boolean isBallDetected = false;
    private boolean isRawBallDetected = false;
    private boolean isBallDetectionCandidate = false;

    private ElapsedTime autoForwardTimer;
    private ElapsedTime ballVisibleTimer;
    private ElapsedTime ballDetectConfirmTimer;
    private ElapsedTime deliverDwellTimer;
    private ElapsedTime pollenGateMeterTimer;
    private ElapsedTime nectarGateMeterTimer;

    private ElapsedTime pollenGateRotationTimer;

    private boolean pollenGateWasRequested = false;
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

    private boolean prevStartPressed = false;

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
        pollenGateMeterTimer = new ElapsedTime(ElapsedTime.Resolution.SECONDS);
        nectarGateMeterTimer = new ElapsedTime(ElapsedTime.Resolution.SECONDS);
        pollenGateRotationTimer = new ElapsedTime(ElapsedTime.Resolution.SECONDS);

        waitForStart();

        if (isStopRequested()) {
            stopRobot();
            return;
        }

        // Latch current button levels so held buttons at START do not trigger
        // one-time "rising-edge" actions on the first loop.
        prevAButtonPressed = gamepad1.a;
        prevBButtonPressed = gamepad1.b;
        prevXButtonPressed = gamepad2.x;
        prevBackPressed = gamepad1.back;
        prevStartPressed = gamepad1.start;
        prevLeftBumperPressed = gamepad1.left_bumper;

        pollenGateMeterPhase = GateMeterPhase.READY_TO_OPEN;
        nectarGateMeterPhase = GateMeterPhase.READY_TO_OPEN;
        pollenGateMeterTimer.reset();
        nectarGateMeterTimer.reset();

        while (opModeIsActive() && !isStopRequested()) {

            // 1. Clear bulk cache — must be the very first call in the loop.
            robot.hardware.clearBulkCache();

            // 2. Advance the Pedro Pathing follower.
            robot.drive.update();

            // 3. Toggle field-centric on rising edge of back button.
            boolean backPressed = gamepad1.back;

            if (backPressed && !prevBackPressed) {
                backButtonState += 1;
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

            if (gamepad2.y) {
                robot.intake.scoopServoPos(IntakeConfig.FLOWER_SCOOP_UP);
            } else {
                robot.intake.scoopServoPos(IntakeConfig.FLOWER_SCOOP_DOWN);
            }

            // 3.2 Reset odometry to origin (0, 0, 0°) on rising edge of start button.
            boolean startPressed = gamepad1.start;

            if (startPressed && !prevStartPressed) {
                robot.localization.resetToOrigin();
            }

            prevStartPressed = startPressed;

            // 3.5 Toggle seek mode on rising edge of A button.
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

            boolean isIntakeReverseRequested = gamepad2.b;
            prevBButtonPressed = isIntakeReverseRequested;

            boolean xPressed = gamepad2.x;

            if (xPressed && !prevXButtonPressed) {
                isIntakeKillSwitchOn = !isIntakeKillSwitchOn;
            }

            prevXButtonPressed = xPressed;

            boolean isShootRequested = gamepad2.right_trigger > 0.5 || gamepad1.left_trigger > 0.5;

            boolean isPollenGateOpenRequested = gamepad2.left_bumper;
            boolean isNectarGateOpenRequested = gamepad2.right_bumper;

            if (isShootRequested) {
                shootingStatesPollen = ShootingStatesPollen.SHOOT;
                shootingStatesNectar = ShootingStatesNectar.SHOOT;
                intakeState = IntakeStates.SLOW;
            } else {
                shootingStatesPollen = ShootingStatesPollen.OFF;
                shootingStatesNectar = ShootingStatesNectar.OFF;
                intakeState = IntakeStates.IN;
            }

            // 4. Read input and drive.

            // 5. Ball scanning: always run regardless of drive mode.
            VisionService.BallTarget target = robot.vision.getBallTarget();

            // Time-based movement when ball ready (visible, centered, and close).
            if (isSeekMode && seekState == SeekState.SEEK_BALL) {
                if (target.isVisible) {
                    ballVisibleTimer.reset();
                    prevBallWasVisible = true;

                    // Steering: proportional to horizontal error.
                    turn = Range.clip(
                            target.normalizedXError
                                    * TeleOpMode_ballseekConfig.BALL_SEEK_TURN_KP,
                            -TeleOpMode_ballseekConfig.BALL_SEEK_TURN_MAX,
                            TeleOpMode_ballseekConfig.BALL_SEEK_TURN_MAX
                    );

                    // Approach: slow down as ball appears larger.
                    double radiusError =
                            TeleOpMode_ballseekConfig.BALL_TARGET_RADIUS_PX - target.radiusPx;

                    forward = Range.clip(
                            radiusError
                                    * TeleOpMode_ballseekConfig.BALL_SEEK_FORWARD_KP,
                            0.0,
                            TeleOpMode_ballseekConfig.BALL_SEEK_FORWARD_MAX
                    );

                    // If centered and close enough, stop.
                    if (target.radiusPx >= TeleOpMode_ballseekConfig.BALL_TARGET_RADIUS_PX) {
                        forward = TeleOpMode_ballseekConfig.BALL_SEEK_FORWARD_MAX;
                        prevBallWasClose = true;
                    }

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

                    // Target lost: slow scan in place.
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

                // Post-intake ball detect - color sensor setup.
                /*
                NormalizedColorSensor rightColorSensor = robot.hardware.getRightColorSensor();
                NormalizedColorSensor leftColorSensor = robot.hardware.getLeftColorSensor();

                if (rightColorSensor instanceof DistanceSensor
                        && leftColorSensor instanceof DistanceSensor) {

                    double rightDistanceCm =
                            ((DistanceSensor) rightColorSensor).getDistance(DistanceUnit.CM);

                    double leftDistanceCm =
                            ((DistanceSensor) leftColorSensor).getDistance(DistanceUnit.CM);

                    telemetry.addData("Right Color Dist", "%.1f cm", rightDistanceCm);
                    telemetry.addData("Left Color Dist", "%.1f cm", leftDistanceCm);

                    isRawBallDetected =
                            rightDistanceCm < TeleOpMode_ballseekConfig.DETECT_TRIGGER_CM
                            || leftDistanceCm < TeleOpMode_ballseekConfig.DETECT_TRIGGER_CM;

                    if (isRawBallDetected) {
                        if (!isBallDetectionCandidate) {
                            isBallDetectionCandidate = true;
                            ballDetectConfirmTimer.reset();
                        }

                        isBallDetected =
                                ballDetectConfirmTimer.time()
                                >= TeleOpMode_ballseekConfig.DETECT_CONFIRM_SEC;
                    } else {
                        isBallDetectionCandidate = false;
                        isBallDetected = false;
                    }
                }
                */

                // Transition: ball collected → start the return path ONCE, at this edge.
                if (isBallDetected) {
                    Pose pathStartPose = robot.drive.getPose();
                    Pose LOCATION_A = PoseFactory.degrees().of(96, 96, 70);

                    if (pathStartPose != null) {
                        Path parkPath = line(pathStartPose, LOCATION_A)
                                .linear(pathStartPose, LOCATION_A);

                        robot.drive.followPath(parkPath);

                        seekState = SeekState.RETURN_TO_LOCATION_A;
                        isReturnToLocationAMode = true;
                        autoForwardMode = false;
                        forward = 0.0;
                        turn = 0.0;
                    }
                }
            }

            boolean isDriverOverrideRequested =
                    Math.hypot(gamepad1.left_stick_x, gamepad1.left_stick_y)
                            > DriveConfig.TELEOP_DRIVE_DEADZONE
                            || Math.abs(gamepad1.right_stick_x)
                            > DriveConfig.TELEOP_DRIVE_DEADZONE;

            if (isSeekMode && isDriverOverrideRequested) {
                // Safety override: any stick movement immediately returns drive control to driver.
                isSeekMode = false;
                exitSeekMode();
            }

            // 5.5 Auto-aim:
            // Hold left bumper to aim at the best visible, scorable cluster
            // belonging to the selected alliance.
            boolean isAimRequested = gamepad1.left_bumper;

            VisionService.TagTarget goalTag =
                    robot.vision.getAprilTagClusterTarget(
                            DriveConfig.TELEOP_FIELD_CENTRIC_IS_RED_ALLIANCE
                    );

            if (isAimRequested && isSeekMode) {
                // Aiming and ball seek both want the turn axis; aiming wins.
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

                // Negative sign: same convention as ball seek.
                // Target on the right → turn right.
                aimTurnOverride =
                        isAimedAtGoal ? 0.0 : -computeAimTurn(aimError);
            }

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

                applyIntakeAndShooting(
                        isShootRequested,
                        isPollenGateOpenRequested,
                        isNectarGateOpenRequested,
                        isIntakeReverseRequested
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

                applyIntakeAndShooting(
                        isShootRequested,
                        isPollenGateOpenRequested,
                        isNectarGateOpenRequested,
                        isIntakeReverseRequested
                );
            }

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

            // 99. Telemetry.
            Pose _pose = robot.drive.getPose();

            telemetry.addData(
                    "Pose",
                    _pose == null
                            ? "N/A"
                            : String.format(
                            "(%.2f, %.2f) %.2f°",
                            _pose.x(),
                            _pose.y(),
                            Math.toDegrees(_pose.heading())
                    )
            );

            telemetry.addData(
                    "Odometry Reset",
                    "gamepad1.start  |  status: " + robot.localization.getStatus()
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
            /*telemetry.addData(
                    "Pollen Meter Delay",
                    "%.2f s",
                    ShootingConfig.POLLEN_GATE_METER_DELAY_SEC
            );
            */
            telemetry.addData(
                    "Nectar Meter Delay",
                    "%.2f s",
                    ShootingConfig.NECTAR_GATE_METER_DELAY_SEC
            );
            //telemetry.addData("Pollen Gate Phase", pollenGateMeterPhase);
            telemetry.addData("Nectar Gate Phase", nectarGateMeterPhase);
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
                    (robot.drive.getLeftFrontRpm() + robot.drive.getRightFrontRpm()) / 2.0;

            double avgRearRpm =
                    (robot.drive.getLeftRearRpm() + robot.drive.getRightRearRpm()) / 2.0;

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

            telemetry.update();
            idle();
        }

        stopRobot();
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

    /** Proportional turn toward the target, clamped between AIM_TURN_MIN and AIM_TURN_MAX. */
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

        // Abort follower-owned driving and hand control back to teleop.
        robot.drive.stop();
        robot.drive.resumeTeleOpDrive();
    }


private void applyPollenGateRotation(boolean isRequested) {
    if (isRequested) {
        robot.shooting.pollenGatePosition(
                ShootingConfig.POLLEN_GATE_OPEN
        );
    } else {
        robot.shooting.pollenGatePosition(
                ShootingConfig.POLLEN_GATE_CLOSE
        );
    }
}

    private void applyIntakeAndShooting(
            boolean isShootRequested,
            boolean isPollenGateOpenRequested,
            boolean isNectarGateOpenRequested,
            boolean isIntakeReverseRequested
    ) {

        // Intake control — unchanged.
        if (isIntakeReverseRequested) {
            robot.intake.reverse();
        } else if (isIntakeKillSwitchOn) {
            robot.intake.stop();
        } else if (isShootRequested) {
            robot.intake.speed(IntakeConfig.TARGET_INTAKE_RPM_SLOW);
        } else {
            robot.intake.speed(IntakeConfig.TARGET_INTAKE_RPM_NORMAL);
        }

        // Both flywheels are controlled by the shooting input.
        // Gamepad 2 right trigger and Gamepad 1 left trigger
        // retain their existing shooting behavior.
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

        // Pollen Gate: rotate continuously, then finish a full revolution.
        applyPollenGateRotation(isPollenGateOpenRequested);

        // Nectar Gate: open while Gamepad 2 left trigger is held.

        if (isNectarGateOpenRequested) {
            robot.shooting.nectarGatePosition(
                    ShootingConfig.NECTAR_GATE_OPEN
            );
        } else {
            robot.shooting.nectarGatePosition(
                    ShootingConfig.NECTAR_GATE_CLOSE
            );
        }
    }


////    private void applyMeteredGatePositions() {
////        pollenGateMeterPhase = updateGateMeterPhase(
////                pollenGateMeterPhase,
////                pollenGateMeterTimer,
////                Math.max(0.0, ShootingConfig.POLLEN_GATE_METER_DELAY_SEC)
//        );
//
//        nectarGateMeterPhase = updateGateMeterPhase(
//                nectarGateMeterPhase,
//                nectarGateMeterTimer,
//                Math.max(0.0, ShootingConfig.NECTAR_GATE_METER_DELAY_SEC)
//        );
//
//        robot.shooting.pollenGatePosition(
//                positionForGatePhase(
//                        pollenGateMeterPhase,
//                        ShootingConfig.POLLEN_GATE_OPEN,
//                        ShootingConfig.POLLEN_GATE_CLOSE
//                )
//        );
//
//        robot.shooting.nectarGatePosition(
//                positionForGatePhase(
//                        nectarGateMeterPhase,
//                        ShootingConfig.NECTAR_GATE_OPEN,
//                        ShootingConfig.NECTAR_GATE_CLOSE
//                )
//        );
//    }
//
//    private GateMeterPhase updateGateMeterPhase(
//            GateMeterPhase currentPhase,
//            ElapsedTime phaseTimer,
//            double meterDelaySec
//    ) {
//        if (currentPhase == GateMeterPhase.READY_TO_OPEN) {
//            phaseTimer.reset();
//            return GateMeterPhase.OPEN;
//        }
//
//        if (phaseTimer.time() >= meterDelaySec) {
//            phaseTimer.reset();
//
//            return currentPhase == GateMeterPhase.OPEN
//                    ? GateMeterPhase.CLOSED
//                    : GateMeterPhase.OPEN;
//        }
//
//        return currentPhase;
//    }
//
//    private double positionForGatePhase(
//            GateMeterPhase phase,
//            double openPosition,
//            double closePosition
//    ) {
//        if (phase == GateMeterPhase.OPEN) {
//            return openPosition;
//        }
//
//        return closePosition;
//    }
//
//    private void closeBothGates() {
//        robot.shooting.pollenGatePosition(ShootingConfig.POLLEN_GATE_CLOSE);
//        robot.shooting.nectarGatePosition(ShootingConfig.NECTAR_GATE_CLOSE);
//    }
//
//    private void resetGateMetering() {
//        pollenGateMeterPhase = GateMeterPhase.READY_TO_OPEN;
//        nectarGateMeterPhase = GateMeterPhase.READY_TO_OPEN;
//        pollenGateMeterTimer.reset();
//        nectarGateMeterTimer.reset();
//    }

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
                Math.signum(rawY) * Math.pow(Math.abs(rawY), inputExponentForward);

        double shapedX =
                Math.signum(rawX) * Math.pow(Math.abs(rawX), inputExponentStrafe);

        double shapedR =
                Math.signum(rawR) * Math.pow(Math.abs(rawR), inputExponentForward);

        // Reduce forward/strafe speed when turning.
        double driveScale = (rawR != 0) ? speedScaleTurn : speedScale;

        // Precision mode.
        double precisionMultiplier =
                1.0 - rightTrigger * (1.0 - precisionScale);

        // Field-centric driving.
        double commandX = shapedX;
        double commandY = shapedY;

        if (isFieldCentric && robotPose != null) {
            double allianceOffsetRad =
                    isRedAlliance ? redAllianceOffsetRad : blueAllianceOffsetRad;

            double heading = robotPose.heading() + allianceOffsetRad;

            commandX = shapedX * Math.cos(heading) - shapedY * Math.sin(heading);
            commandY = shapedX * Math.sin(heading) + shapedY * Math.cos(heading);
        }

        // Auto-aim turn passes straight through.
        double turnCommand = (turnOverride != null)
                ? turnOverride
                : shapedR * rotationScale * precisionMultiplier;

        double forwardPower = commandY * driveScale * precisionMultiplier;
        double strafePower = commandX * driveScale * precisionMultiplier;

        // Pedro manual() expects (forward, strafe, turn).
        robot.drive.setTeleOpDrive(forwardPower, strafePower, turnCommand);
    }
}
