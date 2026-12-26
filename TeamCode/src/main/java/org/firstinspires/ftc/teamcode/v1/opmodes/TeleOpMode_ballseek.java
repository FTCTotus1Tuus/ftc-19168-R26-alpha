package org.firstinspires.ftc.teamcode.v1.opmodes;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.v1.config.DriveConfig;
import org.firstinspires.ftc.teamcode.v1.config.AimConfig;
import org.firstinspires.ftc.teamcode.v1.config.IntakeConfig;
import org.firstinspires.ftc.teamcode.v1.config.ShootingConfig;
import org.firstinspires.ftc.teamcode.v1.config.TeleOpMode_ballseekConfig;
import org.firstinspires.ftc.teamcode.v1.services.VisionService;

@TeleOp(name = "V1 TeleOp_ballseek", group = "v1")
public class TeleOpMode_ballseek extends RobotOpMode {

    private static final double SHOOTER_READY_PERCENT = 0.95;
    private static final double SHOOTER_READY_STABLE_SEC = 0.15;

    private boolean isFieldCentric = false;
    private boolean prevBackPressed = false;
    private boolean isSeekMode = false;

    private boolean prevAButtonPressed = false;
    private boolean prevBButtonPressed = false;
    private boolean prevShooterAButtonPressed = false;
    private boolean prevDriverXButtonPressed = false;
    private boolean prevShooterXButtonPressed = false;
    private boolean isIntakeKillSwitchOn = false;
    private boolean isPollenHighSpeedMode = false;

    private enum IntakeStates {OFF, IN, SLOW}
    private enum ShootingStatesPollen {OFF, SHOOT}
    private enum ShootingStatesNectar {OFF, SHOOT}

    //private enum GateMeterPhase {READY_TO_OPEN, OPEN, CLOSED}

    //private GateMeterPhase pollenGateMeterPhase = GateMeterPhase.READY_TO_OPEN;
    //private GateMeterPhase nectarGateMeterPhase = GateMeterPhase.READY_TO_OPEN;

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

    // Shooter RPM stability timers.
    private ElapsedTime pollenReadyTimer;
    private ElapsedTime nectarReadyTimer;

    private boolean pollenAtSpeedTiming = false;
    private boolean nectarAtSpeedTiming = false;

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

    // Turret auto-aim is always on.

    @Override
    public void runOpMode() throws InterruptedException {

        initRobot();
        robot.turretTilt.setAngle(0.0);
        robot.localization.resetToOrigin();

        // IMPORTANT: Physically place turret at its defined 0.0 endpoint
        // before starting this OpMode. This resets its relative encoder;
        // it is not an absolute home sensor.
        robot.aiming.homeAtZero();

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
        //pollenGateMeterTimer = new ElapsedTime(ElapsedTime.Resolution.SECONDS);
        //nectarGateMeterTimer = new ElapsedTime(ElapsedTime.Resolution.SECONDS);
        //pollenGateRotationTimer = new ElapsedTime(ElapsedTime.Resolution.SECONDS);

        pollenReadyTimer = new ElapsedTime(ElapsedTime.Resolution.SECONDS);
        nectarReadyTimer = new ElapsedTime(ElapsedTime.Resolution.SECONDS);

        waitForStart();

        if (isStopRequested()) {
            stopRobot();
            return;
        }
        robot.aiming.enable();

        prevAButtonPressed = gamepad1.a;
        prevBButtonPressed = gamepad1.b;
        prevShooterAButtonPressed = gamepad2.a;
        prevDriverXButtonPressed = gamepad1.x;
        prevShooterXButtonPressed = gamepad2.x;
        prevBackPressed = gamepad1.back;
        prevStartPressed = gamepad1.start;
        prevLeftBumperPressed = gamepad1.left_bumper;

        //pollenGateMeterPhase = GateMeterPhase.READY_TO_OPEN;
        //nectarGateMeterPhase = GateMeterPhase.READY_TO_OPEN;


        while (opModeIsActive() && !isStopRequested()) {

            // 1. Clear bulk cache.
            robot.hardware.clearBulkCache();

            // 2. Update drive.
            robot.drive.update();
            // ==========================================
// TURRET AUTO-AIM: ALWAYS TRACK SELECTED GOAL
// ==========================================

            double robotX = robot.drive.getPose().x();
            double robotY = robot.drive.getPose().y();

            double robotHeadingDegrees =
                    Math.toDegrees(robot.drive.getPose().heading());

            robot.aiming.update(
                    robotX,
                    robotY,
                    robotHeadingDegrees
            );
            robot.turretTilt.update();

            // Drive pose is supplied by the robot localization/Pedro setup.

            // 3. Field-centric toggle.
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

            // Scoop.
            if (gamepad2.y) {
                robot.intake.scoopServoPos(IntakeConfig.FLOWER_SCOOP_UP);
            } else {
                robot.intake.scoopServoPos(IntakeConfig.FLOWER_SCOOP_DOWN);
            }

            // Reset odometry.
            boolean startPressed = gamepad1.start;

            if (startPressed && !prevStartPressed) {
                robot.localization.resetToOrigin();
            }

            boolean leftBumperPollenPressed = gamepad2.left_bumper;
            boolean rightBumperNectarPressed = gamepad2.right_bumper;
            boolean leftBumperPollenWasPressed = gamepad2.left_bumper;
            boolean rightBumperPollenWasPressed = gamepad2.left_bumper;

            prevStartPressed = startPressed;

            // Ball seek toggle.
            /*boolean aPressed = gamepad1.a;

            if (aPressed && !prevAButtonPressed) {
                isSeekMode = !isSeekMode;

                if (isSeekMode) {
                    seekState = SeekState.SEEK_BALL;
                } else {
                    exitSeekMode();
                }
            }

            prevAButtonPressed = aPressed;

             */

            boolean isIntakeReverseRequested = gamepad1.b;
            prevBButtonPressed = isIntakeReverseRequested;

            // Pollen speed mode toggle (normal <-> high) from shooter gamepad.
            boolean shooterAPressed = gamepad2.a;

            if (shooterAPressed && !prevShooterAButtonPressed) {
                isPollenHighSpeedMode = !isPollenHighSpeedMode;
            }

            prevShooterAButtonPressed = shooterAPressed;

            // Intake kill switch.
            boolean driverXPressed = gamepad1.x;
            boolean shooterXPressed = gamepad2.x;

            boolean driverXJustPressed =
                    driverXPressed && !prevDriverXButtonPressed;
            boolean shooterXJustPressed =
                    shooterXPressed && !prevShooterXButtonPressed;

            if (driverXJustPressed || shooterXJustPressed) {
                isIntakeKillSwitchOn = !isIntakeKillSwitchOn;
            }

            prevDriverXButtonPressed = driverXPressed;
            prevShooterXButtonPressed = shooterXPressed;

            // Independent shooter triggers.
            boolean isPollenShootRequested = gamepad2.left_trigger > 0.5;
            boolean isNectarShootRequested = gamepad2.right_trigger > 0.5;

            boolean isShootRequested =
                    isPollenShootRequested || isNectarShootRequested;

            if (isPollenShootRequested) {
                shootingStatesPollen = ShootingStatesPollen.SHOOT;
            } else {
                shootingStatesPollen = ShootingStatesPollen.OFF;
            }

            if (isNectarShootRequested) {
                shootingStatesNectar = ShootingStatesNectar.SHOOT;
            } else {
                shootingStatesNectar = ShootingStatesNectar.OFF;
            }

            if (isShootRequested) {
                intakeState = IntakeStates.SLOW;
            } else {
                intakeState = IntakeStates.IN;
            }

            // Ball scanning.
            VisionService.BallTarget target = robot.vision.getBallTarget();

            if (isSeekMode && seekState == SeekState.SEEK_BALL) {

                if (target.isVisible) {

                    ballVisibleTimer.reset();
                    prevBallWasVisible = true;

                    turn = Range.clip(
                            target.normalizedXError
                                    * TeleOpMode_ballseekConfig.BALL_SEEK_TURN_KP,
                            -TeleOpMode_ballseekConfig.BALL_SEEK_TURN_MAX,
                            TeleOpMode_ballseekConfig.BALL_SEEK_TURN_MAX
                    );

                    double radiusError =
                            TeleOpMode_ballseekConfig.BALL_TARGET_RADIUS_PX
                                    - target.radiusPx;

                    forward = Range.clip(
                            radiusError
                                    * TeleOpMode_ballseekConfig.BALL_SEEK_FORWARD_KP,
                            0.0,
                            TeleOpMode_ballseekConfig.BALL_SEEK_FORWARD_MAX
                    );

                    if (target.radiusPx >=
                            TeleOpMode_ballseekConfig.BALL_TARGET_RADIUS_PX) {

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
                Post-intake ball detection code can remain here.
                */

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

            // Driver override.
            boolean isDriverOverrideRequested =
                    Math.hypot(gamepad1.left_stick_x, gamepad1.left_stick_y)
                            > DriveConfig.TELEOP_DRIVE_DEADZONE
                            || Math.abs(gamepad1.right_stick_x)
                            > DriveConfig.TELEOP_DRIVE_DEADZONE;

            if (isSeekMode && isDriverOverrideRequested) {
                isSeekMode = false;
                exitSeekMode();
            }

            // AprilTag auto-aim.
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

                applyIntakeAndShooting(
                        isShootRequested,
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
                        isIntakeReverseRequested
                );
            }

            // Telemetry.
            telemetry.addData("Tilt Target", "%.1f degrees",
                    robot.turretTilt.getTargetAngle());

            telemetry.addData("Tilt Commanded", "%.1f degrees",
                    robot.turretTilt.getCommandedAngle());

            telemetry.addData("Tilt Servo Position", "%.3f",
                    robot.turretTilt.getServoPosition());
            telemetry.addLine("--- TURRET AUTO AIM ---");

            // ==========================================
// TURRET AIMING TELEMETRY
// ==========================================

            telemetry.addLine("--- TURRET AIMING ---");

            telemetry.addData("Aiming Enabled",
                    robot.aiming.isEnabled());

            telemetry.addData("Selected Goal",
                    robot.aiming.getSelectedGoal());

            telemetry.addData("Goal Coordinates",
                    "(%.1f, %.1f)",
                    robot.aiming.getGoalX(),
                    robot.aiming.getGoalY());

            telemetry.addData("Robot Position",
                    "(%.1f, %.1f)",
                    robot.aiming.getLastRobotX(),
                    robot.aiming.getLastRobotY());

            telemetry.addData("Robot Heading",
                    "%.2f",
                    robot.aiming.getLastRobotHeading());

            telemetry.addData("Alpha",
                    "%.2f",
                    robot.aiming.getRobotAlpha());

            telemetry.addData("Beta",
                    "%.2f",
                    robot.aiming.getRobotBeta());

            telemetry.addData("Turret Target Angle",
                    "%.2f",
                    robot.aiming.getRobotTargetAngle());

            telemetry.addData("Encoder Position",
                    robot.aiming.getEncoderCounts());

            telemetry.addData("Target Counts",
                    robot.aiming.getTargetCounts());

            telemetry.addData("Position Error",
                    robot.aiming.getPositionError());

            telemetry.addData("At Target",
                    robot.aiming.isAtTarget());


            telemetry.addData("Tags Seen", robot.vision.describeVisibleTagIds());

            /*telemetry.addData(
                    "Aim (hold LB)",
                    "%s | %s | %s | err %.3f | %s",
                    isAimRequested ? "ON" : "off",
                    goalTag.targetName,
                    goalTag.isVisible ? "VISIBLE" : "not seen",
                    goalTag.normalizedXError,
                    isAimedAtGoal ? "ON TARGET" : "-"
            );

             */

            if (goalTag.hasPose) {
                telemetry.addData(
                        "Goal Range/Bearing",
                        "%.1f in / %.1f°",
                        goalTag.rangeIn,
                        goalTag.bearingDeg
                );
            }

            /*telemetry.addData("Ball Visible", target.isVisible);
            telemetry.addData("Ball X Err", "%.3f", target.normalizedXError);
            telemetry.addData("Ball Radius", "%.1f px", target.radiusPx);
            telemetry.addData("Circularity", "%.3f", target.circularity);

            telemetry.addData(
                    "Circle Center X-Y",
                    "(%.1f, %.1f)",
                    target.circleFitX,
                    target.circleFitY
            );*/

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

            /*telemetry.addData(
                    "Odometry Reset",
                    "gamepad1.start | status: "
                            + robot.localization.getStatus()
            );*/

            telemetry.addData("Drive OK", robot.drive.isAvailable());

            /*double allianceOffsetRad =
                    DriveConfig.TELEOP_FIELD_CENTRIC_IS_RED_ALLIANCE
                            ? DriveConfig.TELEOP_FIELD_CENTRIC_RED_OFFSET_RAD
                            : DriveConfig.TELEOP_FIELD_CENTRIC_BLUE_OFFSET_RAD;

            telemetry.addData(
                    "Field-Centric",
                    "%s | Alliance=%s | Offset=%.0f deg",
                    isFieldCentric ? "ON" : "OFF",
                    DriveConfig.TELEOP_FIELD_CENTRIC_IS_RED_ALLIANCE
                            ? "RED" : "BLUE",
                    Math.toDegrees(allianceOffsetRad)
            );*/

            double pollenRPM = robot.shooting.getPollenLauncherRpm();
            double nectarRPM = robot.shooting.getNectarLauncherRpm();

            telemetry.addData(
                    "Pollen Target/Actual RPM",
                    "%.0f / %.0f",
                    getSelectedPollenTargetRpm(),
                    pollenRPM
            );

            telemetry.addData(
                    "Pollen Speed Mode",
                    isPollenHighSpeedMode ? "HIGH (A)" : "NORMAL (A)"
            );

            telemetry.addData(
                    "Pollen Ready",
                    "%s | Timer: %.2f",
                    pollenAtSpeedTiming
                            && pollenReadyTimer.time() >= SHOOTER_READY_STABLE_SEC
                            ? "YES" : "NO",
                    pollenReadyTimer.time()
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
                    nectarRPM
            );

            telemetry.addData(
                    "Nectar Ready",
                    "%s | Timer: %.2f",
                    nectarAtSpeedTiming
                            && nectarReadyTimer.time() >= SHOOTER_READY_STABLE_SEC
                            ? "YES" : "NO",
                    nectarReadyTimer.time()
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

            /*telemetry.addData("backButtonState", backButtonState);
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
            telemetry.addData("Ball Visible Timer", ballVisibleTimer.time());*/

            telemetry.addData("Pollen Trigger", gamepad2.left_trigger > 0.5);
            telemetry.addData("Nectar Trigger", gamepad2.right_trigger > 0.5);
            telemetry.addData("Pollen Gate Request (LB)", gamepad2.left_bumper);
            telemetry.addData("Nectar Gate Request (RB)", gamepad2.right_bumper);

            //telemetry.addData("Seek Mode", isSeekMode ? "ON" : "OFF");

            telemetry.addData(
                    "Intake Kill",
                    isIntakeKillSwitchOn
                            ? "ON (G1/G2 X to toggle)"
                            : "OFF (G1/G2 X to toggle)"
            );

            telemetry.addData(
                    "Precision",
                    "%.0f%%",
                    (1.0 - gamepad1.right_trigger
                            * (1.0 - DriveConfig.TELEOP_PRECISION_SCALE)) * 100
            );

            /*telemetry.addData("RPM LF", "%.1f", robot.drive.getLeftFrontRpm());
            telemetry.addData("RPM LR", "%.1f", robot.drive.getLeftRearRpm());
            telemetry.addData("RPM RF", "%.1f", robot.drive.getRightFrontRpm());
            telemetry.addData("RPM RR", "%.1f", robot.drive.getRightRearRpm());*/

            double avgFrontRpm =
                    (robot.drive.getLeftFrontRpm()
                            + robot.drive.getRightFrontRpm()) / 2.0;

            double avgRearRpm =
                    (robot.drive.getLeftRearRpm()
                            + robot.drive.getRightRearRpm()) / 2.0;

            /*telemetry.addData(
                    "Front/Rear RPM Ratio",
                    "%.3f",
                    avgRearRpm > 0.1 ? avgFrontRpm / avgRearRpm : 0.0
            );

             */

            // Temporary turret encoder test.
            telemetry.addData(
                    "Turret Encoder Counts",
                    robot.hardware.getAimOdoMotor().getCurrentPosition()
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

    private static double computeAimTurn(double aimError) {

        double magnitude = Range.clip(
                Math.abs(aimError) * AimConfig.AIM_TURN_KP,
                AimConfig.AIM_TURN_MIN,
                AimConfig.AIM_TURN_MAX
        );

        return Math.signum(aimError) * magnitude;
    }

    private double getSelectedPollenTargetRpm() {
        return isPollenHighSpeedMode
                ? ShootingConfig.TARGET_POLLEN_RPM_HI
                : ShootingConfig.TARGET_POLLEN_RPM;
    }

    private Pose getLocationAPose() {
        return new Pose(96, 96, 70);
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

        robot.drive.stop();
        robot.drive.resumeTeleOpDrive();
    }

    private void applyIntakeAndShooting(
            boolean isShootRequested,
            boolean isIntakeReverseRequested
    ) {

        // INTAKE
        if (isIntakeReverseRequested) {

            robot.intake.reverse();

        } else if (isIntakeKillSwitchOn) {

            robot.intake.stop();

        } else if (isShootRequested) {

            robot.intake.speed(IntakeConfig.TARGET_INTAKE_RPM_SLOW);

        } else {

            robot.intake.speed(IntakeConfig.TARGET_INTAKE_RPM_NORMAL);
        }

        // POLLEN LAUNCHER
        // LT only controls flywheel spin-up. LB controls the gate.
        if (gamepad2.left_trigger > 0.5) {

            double selectedPollenTargetRpm = getSelectedPollenTargetRpm();

            robot.shooting.startPollenShooter(
                    selectedPollenTargetRpm
            );

            double pollenRPM = robot.shooting.getPollenLauncherRpm();
            double pollenReadyRPM =
                    selectedPollenTargetRpm * SHOOTER_READY_PERCENT;

            if (pollenRPM >= pollenReadyRPM) {

                if (!pollenAtSpeedTiming) {
                    pollenReadyTimer.reset();
                    pollenAtSpeedTiming = true;
                }

                if (gamepad2.left_bumper
                        && pollenReadyTimer.time() >= SHOOTER_READY_STABLE_SEC) {

                    robot.shooting.pollenGatePosition(
                            ShootingConfig.POLLEN_GATE_OPEN
                    );

                } else {

                    robot.shooting.pollenGatePosition(
                            ShootingConfig.POLLEN_GATE_CLOSE
                    );
                }

            } else {

                pollenAtSpeedTiming = false;

                robot.shooting.pollenGatePosition(
                        ShootingConfig.POLLEN_GATE_CLOSE
                );
            }

        } else {

            pollenAtSpeedTiming = false;

            robot.shooting.pollenGatePosition(
                    ShootingConfig.POLLEN_GATE_CLOSE
            );

            robot.shooting.stopPollenShooter();
        }

        // NECTAR LAUNCHER
        // RT only controls flywheel spin-up. RB controls the gate.
        if (gamepad2.right_trigger > 0.5) {

            robot.shooting.startNectarShooter(
                    ShootingConfig.TARGET_NECTAR_RPM
            );

            double nectarRPM = robot.shooting.getNectarLauncherRpm();
            double nectarReadyRPM =
                    ShootingConfig.TARGET_NECTAR_RPM * SHOOTER_READY_PERCENT;

            if (nectarRPM >= nectarReadyRPM) {

                if (!nectarAtSpeedTiming) {
                    nectarReadyTimer.reset();
                    nectarAtSpeedTiming = true;
                }

                if (gamepad2.right_bumper
                        && nectarReadyTimer.time() >= SHOOTER_READY_STABLE_SEC) {

                    robot.shooting.nectarGatePosition(
                            ShootingConfig.NECTAR_GATE_OPEN
                    );

                } else {

                    robot.shooting.nectarGatePosition(
                            ShootingConfig.NECTAR_GATE_CLOSE
                    );
                }

            } else {

                nectarAtSpeedTiming = false;

                robot.shooting.nectarGatePosition(
                        ShootingConfig.NECTAR_GATE_CLOSE
                );
            }

        } else {

            nectarAtSpeedTiming = false;

            robot.shooting.nectarGatePosition(
                    ShootingConfig.NECTAR_GATE_CLOSE
            );

            robot.shooting.stopNectarShooter();
        }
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
            return;
        }

        // Circular translation deadzone.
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

        double driveScale = (rawR != 0) ? speedScaleTurn : speedScale;

        double precisionMultiplier =
                1.0 - rightTrigger * (1.0 - precisionScale);

        // Field-centric drive.
        double commandX = shapedX;
        double commandY = shapedY;

        if (isFieldCentric && robotPose != null) {

            double allianceOffsetRad =
                    isRedAlliance ? redAllianceOffsetRad : blueAllianceOffsetRad;

            double heading = robotPose.heading() + allianceOffsetRad;

            commandX = shapedX * Math.cos(heading)
                    - shapedY * Math.sin(heading);

            commandY = shapedX * Math.sin(heading)
                    + shapedY * Math.cos(heading);
        }

        double turnCommand = (turnOverride != null)
                ? turnOverride
                : shapedR * rotationScale * precisionMultiplier;

        double forwardPower = commandY * driveScale * precisionMultiplier;
        double strafePower = commandX * driveScale * precisionMultiplier;

        robot.drive.setTeleOpDrive(
                forwardPower,
                strafePower,
                turnCommand
        );
    }
}
