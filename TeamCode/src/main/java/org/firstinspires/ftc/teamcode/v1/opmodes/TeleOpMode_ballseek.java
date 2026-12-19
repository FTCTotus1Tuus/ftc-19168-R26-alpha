package org.firstinspires.ftc.teamcode.v1.opmodes;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.v1.config.DriveConfig;
import org.firstinspires.ftc.teamcode.v1.config.IntakeConfig;
import org.firstinspires.ftc.teamcode.v1.config.ShootingConfig;

@TeleOp(name = "V1 TeleOp_ballseek", group = "v1")
public class TeleOpMode_ballseek extends RobotOpMode {

    private boolean isFieldCentric = false;
    private boolean prevBackPressed = false;
    private boolean prevStartPressed = false;
    private boolean prevXPressed = false;
    private int backButtonState = 0;
    private boolean isIntakeKillSwitchOn = false;

    @Override
    public void runOpMode() throws InterruptedException {
        initRobot();

        if (robot.drive.isAvailable()) {
            telemetry.addLine("Ready");
        } else {
            telemetry.addLine("Drive unavailable — check motor config and re-init.");
        }
        telemetry.update();

        waitForStart();
        if (isStopRequested()) {
            stopRobot();
            return;
        }

        while (opModeIsActive() && !isStopRequested()) {
            robot.hardware.clearBulkCache();
            robot.drive.update();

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
            } else if (backButtonState == 1) {
                isFieldCentric = true;
                DriveConfig.TELEOP_FIELD_CENTRIC_IS_RED_ALLIANCE = false;
            } else {
                isFieldCentric = true;
                DriveConfig.TELEOP_FIELD_CENTRIC_IS_RED_ALLIANCE = true;
            }
            boolean startPressed = gamepad1.start;
            if (startPressed && !prevStartPressed) {
                robot.localization.resetToOrigin();
            }

            prevStartPressed = startPressed;


            boolean xPressed = gamepad2.x;
            if (xPressed && !prevXPressed) {
                isIntakeKillSwitchOn = !isIntakeKillSwitchOn;
            }
            prevXPressed = xPressed;

            boolean isPollenShootRequested = gamepad2.left_trigger > 0.5;
            boolean isIntakeReverseRequested = gamepad2.b;

            applyIntakeAndShooting(isPollenShootRequested, isIntakeReverseRequested);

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
                    robot.drive.getPose()
            );

            Pose pose = robot.drive.getPose();
            telemetry.addData(
                    "Pose",
                    pose == null
                            ? "N/A"
                            : String.format("(%.2f, %.2f) %.2f°", pose.x(), pose.y(), Math.toDegrees(pose.heading()))
            );
            telemetry.addData("Pollen Shooter", isPollenShootRequested ? "ON" : "OFF");
            telemetry.addData("Intake Reverse", isIntakeReverseRequested ? "ON" : "OFF");
            telemetry.addData("Intake Kill", isIntakeKillSwitchOn ? "ON" : "OFF");
            telemetry.addData("Back Button State", backButtonState);
            telemetry.addData("Drive OK", robot.drive.isAvailable());
            telemetry.update();
            idle();
        }

        stopRobot();
    }

    private void applyIntakeAndShooting(
            boolean isShootRequested,
            boolean isIntakeReverseRequested
    ) {
        if (isIntakeReverseRequested) {
            robot.intake.reverse();
        } else if (isIntakeKillSwitchOn) {
            robot.intake.stop();
        } else if (isShootRequested) {
            robot.intake.speed(IntakeConfig.TARGET_INTAKE_RPM_SLOW);
        } else {
            robot.intake.speed(IntakeConfig.TARGET_INTAKE_RPM_NORMAL);
        }

        if (isShootRequested) {
            robot.shooting.startPollenShooter(
                    ShootingConfig.TARGET_POLLEN_RPM
            );
        } else {
            robot.shooting.stopPollenShooter();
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
            Pose robotPose
    ) {
        double magnitude = Math.hypot(leftStickX, leftStickY);
        double translationScale = (magnitude <= deadzone || magnitude == 0)
                ? 0
                : (magnitude - deadzone) / (1.0 - deadzone);

        double rawY = (translationScale == 0) ? 0 : (-leftStickY / magnitude) * translationScale;
        double rawX = (translationScale == 0) ? 0 : (-leftStickX / magnitude) * translationScale;
        double rawR = (Math.abs(rightStickX) <= deadzone) ? 0 : -rightStickX;

        double shapedY = Math.signum(rawY) * Math.pow(Math.abs(rawY), inputExponentForward);
        double shapedX = Math.signum(rawX) * Math.pow(Math.abs(rawX), inputExponentStrafe);
        double shapedR = Math.signum(rawR) * Math.pow(Math.abs(rawR), inputExponentForward);

        double driveScale = (rawR != 0) ? speedScaleTurn : speedScale;
        double precisionMultiplier = 1.0 - rightTrigger * (1.0 - precisionScale);

        double commandX = shapedX;
        double commandY = shapedY;
        if (isFieldCentric && robotPose != null) {
            double allianceOffsetRad = isRedAlliance ? redAllianceOffsetRad : blueAllianceOffsetRad;
            double heading = robotPose.heading() + allianceOffsetRad;
            commandX = shapedX * Math.cos(heading) - shapedY * Math.sin(heading);
            commandY = shapedX * Math.sin(heading) + shapedY * Math.cos(heading);
        }

        double forwardPower = commandY * driveScale * precisionMultiplier;
        double strafePower = commandX * driveScale * precisionMultiplier;
        double turnPower = shapedR * rotationScale * precisionMultiplier;

        robot.drive.setTeleOpDrive(forwardPower, strafePower, turnPower);
    }
}
