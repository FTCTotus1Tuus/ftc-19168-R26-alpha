package org.firstinspires.ftc.teamcode.v1.opmodes;

import android.annotation.SuppressLint;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.v1.config.DriveConfig;
import org.firstinspires.ftc.teamcode.v1.config.IntakeConfig;
import org.firstinspires.ftc.teamcode.v1.config.ShootingConfig;

@TeleOp(name = "V1 TeleOp", group = "v1")
public class TeleOpMode extends RobotOpMode {

    private boolean prevStartPressed = false;
    private boolean prevXPressed = false;
    private boolean isIntakeKillSwitchOn = false;

    @SuppressLint("DefaultLocale")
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

        robot.aiming.homeAtZero();
        robot.aiming.enable();

        while (opModeIsActive() && !isStopRequested()) {
            robot.hardware.clearBulkCache();
            robot.drive.update();

            double robotX = robot.drive.getPose().x();
            double robotY = robot.drive.getPose().y();

            double robotHeadingDegrees = Math.toDegrees(robot.drive.getPose().heading());

            robot.aiming.update(robotX, robotY, robotHeadingDegrees);
            robot.turretTilt.update();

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
                    DriveConfig.TELEOP_PRECISION_SCALE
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
            telemetry.addData("Drive OK", robot.drive.isAvailable());
            telemetry.addData("Pollen Target RPM", "%.0f", robot.shooting.getPollenTargetRPM());
            telemetry.addData("Pollen Actual RPM", "%.0f", robot.shooting.getPollenLauncherRpm());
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
            double precisionScale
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

        double forwardPower = shapedY * driveScale * precisionMultiplier;
        double strafePower = shapedX * driveScale * precisionMultiplier;
        double turnPower = shapedR * rotationScale * precisionMultiplier;

        robot.drive.setTeleOpDrive(forwardPower, strafePower, turnPower);
    }
}
