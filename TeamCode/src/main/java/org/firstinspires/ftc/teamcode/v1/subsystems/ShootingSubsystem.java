
package org.firstinspires.ftc.teamcode.v1.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.v1.config.ShootingConfig;
import org.firstinspires.ftc.teamcode.v1.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.v1.services.MotorHelper;

public class ShootingSubsystem {

    private final RobotHardware hardware;

    private final MotorHelper.PiController pollenController =
            new MotorHelper.PiController();

    private double pollenOutput = 0;

    private double pollenTargetRPM = 0;

    public ShootingSubsystem(
            HardwareMap hardwareMap,
            RobotHardware hardware
    ) {
        this.hardware = hardware;
    }

    public void initialize() {
        pollenController.reset();

        pollenOutput = 0;
    }

    public void startPollenShooter(double targetRPM) {
        if (hardware.getFrontPollenLauncher() == null && hardware.getRearPollenLauncher() == null) {
            return;
        }

        pollenTargetRPM = targetRPM;
        com.qualcomm.robotcore.hardware.DcMotorEx primaryLauncher = getPrimaryPollenLauncher();
        if (primaryLauncher == null) {
            return;
        }

        pollenOutput = pollenController.update(
                primaryLauncher,
                targetRPM,
                ShootingConfig.POLLEN_PGAIN,
                ShootingConfig.POLLEN_IGAIN,
                ShootingConfig.POLLEN_POWER_MIN,
                ShootingConfig.POLLEN_POWER_MAX,
                ShootingConfig.POLLEN_MIN_RPM,
                ShootingConfig.POLLEN_MAX_RPM
        );

        if (hardware.getFrontPollenLauncher() != null) {
            hardware.getFrontPollenLauncher().setPower(pollenOutput);
        }
        if (hardware.getRearPollenLauncher() != null) {
            hardware.getRearPollenLauncher().setPower(pollenOutput);
        }
    }

    public void pollenGatePosition(double position) {
        com.qualcomm.robotcore.hardware.Servo pollenGateServo = hardware.getPollengateServo();
        if (pollenGateServo != null) {
            pollenGateServo.setPosition(position);
        }
    }

    public double getPollenLauncherRpm() {
        double frontRpm = getMotorRpm(hardware.getFrontPollenLauncher());
        double rearRpm = getMotorRpm(hardware.getRearPollenLauncher());

        boolean hasFront = hardware.getFrontPollenLauncher() != null;
        boolean hasRear = hardware.getRearPollenLauncher() != null;
        if (!hasFront && !hasRear) {
            return 0.0;
        }
        if (hasFront && hasRear) {
            return (frontRpm + rearRpm) / 2.0;
        }
        return hasFront ? frontRpm : rearRpm;
    }

    public double getPollenTargetRPM() {
        return pollenTargetRPM;
    }

    public double getPollenShooterPower() {
        return pollenOutput;
    }

    public void stopPollenShooter() {
        if (hardware.getFrontPollenLauncher() == null && hardware.getRearPollenLauncher() == null) {
            pollenController.reset();
            pollenOutput = 0;
            pollenTargetRPM = 0;
            return;
        }

        if (hardware.getFrontPollenLauncher() != null) {
            hardware.getFrontPollenLauncher().setPower(0);
        }
        if (hardware.getRearPollenLauncher() != null) {
            hardware.getRearPollenLauncher().setPower(0);
        }

        pollenController.reset();

        pollenOutput = 0;
        pollenTargetRPM = 0;
    }

    public void stop() {
        stopPollenShooter();
    }

    private com.qualcomm.robotcore.hardware.DcMotorEx getPrimaryPollenLauncher() {
        if (hardware.getFrontPollenLauncher() != null) {
            return hardware.getFrontPollenLauncher();
        }
        return hardware.getRearPollenLauncher();
    }

    private static double getMotorRpm(com.qualcomm.robotcore.hardware.DcMotorEx motor) {
        if (motor == null) {
            return 0.0;
        }

        double ticksPerRev = motor.getMotorType().getTicksPerRev();
        double ticksPerSecond = Math.abs(motor.getVelocity());

        if (ticksPerRev <= 0) {
            return ticksPerSecond;
        }

        return (ticksPerSecond * 60.0) / ticksPerRev;
    }
}
