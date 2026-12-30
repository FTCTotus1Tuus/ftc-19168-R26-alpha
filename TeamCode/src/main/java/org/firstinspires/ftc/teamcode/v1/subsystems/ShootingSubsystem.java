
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
        if (hardware.getPollenLauncher() == null) {
            return;
        }

        pollenTargetRPM = targetRPM;
        com.qualcomm.robotcore.hardware.DcMotorEx pollenLauncher = hardware.getPollenLauncher();
        if (pollenLauncher == null) {
            return;
        }

        pollenOutput = pollenController.update(
                pollenLauncher,
                targetRPM,
                ShootingConfig.POLLEN_PGAIN,
                ShootingConfig.POLLEN_IGAIN,
                ShootingConfig.POLLEN_POWER_MIN,
                ShootingConfig.POLLEN_POWER_MAX,
                ShootingConfig.POLLEN_MIN_RPM,
                ShootingConfig.POLLEN_MAX_RPM
        );

        if (hardware.getPollenLauncher() != null) {
            hardware.getPollenLauncher().setPower(pollenOutput);
        }
    }


    public double getPollenLauncherRpm() {
        if (hardware.getPollenLauncher() == null) {
            return 0.0;
        }
        else {
            return (getMotorRpm(hardware.getPollenLauncher()));
        }
    }

    public double getPollenTargetRPM() {
        return pollenTargetRPM;
    }

    public double getPollenShooterPower() {
        return pollenOutput;
    }

    public void stopPollenShooter() {
        if (hardware.getPollenLauncher() == null) {
            pollenController.reset();
            pollenOutput = 0;
            pollenTargetRPM = 0;
            return;
        }

        if (hardware.getPollenLauncher() != null) {
            hardware.getPollenLauncher().setPower(0);
        }

        pollenController.reset();

        pollenOutput = 0;
        pollenTargetRPM = 0;
    }

    public void stop() {
        stopPollenShooter();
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
