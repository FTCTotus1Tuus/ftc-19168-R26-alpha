
package org.firstinspires.ftc.teamcode.v1.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.v1.config.ShootingConfig;
import org.firstinspires.ftc.teamcode.v1.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.v1.services.MotorHelper;

public class ShootingSubsystem {

    private final RobotHardware hardware;

    private final MotorHelper.PiController pollenController =
            new MotorHelper.PiController();

    private final MotorHelper.PiController nectarController =
            new MotorHelper.PiController();

    private double pollenOutput = 0;
    private double nectarOutput = 0;

    private double pollenTargetRPM = 0;
    private double nectarTargetRPM = 0;

    public ShootingSubsystem(
            HardwareMap hardwareMap,
            RobotHardware hardware
    ) {
        this.hardware = hardware;
    }

    public void initialize() {
        pollenController.reset();
        nectarController.reset();

        pollenOutput = 0;
        nectarOutput = 0;
        //hardware.getPollenBackspinner().setPower(0);
    }

    public void startPollenShooter(double targetRPM) {

        pollenTargetRPM = targetRPM;

        pollenOutput = pollenController.update(
                hardware.getPollenLauncher(),
                targetRPM,
                ShootingConfig.POLLEN_PGAIN,
                ShootingConfig.POLLEN_IGAIN,
                ShootingConfig.POLLEN_POWER_MIN,
                ShootingConfig.POLLEN_POWER_MAX,
                ShootingConfig.POLLEN_MIN_RPM,
                ShootingConfig.POLLEN_MAX_RPM
        );

        hardware.getPollenLauncher().setPower(pollenOutput);
        //hardware.getPollenBackspinner().setPower(ShootingConfig.POLLEN_BACKSPINNER_POWER);
    }

    public void startNectarShooter(double targetRPM) {

        nectarTargetRPM = targetRPM;

        nectarOutput = nectarController.update(
                hardware.getNectarLauncher(),
                targetRPM,
                ShootingConfig.NECTAR_PGAIN,
                ShootingConfig.NECTAR_IGAIN,
                ShootingConfig.NECTAR_POWER_MIN,
                ShootingConfig.NECTAR_POWER_MAX,
                ShootingConfig.NECTAR_MIN_RPM,
                ShootingConfig.NECTAR_MAX_RPM
        );

        // Preserve your existing motor direction.
        hardware.getNectarLauncher().setPower(-nectarOutput);
    }

    public void pollenGatePosition(double position) {
        hardware.getPollengateServo().setPosition(position);
    }

    public void nectarGatePosition(double position) {
        hardware.getNectargateServo().setPosition(position);
    }

    public double getPollenLauncherRpm() {

        if (hardware.getPollenLauncher() == null) {
            return 0.0;
        }

        double ticksPerRev =
                hardware.getPollenLauncher()
                        .getMotorType()
                        .getTicksPerRev();

        double ticksPerSecond =
                Math.abs(hardware.getPollenLauncher().getVelocity());

        if (ticksPerRev <= 0) {
            return ticksPerSecond;
        }

        return (ticksPerSecond * 60.0) / ticksPerRev;
    }

    public double getNectarLauncherRpm() {

        if (hardware.getNectarLauncher() == null) {
            return 0.0;
        }

        double ticksPerRev =
                hardware.getNectarLauncher()
                        .getMotorType()
                        .getTicksPerRev();

        double ticksPerSecond =
                Math.abs(hardware.getNectarLauncher().getVelocity());

        if (ticksPerRev <= 0) {
            return ticksPerSecond;
        }

        return (ticksPerSecond * 60.0) / ticksPerRev;
    }

    public double getPollenTargetRPM() {
        return pollenTargetRPM;
    }

    public double getNectarTargetRPM() {
        return nectarTargetRPM;
    }

    public double getPollenShooterPower() {
        return pollenOutput;
    }

    public double getNectarShooterPower() {
        return nectarOutput;
    }

    public void stopPollenShooter() {

        hardware.getPollenLauncher().setPower(0);
        //hardware.getPollenBackspinner().setPower(0);

        pollenController.reset();

        pollenOutput = 0;
        pollenTargetRPM = 0;
    }

    public void stopNectarShooter() {

        hardware.getNectarLauncher().setPower(0);

        nectarController.reset();

        nectarOutput = 0;
        nectarTargetRPM = 0;
    }

    public void stop() {
        stopPollenShooter();
        stopNectarShooter();
    }
}
