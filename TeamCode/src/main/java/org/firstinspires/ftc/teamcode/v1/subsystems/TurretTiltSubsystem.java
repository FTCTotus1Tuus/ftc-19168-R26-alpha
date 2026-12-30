
package org.firstinspires.ftc.teamcode.v1.subsystems;

import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.v1.config.TurretTiltConfig;
import org.firstinspires.ftc.teamcode.v1.hardware.RobotHardware;

public class TurretTiltSubsystem {

    private final RobotHardware hardware;
    private Servo tiltServo;

    private double commandedAngle = 0.0;

    public TurretTiltSubsystem(
            com.qualcomm.robotcore.hardware.HardwareMap hardwareMap,
            RobotHardware hardware) {
        this.hardware = hardware;
    }

    public void initialize() {
        tiltServo = hardware.getTurretTiltServo();

        if (tiltServo != null) {
            update();
        }
    }

    public void update() {
        setAngle(TurretTiltConfig.TARGET_ANGLE);
    }

    public void setAngle(double degrees) {
        if (tiltServo == null) return;

        degrees = Math.max(
                TurretTiltConfig.MIN_ANGLE,
                Math.min(TurretTiltConfig.MAX_ANGLE, degrees)
        );

        commandedAngle = degrees;

        double position = degrees / TurretTiltConfig.SERVO_MAX_DEGREES;
        position = Math.max(0.0, Math.min(1.0, position));

        tiltServo.setPosition(position);
    }

    public double getCommandedAngle() {
        return commandedAngle;
    }

    public double getServoPosition() {
        if (tiltServo == null) return 0.0;
        return tiltServo.getPosition();
    }

    public double getTargetAngle() {
        return TurretTiltConfig.TARGET_ANGLE;
    }

    public void stop() {
        // Positional servo holds its last commanded position.
    }
}