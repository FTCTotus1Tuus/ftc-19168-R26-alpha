package org.firstinspires.ftc.teamcode.v1.hardware;

/**
 * RobotHardwareNames — centralized hardware name constants.
 * Used by RobotHardware to map names to devices, and by OpModes to reference devices.
 * Avoids stringly-typed code and makes renaming easier.
 * The names you use here must match the names in the Robot Controller configuration.
 */
public final class RobotHardwareNames {
    private RobotHardwareNames() {
    }

    public static final String RIGHT_FRONT_MOTOR = "rightFront";
    public static final String RIGHT_REAR_MOTOR = "rightRear";
    public static final String LEFT_REAR_MOTOR = "leftRear";
    public static final String LEFT_FRONT_MOTOR = "leftFront";
    public static final String PINPOINT = "pinpoint";
    public static final String WEBCAM_NAME = "Webcam 1";
    public static final String FRONT_POLLEN_LAUNCHER = "frontPollenLauncher";
    public static final String REAR_POLLEN_LAUNCHER = "rearPollenLauncher";
    public static final String FRONT_INTAKE_MOTOR = "frontIntakeMotor";
    public static final String REAR_INTAKE_MOTOR = "rearIntakeMotor";
    public static final String FLOWER_INTAKE_SERVO = "flowerIntakeServo";
    public static final String TURRET_ANGLE_SERVO = "turretAngleServo";
    public static final String TURRET_SPIN_SERVO = "turretSpinServo";

    // Legacy names kept for compatibility with existing subsystems/opmodes.
    public static final String POLLEN_LAUNCHER = FRONT_POLLEN_LAUNCHER;
    public static final String POLLEN_GATE_SERVO = "pollengateServo";
    public static final String INTAKE_MOTOR = FRONT_INTAKE_MOTOR;
    public static final String FLOWER_SCOOP_SERVO = FLOWER_INTAKE_SERVO;
}

