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
    public static final String POLLEN_LAUNCHER = "frontPollenLauncher";
    public static final String FRONT_INTAKE_MOTOR = "frontIntakeMotor";
    //public static final String REAR_INTAKE_MOTOR = "rearIntakeMotor";
    public static final String FLOWER_INTAKE_SERVO = "flowerIntakeServo";
    public static final String TURRET_ANGLE_SERVO = "turretAngleServo";
    public static final String AIMING_MOTOR = "aimingMotor";
}

