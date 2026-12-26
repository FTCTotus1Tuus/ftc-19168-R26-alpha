
package org.firstinspires.ftc.teamcode.v1.config;

import com.acmerobotics.dashboard.config.Config;

@Config
public class TurretTiltConfig {

    // Dashboard-editable target angle
    public static double TARGET_ANGLE = 0.0;

    // Servo travel range
    public static double SERVO_MAX_DEGREES = 300.0;

    // Mechanical limits
    public static double MIN_ANGLE = 0.0;
    public static double MAX_ANGLE = 300.0;
}
