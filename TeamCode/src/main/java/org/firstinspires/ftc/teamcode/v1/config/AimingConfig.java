
package org.firstinspires.ftc.teamcode.v1.config;

import com.acmerobotics.dashboard.config.Config;

@Config
public class AimingConfig {

    // =========================================
    // ALLIANCE SELECTION
    // =========================================

    // Dashboard: "RED" or "BLUE"
    public static String ALLIANCE_COLOR = "BLUE";

    // Robot Y below this value selects Near.
    // Robot Y at or above this value selects Far.
    public static double NEAR_FAR_Y_THRESHOLD = 70.0;


    // =========================================
    // RED GOALS
    // =========================================

    public static double RED_NEAR_GOAL_X = 85.0;
    public static double RED_NEAR_GOAL_Y = 57.0;

    public static double RED_FAR_GOAL_X = 85.0;
    public static double RED_FAR_GOAL_Y = 85.0;


    // =========================================
    // BLUE GOALS
    // =========================================

    public static double BLUE_NEAR_GOAL_X = 57.0;
    public static double BLUE_NEAR_GOAL_Y = 57.0;

    public static double BLUE_FAR_GOAL_X = 57.0;
    public static double BLUE_FAR_GOAL_Y = 85.0;


    // =========================================
    // MOTOR AND ENCODER SETTINGS
    // =========================================

    // Encoder counts for one motor revolution.
    public static double COUNTS_PER_REVOLUTION = 538.0;

    // Motor revolutions per aiming gear revolution.
    public static double GEAR_RATIO = 176.0/64.0;

    // Set to -1 if the motor direction is reversed.
    public static double DIRECTION_SIGN = -1.0;

    // Motor power while moving to target.
    public static double MOTOR_POWER = 0.20;

    // Ignore tiny target changes.
    public static int TARGET_UPDATE_THRESHOLD = 2;
    public static double ANGLE_OFFSET = 0;


    // =========================================
    // MECHANICAL LIMITS
    // =========================================

    // Maximum aiming angle in either direction.
    public static double MAX_AIM_ANGLE_DEGREES = 180.0;

    // Encoder counts allowed from target.
    public static int AT_TARGET_TOLERANCE_COUNTS = 2;
}