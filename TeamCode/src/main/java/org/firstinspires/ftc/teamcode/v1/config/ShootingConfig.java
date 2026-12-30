package org.firstinspires.ftc.teamcode.v1.config;

import com.acmerobotics.dashboard.config.Config;

@Config
public class ShootingConfig {

    public static final double POLLEN_ENCODER_TICKS_PER_REV = 28.0;

    /*
    ============================
     Pollen PID constants
    ============================
    */
    public static double POLLEN_PGAIN = 0.025;
    public static double POLLEN_IGAIN = 0.032;

    public static double POLLEN_PDUTY_MIN = -0.5;
    // may cause the PID to brake the motor if it overshoots — consider setting it to 0.0.
    public static double POLLEN_PDUTY_MAX = 1;

    public static double POLLEN_IDUTY_MIN = -1;
    public static double POLLEN_IDUTY_MAX = 1;

    public static double POLLEN_POWER_MIN = 0;
    public static double POLLEN_POWER_MAX = 1;

    public static double POLLEN_MIN_RPM = 0;
    public static double POLLEN_MAX_RPM = 6000;
    public static double TARGET_POLLEN_RPM = 1750;

    //PID Telemetry
    public static double[] pollenPidOutput = {0, 0, 0, 0};

}
