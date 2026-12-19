package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

/** Non-final fields can be changed live from FTC Dashboard. */
@Config
public class DriveConfig {
    /** Aim mode: turn power per radian of heading error. */
    public static double AIM_P = 1.5;

    /**
     * How fast TeleOp stick input may grow, per second: 4 means 0 to full in 0.25 s. Slowing down
     * is never limited. Starting or reversing all four drive motors at once is the biggest
     * current spike on the robot. 0 turns the ramp off.
     */
    public static double ACCEL_LIMIT = 4.0;
}
