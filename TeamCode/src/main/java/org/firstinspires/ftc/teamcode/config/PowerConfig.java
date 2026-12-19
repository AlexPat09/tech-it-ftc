package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

/**
 * Battery protection. Non-final fields can be changed live from FTC Dashboard. Tune the
 * voltages from the "Battery ... lowest" telemetry and the robot log after real matches.
 */
@Config
public class PowerConfig {
    /** Below this battery voltage the robot goes into low-power mode. */
    public static double LOW_VOLTAGE = 9.0;
    /** Low-power mode ends once the voltage is back above this... */
    public static double RECOVER_VOLTAGE = 10.0;
    /** ...and no reading has been below LOW_VOLTAGE for this long, so the mode doesn't flicker. */
    public static double LOW_POWER_MIN_S = 1.0;

    /** In low-power mode, TeleOp driving is scaled by this. Autonomous paths are not. */
    public static double DRIVE_SCALE_LOW_POWER = 0.6;
    /** In low-power mode, intake power is scaled by this. */
    public static double INTAKE_SCALE_LOW_POWER = 0.5;

    /** How often to read the battery voltage. Each read is its own hub transaction (~2 ms). */
    public static double VOLTAGE_READ_PERIOD_S = 0.05;

    /** Intake or transfer drawing more than this... */
    public static double STALL_AMPS = 6.0;
    /** ...for this long is jammed, and is switched off. */
    public static double STALL_TIME_S = 0.5;
    /** How often to read a running intake or transfer motor's current (~2 ms per read). */
    public static double CURRENT_READ_PERIOD_S = 0.1;
}
