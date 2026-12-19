package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.PowerConfig;

import java.util.List;

/**
 * Watches the battery voltage and switches low-power mode on when it sags, before the hubs
 * brown out and reboot. Writes each new low and every mode change to the robot log, so after a
 * disconnect the log shows whether the voltage dropped first.
 */
public class PowerMonitor {
    private static final String TAG = "Power";

    /** null when the hardware map has no hub voltage sensor (only in tests). */
    private final VoltageSensor sensor;
    private final ElapsedTime readTimer = new ElapsedTime();
    private final ElapsedTime sinceLowReading = new ElapsedTime();
    private double volts = Double.NaN;
    private double lowest = Double.POSITIVE_INFINITY;
    private double lastLoggedLow = Double.POSITIVE_INFINITY;
    private boolean lowPower = false;

    public PowerMonitor(HardwareMap hardwareMap) {
        List<VoltageSensor> sensors = hardwareMap.getAll(VoltageSensor.class);
        sensor = sensors.isEmpty() ? null : sensors.get(0);
    }

    /** Call once per loop, before the subsystems run. */
    public void update() {
        if (sensor == null || readTimer.seconds() < PowerConfig.VOLTAGE_READ_PERIOD_S) return;
        readTimer.reset();
        volts = sensor.getVoltage();

        if (volts < lowest) {
            lowest = volts;
            if (lastLoggedLow - volts >= 0.25) {
                lastLoggedLow = volts;
                RobotLog.ii(TAG, "battery new low %.2f V", volts);
            }
        }
        if (volts < PowerConfig.LOW_VOLTAGE) {
            sinceLowReading.reset();
            if (!lowPower) {
                lowPower = true;
                RobotLog.ww(TAG, "low-power mode on at %.2f V", volts);
            }
        } else if (lowPower && volts > PowerConfig.RECOVER_VOLTAGE
                && sinceLowReading.seconds() >= PowerConfig.LOW_POWER_MIN_S) {
            lowPower = false;
            RobotLog.ii(TAG, "low-power mode off at %.2f V", volts);
        }
    }

    public boolean isLowPower() {
        return lowPower;
    }

    /** Battery voltage at the last read; NaN before the first. */
    public double getVoltage() {
        return volts;
    }

    /** Lowest voltage since the OpMode started. */
    public double getLowestVoltage() {
        return lowest;
    }

    public void addTelemetry(Telemetry telemetry) {
        if (sensor == null) return;
        telemetry.addData("Battery", "%.1f V (lowest %.1f)%s", volts, lowest,
                lowPower ? "  LOW-POWER MODE" : "");
    }
}
