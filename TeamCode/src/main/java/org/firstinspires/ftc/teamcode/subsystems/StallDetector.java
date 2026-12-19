package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.config.PowerConfig;

/**
 * Notices a motor stuck at high current, which means a jammed mechanism. Current is not part of
 * the hub's bulk read, so it reads only every {@link PowerConfig#CURRENT_READ_PERIOD_S}, and only
 * while the motor runs.
 */
final class StallDetector {
    private final DcMotorEx motor;
    private final ElapsedTime readTimer = new ElapsedTime();
    private final ElapsedTime highTimer = new ElapsedTime();
    private boolean high = false;
    private double amps = 0;

    StallDetector(DcMotorEx motor) {
        this.motor = motor;
    }

    /**
     * Call once per loop. True when the motor has drawn more than {@link PowerConfig#STALL_AMPS}
     * for {@link PowerConfig#STALL_TIME_S} while running.
     */
    boolean update(boolean running) {
        if (!running) {
            high = false;
            amps = 0;
            return false;
        }
        if (readTimer.seconds() >= PowerConfig.CURRENT_READ_PERIOD_S) {
            readTimer.reset();
            amps = motor.getCurrent(CurrentUnit.AMPS);
            if (amps < PowerConfig.STALL_AMPS) {
                high = false;
            } else if (!high) {
                high = true;
                highTimer.reset();
            }
        }
        if (high && highTimer.seconds() >= PowerConfig.STALL_TIME_S) {
            high = false;
            return true;
        }
        return false;
    }

    /** The last current reading, in amps; 0 while stopped. */
    double amps() {
        return amps;
    }
}
