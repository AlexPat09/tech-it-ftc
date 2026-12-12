package org.firstinspires.ftc.teamcode.alexp.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.alexp.config.HardwareMapConfig;
import org.firstinspires.ftc.teamcode.alexp.config.TransferConfig;

public class Transfer {
    public DcMotor transferMotor;
    private Telemetry telemetry;

    public enum TransferState {
        SWALLOW, SPIT, STOPPED
    }

    public TransferState transferState = TransferState.STOPPED;
    private double transferSpeed = TransferConfig.TRANSFER_SPEED;

    // Previous button states, so a held button only counts once
    private boolean lastSwallowButton = false;
    private boolean lastSpitButton = false;

    public void init(HardwareMap hwMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        transferMotor = hwMap.get(DcMotor.class, HardwareMapConfig.TRANSFER_MOTOR_ID);
        transferMotor.setDirection(TransferConfig.TRANSFER_MOTOR_DIRECTION);
        transferMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        stop();
    }

    /** Run the transfer motor forward (pull balls in). */
    public void swallow() {
        transferState = TransferState.SWALLOW;
        applyPower();
    }

    /** Run the transfer motor in reverse (push balls out). */
    public void spit() {
        transferState = TransferState.SPIT;
        applyPower();
    }

    public void stop() {
        transferState = TransferState.STOPPED;
        applyPower();
    }

    /** Swallow if stopped/spitting, stop if already swallowing. */
    public void toggleSwallow() {
        if (transferState == TransferState.SWALLOW) stop();
        else swallow();
    }

    /** Spit if stopped/swallowing, stop if already spitting. */
    public void toggleSpit() {
        if (transferState == TransferState.SPIT) stop();
        else spit();
    }

    /**
     * Call every loop with the raw button values.
     * Each button toggles only once per press, no matter how long it is held.
     */
    public void drive(boolean swallowButton, boolean spitButton) {
        if (swallowButton && !lastSwallowButton) {
            toggleSwallow();
        } else if (spitButton && !lastSpitButton) {
            toggleSpit();
        }
        lastSwallowButton = swallowButton;
        lastSpitButton = spitButton;
    }

    private void applyPower() {
        switch (transferState) {
            case SWALLOW: transferMotor.setPower(transferSpeed);  break;
            case SPIT:    transferMotor.setPower(-transferSpeed); break;
            default:      transferMotor.setPower(0);         break;
        }
    }

    public double get_speed() {
        return transferSpeed;
    }

    /** Sets the speed; takes effect immediately if the motor is running. */
    public void set_speed(double newSpeed) {
        transferSpeed = Range.clip(newSpeed, -1.0, 1.0);
        applyPower();
    }

    public void logTelemetry() {
        telemetry.addData("Mid state", transferState);
        telemetry.addData("Mid speed", transferSpeed);
        telemetry.addData("Mid power", transferMotor.getPower());
    }
}
