package org.firstinspires.ftc.teamcode.alexp.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.alexp.config.HardwareMapConfig;
import org.firstinspires.ftc.teamcode.alexp.config.IntakeConfig;


public class Intake {
    public DcMotor intakeMotor;

    public enum IntakeState {
        COLLECTING, DROPPING, STOPPED
    }
    public IntakeState intakeState = IntakeState.STOPPED;
    private double intakeSpeed = IntakeConfig.INTAKE_SPEED;

    // Previous button states, so a held button only counts once
    private boolean lastSwallowButton = false;
    private boolean lastSpitButton = false;

    public void init(HardwareMap hwMap, Telemetry telemetry) {
        intakeMotor = hwMap.get(DcMotor.class, HardwareMapConfig.INTAKE_MOTOR_ID);
        intakeMotor.setDirection(IntakeConfig.INTAKE_MOTOR_DIRECTION);
        stop();
    }

    /** Run the intake inward (collect balls). */
    public void swallow() {
        intakeState = IntakeState.COLLECTING;
        applyPower();
    }

    /** Run the intake outward (drop balls). */
    public void spit() {
        intakeState = IntakeState.DROPPING;
        applyPower();
    }

    public void stop() {
        intakeState = IntakeState.STOPPED;
        applyPower();
    }

    /** Collect if stopped/dropping, stop if already collecting. */
    public void toggleSwallow() {
        if (intakeState == IntakeState.COLLECTING) stop();
        else swallow();
    }

    /** Drop if stopped/collecting, stop if already dropping. */
    public void toggleSpit() {
        if (intakeState == IntakeState.DROPPING) stop();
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
        switch (intakeState) {
            case COLLECTING: intakeMotor.setPower(intakeSpeed);  break;
            case DROPPING:   intakeMotor.setPower(-intakeSpeed); break;
            default:         intakeMotor.setPower(0);            break;
        }
    }

    public double get_speed() {
        return intakeSpeed;
    }

    /** Sets the speed; takes effect immediately if the motor is running. */
    public void set_speed(double newSpeed) {
        intakeSpeed = Range.clip(newSpeed, -1.0, 1.0);
        applyPower();
    }
}
