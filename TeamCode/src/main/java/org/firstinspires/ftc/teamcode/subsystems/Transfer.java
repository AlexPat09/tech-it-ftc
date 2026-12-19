package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.config.TransferConfig;

/** Moves balls from the intake to the shooter. Switches itself off when jammed. */
public class Transfer implements Subsystem {
    public enum State {
        OFF(0), FEED(1), REVERSE(-1);

        final int sign;

        State(int sign) {
            this.sign = sign;
        }
    }

    private final DcMotorEx motor;
    private final StallDetector stall;
    private State state = State.OFF;
    private boolean jammed = false;

    public Transfer(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, HardwareNames.TRANSFER_MOTOR);
        motor.setDirection(TransferConfig.DIRECTION);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setPower(0);
        stall = new StallDetector(motor);
    }

    public void setState(State state) {
        this.state = state;
        jammed = false;
    }

    /** Switches to {@code target}, or OFF if already there. */
    public void toggle(State target) {
        setState(state == target ? State.OFF : target);
    }

    public State getState() {
        return state;
    }

    /** True if the transfer switched itself off because it was jammed, until the next command. */
    public boolean isJammed() {
        return jammed;
    }

    @Override
    public void periodic() {
        if (stall.update(state != State.OFF)) {
            RobotLog.ww("Transfer", "jammed at %.1f A: switched off", stall.amps());
            state = State.OFF;
            jammed = true;
        }
        motor.setPower(state.sign * TransferConfig.POWER);
    }

    @Override
    public void addTelemetry(Telemetry telemetry) {
        if (jammed) {
            telemetry.addData("Transfer", "OFF: JAMMED, press again to retry");
        } else if (state == State.OFF) {
            telemetry.addData("Transfer", state);
        } else {
            telemetry.addData("Transfer", "%s  %.1f A", state, stall.amps());
        }
    }

    @Override
    public void stop() {
        state = State.OFF;
        motor.setPower(0);
    }
}
