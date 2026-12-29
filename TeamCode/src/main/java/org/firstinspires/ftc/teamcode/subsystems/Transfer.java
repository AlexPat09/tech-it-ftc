package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.config.TransferConfig;

/** Moves balls from the intake to the shooter. */
public class Transfer implements Subsystem {
    public enum State {
        OFF(0), FEED(1), REVERSE(-1);

        final int sign;

        State(int sign) {
            this.sign = sign;
        }
    }

    private final DcMotorEx motor;
    private State state = State.OFF;
    private int encoderTicksPerRevolution = 28;
    private int gearRatio = 5;

    public Transfer(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, HardwareNames.TRANSFER_MOTOR);
        motor.setDirection(TransferConfig.DIRECTION);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setPower(0);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
    }

    public void setState(State state) {
        this.state = state;
    }

    public State getState() {
        return state;
    }

    public void transferOnce() {
        motor.setTargetPosition(motor.getCurrentPosition() + encoderTicksPerRevolution*gearRatio*2);
        motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        setState(State.FEED);
    }

    @Override
    public void periodic() {
        motor.setPower(state.sign * TransferConfig.POWER);
    }

    @Override
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Transfer", state);
    }

    @Override
    public void stop() {
        state = State.OFF;
        motor.setPower(0);
    }
}
