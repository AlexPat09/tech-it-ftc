package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.config.IntakeConfig;

/**
 * Front roller that collects balls, with an optional sensor that sees a ball inside it. Switches
 * itself off when jammed.
 */
public class Intake implements Subsystem {
    public enum State {
        OFF(0), IN(1), OUT(-1);

        final int sign;

        State(int sign) {
            this.sign = sign;
        }
    }

    private final DcMotorEx motor;
    private final StallDetector stall;
    /** null when the robot configuration has no intake sensor. */
    private final DistanceSensor ballSensor;
    private State state = State.OFF;
    private double powerScale = 1.0;
    private boolean jammed = false;

    public Intake(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, HardwareNames.INTAKE_MOTOR);
        motor.setDirection(IntakeConfig.DIRECTION);
        motor.setPower(0);
        stall = new StallDetector(motor);
        ballSensor = hardwareMap.tryGet(DistanceSensor.class, HardwareNames.INTAKE_SENSOR);
    }

    public void setState(State state) {
        this.state = state;
        jammed = false;
    }

    /** Switches to {@code target}, or OFF if already there: one button turns a direction on and off. */
    public void toggle(State target) {
        setState(state == target ? State.OFF : target);
    }

    public State getState() {
        return state;
    }

    /** True if the intake switched itself off because it was jammed, until the next command. */
    public boolean isJammed() {
        return jammed;
    }

    /** 1 normally; Robot lowers it in low-power mode. */
    public void setPowerScale(double powerScale) {
        this.powerScale = powerScale;
    }

    public boolean hasBallSensor() {
        return ballSensor != null;
    }

    /** True when the intake sensor sees a ball. Reads the sensor (an I2C read); false without one. */
    public boolean ballInIntake() {
        return ballSensor != null
                && ballSensor.getDistance(DistanceUnit.CM) < IntakeConfig.BALL_DISTANCE_CM;
    }

    @Override
    public void periodic() {
        if (stall.update(state != State.OFF)) {
            RobotLog.ww("Intake", "jammed at %.1f A: switched off", stall.amps());
            state = State.OFF;
            jammed = true;
        }
        motor.setPower(state.sign * IntakeConfig.POWER * powerScale);  // the SDK skips repeats
    }

    @Override
    public void addTelemetry(Telemetry telemetry) {
        if (jammed) {
            telemetry.addData("Intake", "OFF: JAMMED, press again to retry");
        } else if (state == State.OFF) {
            telemetry.addData("Intake", state);
        } else {
            telemetry.addData("Intake", "%s  %.1f A", state, stall.amps());
        }
    }

    @Override
    public void stop() {
        state = State.OFF;
        motor.setPower(0);
    }
}
