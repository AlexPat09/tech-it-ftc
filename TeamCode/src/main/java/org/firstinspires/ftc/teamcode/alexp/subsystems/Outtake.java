package org.firstinspires.ftc.teamcode.alexp.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.alexp.config.HardwareMapConfig;
import org.firstinspires.ftc.teamcode.alexp.config.OuttakeConfig;

/**
 * The shooter flywheel.
 *
 * <p>With {@link OuttakeConfig#USE_VELOCITY_CONTROL} on, the speed is a fraction of the motor's top
 * speed and the hub holds that velocity with the encoder, so shots don't get shorter as the
 * battery drains.
 */
public class Outtake {
    public DcMotorEx outtakeMotor;
    private Telemetry telemetry;

    public enum OuttakeState {
        SHOOTING, STOPPED
    }
    public OuttakeState outtakeState = OuttakeState.STOPPED;
    private double outtakeSpeed = OuttakeConfig.OUTTAKE_SPEED;
    private double maxTicksPerSecond;

    // Previous button states, so a held button only counts once
    private boolean lastShootButton = false;
    private boolean lastSpeedUpButton = false;
    private boolean lastSpeedDownButton = false;

    public void init(HardwareMap hwMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        outtakeMotor = hwMap.get(DcMotorEx.class, HardwareMapConfig.OUTTAKE_MOTOR_ID);
        outtakeMotor.setDirection(OuttakeConfig.OUTTAKE_MOTOR_DIRECTION);
        // Let the flywheel coast down: braking it puts its stored energy into the gearbox.
        outtakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        // Top speed of the motor type chosen in the robot configuration, in encoder ticks per second.
        maxTicksPerSecond = outtakeMotor.getMotorType().getAchieveableMaxTicksPerSecond();
        stop();
    }

    /**
     * Call every loop with the raw button values.
     * Each button acts once per press, no matter how long it is held.
     */
    public void drive(boolean shootButton, boolean speedUpButton, boolean speedDownButton) {
        if (shootButton && !lastShootButton) {
            toggle();
        }
        if (speedUpButton && !lastSpeedUpButton) {
            set_speed(get_speed() + OuttakeConfig.SPEED_STEP);
        } else if (speedDownButton && !lastSpeedDownButton) {
            set_speed(get_speed() - OuttakeConfig.SPEED_STEP);
        }
        lastShootButton = shootButton;
        lastSpeedUpButton = speedUpButton;
        lastSpeedDownButton = speedDownButton;
    }

    /** Spin up if stopped, stop if spinning. */
    public void toggle() {
        if (outtakeState == OuttakeState.SHOOTING) stop();
        else spinUp();
    }

    public void spinUp() {
        outtakeState = OuttakeState.SHOOTING;
        applyPower();
    }

    public void stop() {
        outtakeState = OuttakeState.STOPPED;
        applyPower();
    }

    private void applyPower() {
        if (outtakeState == OuttakeState.SHOOTING && OuttakeConfig.USE_VELOCITY_CONTROL) {
            outtakeMotor.setVelocity(getTargetVelocity());  // switches the motor to RUN_USING_ENCODER
        } else {
            // In RUN_USING_ENCODER, setPower(0) means "hold 0 ticks/s", which brakes the flywheel
            // hard. Plain power mode lets it coast instead.
            outtakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            outtakeMotor.setPower(outtakeState == OuttakeState.SHOOTING ? outtakeSpeed : 0);
        }
    }

    /** Target flywheel velocity in encoder ticks per second (0 when stopped). */
    public double getTargetVelocity() {
        return outtakeState == OuttakeState.SHOOTING ? outtakeSpeed * maxTicksPerSecond : 0;
    }

    /** Measured flywheel velocity in encoder ticks per second. */
    public double getVelocity() {
        return outtakeMotor.getVelocity();
    }

    /** True once the flywheel is spinning within tolerance of its target: safe to feed a ball. */
    public boolean atSpeed() {
        if (outtakeState != OuttakeState.SHOOTING) return false;
        if (!OuttakeConfig.USE_VELOCITY_CONTROL) return true;  // nothing to compare against
        double target = getTargetVelocity();
        return Math.abs(getVelocity() - target) <= OuttakeConfig.AT_SPEED_TOLERANCE * target;
    }

    public double get_speed() {
        return outtakeSpeed;
    }

    /** Sets the speed (0..1); takes effect immediately if the flywheel is spinning. */
    public void set_speed(double newSpeed) {
        outtakeSpeed = Range.clip(newSpeed, 0.0, 1.0);
        if (outtakeState == OuttakeState.SHOOTING) applyPower();
    }

    public void logTelemetry() {
        telemetry.addData("Shooter", "%s  speed %.2f", outtakeState, outtakeSpeed);
        if (OuttakeConfig.USE_VELOCITY_CONTROL) {
            telemetry.addData("Shooter ticks/s", "%.0f / %.0f%s", getVelocity(), getTargetVelocity(),
                    atSpeed() ? "  READY" : "");
        }
    }
}
