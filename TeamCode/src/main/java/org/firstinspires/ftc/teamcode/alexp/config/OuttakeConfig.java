package org.firstinspires.ftc.teamcode.alexp.config;

//import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

//@Config
public class OuttakeConfig {
    // REVERSE with positive speed spins the flywheel the same way FORWARD with negated power did.
    public final static DcMotorSimple.Direction OUTTAKE_MOTOR_DIRECTION = DcMotorSimple.Direction.REVERSE;

    /** Flywheel speed as a fraction (0..1) of the motor's top speed in the robot configuration. */
    public static double OUTTAKE_SPEED = 0.5;
    public static double SPEED_STEP = 0.05;

    /**
     * true: the hub holds the flywheel at a set velocity using the motor's encoder, so shots stay
     * the same as the battery drains. Needs the encoder cable plugged into outm's encoder port:
     * without it the hub reads 0 and drives the motor at full power.
     * false: plain power, as before.
     */
    public static boolean USE_VELOCITY_CONTROL = true;

    /** atSpeed() is true when the flywheel is within this fraction of its target velocity. */
    public static double AT_SPEED_TOLERANCE = 0.05;
}
