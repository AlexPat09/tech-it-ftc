package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.DriveConfig;
import org.firstinspires.ftc.teamcode.field.FieldPoses;

/**
 * The drivetrain, through Pedro's follower. Autonomous uses {@link #follower} directly (follow,
 * hold); TeleOp calls {@link #driveFieldCentric} once per loop. TeleOp input is ramped
 * ({@link DriveConfig#ACCEL_LIMIT}) so the four motors never all start or reverse at once.
 */
public class Drive implements Subsystem {
    public enum Mode {
        /** Sticks drive the robot. */
        FREE,
        /** As FREE, but the robot holds its position when the sticks are released. */
        HOLD,
        /** As FREE, but the robot keeps facing {@link FieldPoses#BUCKET}; the turn stick is ignored. */
        AIM
    }

    public final Follower follower;
    private final Controller aimController = Controller.proportional(() -> DriveConfig.AIM_P);
    private final ElapsedTime rampTimer = new ElapsedTime();
    private Mode mode = Mode.FREE;
    /** Heading the sticks treat as "forward". */
    private double forwardHeading;
    private double powerScale = 1.0;
    /** This loop's stick input, applied in periodic(). */
    private boolean hasStickInput = false;
    private double stickForward, stickLeft, stickTurn;
    /** Stick input after the acceleration ramp. */
    private double rampedForward, rampedLeft, rampedTurn;

    public Drive(Follower follower, Pose startPose) {
        this.follower = follower;
        follower.setPose(startPose);
        forwardHeading = startPose.heading();
    }

    /**
     * TeleOp driving, field-centric. Each input is -1..1: forward, left and counter-clockwise are
     * positive. Call once per loop; periodic() applies it.
     */
    public void driveFieldCentric(double forward, double left, double turn) {
        stickForward = forward;
        stickLeft = left;
        stickTurn = turn;
        hasStickInput = true;
    }

    /** 1 normally; Robot lowers it in low-power mode. Scales TeleOp driving, not autonomous paths. */
    public void setPowerScale(double powerScale) {
        this.powerScale = powerScale;
    }

    public void setMode(Mode mode) {
        this.mode = mode;
    }

    /** Switches to {@code target}, or back to FREE if already there. */
    public void toggleMode(Mode target) {
        mode = mode == target ? Mode.FREE : target;
    }

    public Mode getMode() {
        return mode;
    }

    /** From now on, pushing the stick forward drives the way the robot faces now. */
    public void resetForward() {
        forwardHeading = follower.pose().heading();
    }

    /** Field heading, in radians, from the robot to {@code target}. */
    public double headingTo(Pose target) {
        Pose pose = follower.pose();
        return Math.atan2(target.y() - pose.y(), target.x() - pose.x());
    }

    @Override
    public void periodic() {
        double dt = Math.min(rampTimer.seconds(), 0.1);  // a long pause must not allow a jump
        rampTimer.reset();
        if (hasStickInput) {
            hasStickInput = false;
            applyStickInput(dt);
        }
        follower.update();  // reads odometry, then drives the motors for the current mode
    }

    private void applyStickInput(double dt) {
        double maxStep = DriveConfig.ACCEL_LIMIT > 0 ? DriveConfig.ACCEL_LIMIT * dt : Double.POSITIVE_INFINITY;
        rampedForward = ramp(rampedForward, stickForward * powerScale, maxStep);
        rampedLeft = ramp(rampedLeft, stickLeft * powerScale, maxStep);
        rampedTurn = ramp(rampedTurn, stickTurn * powerScale, maxStep);

        Pose pose = follower.pose();
        DrivePowers powers = ManualDrive.fieldCentric(rampedForward, rampedLeft, rampedTurn,
                pose.heading(), -forwardHeading);
        switch (mode) {
            case HOLD:
                ManualDrive.driveOrHold(follower, powers);
                break;
            case AIM:
                DrivePowers aimed = ManualDrive.headingLock(follower, aimController, powers, headingTo(FieldPoses.BUCKET));
                follower.manual(new DrivePowers(aimed.forward(), aimed.strafe(), aimed.turn() * powerScale));
                break;
            default:
                follower.manual(powers);
                break;
        }
    }

    /**
     * Moves {@code current} toward {@code target}, growing by at most {@code maxStep}. Shrinking
     * toward 0 is immediate, and a reversal drops to 0 first, then grows again.
     */
    static double ramp(double current, double target, double maxStep) {
        if (current * target < 0) current = 0;
        if (Math.abs(target) <= Math.abs(current)) return target;
        return current + Math.max(-maxStep, Math.min(maxStep, target - current));
    }

    @Override
    public void addTelemetry(Telemetry telemetry) {
        Pose pose = follower.pose();
        telemetry.addData("Pose", "x %.1f  y %.1f  heading %.1f°",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Drive mode", mode);
    }

    @Override
    public void stop() {
        follower.stop();
        follower.drivetrain.stop();
    }
}
