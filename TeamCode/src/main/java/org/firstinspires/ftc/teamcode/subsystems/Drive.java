package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.utils.Angle;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.DriveConfig;
import org.firstinspires.ftc.teamcode.field.FieldPoses;

/**
 * The drivetrain, through Pedro's follower. Autonomous uses {@link #follower} directly (follow,
 * hold); TeleOp calls {@link #driveFieldCentric} once per loop.
 */
public class Drive implements Subsystem {
    public enum Mode {
        /** Joysticks drive the robot. */
        FREE,
        /** As FREE, but the robot holds its position when the joysticks are released. */
        HOLD,
        /** As FREE, but the robot keeps facing {@link FieldPoses#BUCKET}; the turn joystick is ignored. */
        AIM
    }

    public final Follower follower;
    private Mode mode = Mode.FREE;
    private double forwardHeading; /** Heading the joysticks treat as "forward". */

    public Drive(Follower follower, Pose startPose) {
        this.follower = follower;
        follower.setPose(startPose);
        forwardHeading = startPose.heading();
    }

    /**
     * TeleOp driving, field-centric. Each input is -1..1: forward, left and counter-clockwise are
     * positive.
     */
    public void driveFieldCentric(double forward, double left, double turn) {
        Pose pose = follower.pose();
        DrivePowers powers = ManualDrive.fieldCentric(forward, left, turn, pose.heading(), -forwardHeading);
        switch (mode) {
            case HOLD:
                ManualDrive.driveOrHold(follower, powers);
                break;
            case AIM:
                Vector2D velocity = follower.velocity().toVector2D();

                double rawDist = Math.hypot(FieldPoses.BUCKET.x() - pose.x(), FieldPoses.BUCKET.y() - pose.y());
                double projectileSpeed = 250.0;
                double timeOfFlight = rawDist / projectileSpeed;

                Pose virtualTarget = new Pose(
                        FieldPoses.BUCKET.x() - (velocity.x() * timeOfFlight),
                        FieldPoses.BUCKET.y() - (velocity.y() * timeOfFlight)
                );

                double dx = virtualTarget.x() - pose.x();
                double dy = virtualTarget.y() - pose.y();
                double distSq = Math.max(dx * dx + dy * dy, 1.0);
                double omegaFF = (dx * velocity.y() - dy * velocity.x()) / distSq;

                double targetHeading = headingTo(virtualTarget);
                double error = Angle.normalizeSigned(targetHeading - pose.heading());

                Controller aimController = Controller.pid(DriveConfig.AIM_P, DriveConfig.AIM_I, DriveConfig.AIM_D);
                double autoTurn = aimController.calculate(targetHeading,error) - (DriveConfig.AIM_V * omegaFF);

                powers = ManualDrive.fieldCentric(forward, left, autoTurn, pose.heading(), -forwardHeading);
                follower.manual(powers);
                break;

            default:
                follower.manual(powers);
                break;
        }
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
        follower.update();  // reads odometry, then drives the motors for the current mode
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
