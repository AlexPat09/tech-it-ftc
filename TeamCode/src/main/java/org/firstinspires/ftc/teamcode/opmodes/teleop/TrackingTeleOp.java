package org.firstinspires.ftc.teamcode.opmodes.teleop;

import org.firstinspires.ftc.teamcode.field.PoseStorage;

import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Outtake;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * PedroPathingTeleOp with an aim mode: Y locks the robot's heading onto the bucket.
 *
 *   Sticks        drive (field-centric)
 *   Y             aim at bucket on/off
 *   Back / Share  make the robot's current facing "forward" for the sticks
 *   Left bumper   intake collect (press to toggle)
 *   Right bumper  intake reverse / drop (press to toggle)
 *   X             transfer on/off (press to toggle)
 *   A             shooter on/off (press to toggle)
 *   D-pad up/down shooter speed +/- 0.05
 */
@TeleOp(name = "Tracking")
public class TrackingTeleOp extends OpMode {
    private Follower follower;
    private Intake intake;
    private Transfer transfer;
    private Outtake outtake;
    private boolean inLockedAngleMode = false;
    private boolean poseFromAuto;
    /** Heading the sticks treat as "forward". */
    private double driverForwardHeading;
    private Vector2D vectorToBucket;
    private double targetAngle;
    // Must be in the same coordinates as the autonomous start pose: the pose carries over from auto.
    private final Pose bucketLocation = new Pose(20,20);
    private Controller headingLockController = Controller.pid(1.5, 0.0, 0.0);

    @Override
    public void init() {
        intake = new Intake();
        transfer = new Transfer();
        outtake = new Outtake();
        intake.init(hardwareMap, telemetry);
        transfer.init(hardwareMap, telemetry);
        outtake.init(hardwareMap, telemetry);

        follower = Constants.create(hardwareMap);
        Pose startPose = PoseStorage.autoEndPoseOr(null);
        poseFromAuto = startPose != null;
        if (!poseFromAuto) startPose = new Pose(0, 0, 0);
        follower.setPose(startPose);
        // Sticks start out relative to the way the robot faces now, as before.
        driverForwardHeading = startPose.heading();

        telemetry.addData("Start pose", poseFromAuto ? "from autonomous"
                : "(0, 0, 0): no recent auto, so the bucket position is relative to where the robot is now");
    }

    @Override
    public void loop() {
        if (gamepad1.yWasPressed()) {
            inLockedAngleMode = !inLockedAngleMode;
        }
        if (gamepad1.backWasPressed()) {
            driverForwardHeading = follower.pose().heading();
        }

        vectorToBucket = Vector2D.cartesian(
                bucketLocation.x() - follower.pose().x(),
                bucketLocation.y() - follower.pose().y()
        );
        targetAngle = vectorToBucket.theta();

        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x,
                follower.pose().heading(),
                -driverForwardHeading
        );

        if (inLockedAngleMode) {
            powers = ManualDrive.headingLock(
                    follower,
                    headingLockController,
                    powers,
                    targetAngle
            );
        }

        follower.manual(powers);
        follower.update();
        Pose robotPose = follower.pose();

        intake.drive(gamepad1.left_bumper, gamepad1.right_bumper);
        transfer.drive(gamepad1.x, false);
        outtake.drive(gamepad1.a, gamepad1.dpad_up, gamepad1.dpad_down);

        telemetry.addData("Robot X", robotPose.x());
        telemetry.addData("Robot Y", robotPose.y());
        telemetry.addData("Robot Heading", Math.toDegrees(robotPose.heading()));
        telemetry.addData("Aim lock", inLockedAngleMode);
        telemetry.addData("Intake", intake.intakeState);
        transfer.logTelemetry();
        outtake.logTelemetry();
    }
}
