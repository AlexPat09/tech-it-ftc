package org.firstinspires.ftc.teamcode.opmodes.teleop;

import org.firstinspires.ftc.teamcode.field.PoseStorage;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Outtake;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Field-centric driving plus intake, transfer and shooter, all on gamepad1.
 *
 *   Sticks        drive (field-centric)
 *   Y             hold-position mode on/off
 *   Back / Share  make the robot's current facing "forward" for the sticks
 *   Left bumper   intake collect (press to toggle)
 *   Right bumper  intake reverse / drop (press to toggle)
 *   X             transfer on/off (press to toggle)
 *   A             shooter on/off (press to toggle)
 *   D-pad up/down shooter speed +/- 0.05
 */
@TeleOp(name = "PedroPathing")
public class PedroPathingTeleOp extends OpMode {
    private Follower follower;
    private Intake intake;
    private Transfer transfer;
    private Outtake outtake;
    private boolean inHoldMode = false;
    private boolean poseFromAuto;
    /** Heading the sticks treat as "forward". */
    private double driverForwardHeading;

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

        telemetry.addData("Start pose", poseFromAuto ? "from autonomous" : "(0, 0, 0): no recent auto");
    }

    @Override
    public void loop() {
        if (gamepad1.yWasPressed()) {
            inHoldMode = !inHoldMode;
        }
        if (gamepad1.backWasPressed()) {
            driverForwardHeading = follower.pose().heading();
        }

        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x,
                follower.pose().heading(),
                -driverForwardHeading
        );
        if (inHoldMode) {
            ManualDrive.driveOrHold(follower, powers);
        } else {
            follower.manual(powers);
        }
        follower.update();
        Pose robotPose = follower.pose();

        intake.drive(gamepad1.left_bumper, gamepad1.right_bumper);
        transfer.drive(gamepad1.x, false);
        outtake.drive(gamepad1.a, gamepad1.dpad_up, gamepad1.dpad_down);

        telemetry.addData("Robot X", robotPose.x());
        telemetry.addData("Robot Y", robotPose.y());
        telemetry.addData("Robot Heading", Math.toDegrees(robotPose.heading()));
        telemetry.addData("Hold mode", inHoldMode);
        telemetry.addData("Intake", intake.intakeState);
        transfer.logTelemetry();
        outtake.logTelemetry();
    }
}
