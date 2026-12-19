package org.firstinspires.ftc.teamcode.opmodes.auto;

import org.firstinspires.ftc.teamcode.field.PoseStorage;

import android.util.Size;

import com.acmerobotics.dashboard.FtcDashboard;
import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.config.HardwareMapConfig;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.vision.yolo.Yolo26Processor;
import org.firstinspires.ftc.teamcode.vision.yolo.YoloDetection;
import org.firstinspires.ftc.vision.VisionPortal;

import java.util.Collections;
import java.util.List;

@Autonomous(name = "YOLO Ball Interrupt Auto")
public class YoloBallAuto extends LinearOpMode {

    public enum AutoState {
        SEARCH_LINE,
        TURN_TO_BALL,
        DRIVE_TO_BALL,
        RETURN_TO_END,
        DONE
    }

    // Every state that waits on the robot has a timeout, so the auto can never hang.
    private static final double TURN_TIMEOUT_S = 1.5;
    private static final double DRIVE_TIMEOUT_S = 2.5;
    private static final double RETURN_TIMEOUT_S = 5.0;
    private static final double TURN_TOLERANCE_RAD = Math.toRadians(2.5);
    private static final double MAX_CHASE_DISTANCE = 30.0;  // inches
    /** With an intake sensor: a ball closer than this is in the intake. */
    private static final double BALL_IN_INTAKE_CM = 5.0;
    /**
     * Without an intake sensor: the ball counts as collected once YOLO has not seen any ball for
     * this long. A single missed frame is not enough.
     */
    private static final double BALL_LOST_S = 0.4;

    private Intake intake;
    private DistanceSensor ballSensor;  // optional: null when not in the robot configuration
    private Follower follower;
    private AutoState currentState = AutoState.SEARCH_LINE;

    private final Pose startPose = new Pose(0, 0, Math.toRadians(0));
    private final Pose lineEndPose = new Pose(36, 0, Math.toRadians(0));

    private Path searchLinePath;
    private double targetBallHeading = 0;
    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime ballLostTimer = new ElapsedTime();
    /** This loop's detections. The camera thread replaces yolo's list at any time, so read it once. */
    private List<YoloDetection> detections = Collections.emptyList();
    private Yolo26Processor yolo = null;
    private VisionPortal portal = null;
    private boolean visionClosed = false;

    @Override
    public void runOpMode() throws InterruptedException {
        intake = new Intake();
        intake.init(hardwareMap, telemetry);
        ballSensor = hardwareMap.tryGet(DistanceSensor.class, HardwareMapConfig.INTAKE_SENSOR_ID);
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();

        try {
            // Build the initial straight search path
            searchLinePath = Paths.line(startPose, lineEndPose)
                    .linear(startPose, lineEndPose).with(Constants.foresightConfig.maxPathSpeed.at(0.2));

            // Initialize YOLO vision pipeline
            yolo = new Yolo26Processor.Builder()
                    .setModel("yolo/balls26half_192x160_int8.tflite")
                    .setNumThreads(4)
                    .setMinConfidence(0.20f)
                    .build();

            portal = new VisionPortal.Builder()
                    .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                    .setCameraResolution(new Size(640, 480))
                    .addProcessor(yolo)
                    .build();

            FtcDashboard dashboard = FtcDashboard.getInstance();
            if (dashboard != null) dashboard.startCameraStream(portal, 5);

            telemetry.addData("Ball sensor", ballSensor != null ? "found"
                    : "none (\"" + HardwareMapConfig.INTAKE_SENSOR_ID + "\"): using the camera instead");
            telemetry.update();

            waitForStart();
            follower.follow(searchLinePath);
            setState(AutoState.SEARCH_LINE);

            while (opModeIsActive()) {
                follower.update();
                detections = visionClosed ? Collections.<YoloDetection>emptyList() : yolo.getDetections();
                updateStateMachine();

                Pose pose = follower.pose();
                telemetry.addData("State", "%s (%.1f s)", currentState, stateTimer.seconds());
                telemetry.addData("Pose", "x %.1f  y %.1f  heading %.1f deg",
                        pose.x(), pose.y(), Math.toDegrees(pose.heading()));
                telemetry.addData("Balls seen", detections.size());
                telemetry.update();
            }
        } finally {
            // Runs when the match ends too: TeleOp starts from this pose, and the camera and the
            // model's native memory are released.
            PoseStorage.saveAutoEndPose(follower.pose());
            intake.stop();
            closeVision();
        }
    }

    private void updateStateMachine() {
        switch (currentState) {
            case SEARCH_LINE:
                // 1. Check YOLO continuously while moving
                if (!detections.isEmpty()) {
                    Pose currentPose = follower.pose();

                    // horizontalAngleDeg is in degrees and positive when the ball is RIGHT of
                    // centre. Pedro headings are radians, counter-clockwise positive, so a ball on
                    // the right means turning clockwise: subtract. (Assumes a forward-facing,
                    // upright camera.)
                    double angleToBallRad = Math.toRadians(detections.get(0).horizontalAngleDeg);
                    targetBallHeading = normalizeRadians(currentPose.heading() - angleToBallRad);

                    // Stop following the line and hold current X/Y while turning to the new angle
                    Pose turnPose = new Pose(currentPose.x(), currentPose.y(), targetBallHeading);
                    follower.hold(turnPose);

                    setState(AutoState.TURN_TO_BALL);
                }
                // 2. If no ball is seen by the end of the line, finish
                else if (!follower.isBusy()) {
                    setState(AutoState.DONE);
                }
                break;

            case TURN_TO_BALL:
                // Wait until the robot finishes rotating toward the ball. On timeout, chase anyway:
                // the chase path keeps correcting the heading while it drives.
                double headingError = Math.abs(normalizeRadians(targetBallHeading - follower.pose().heading()));
                if (headingError < TURN_TOLERANCE_RAD || stateTimer.seconds() > TURN_TIMEOUT_S) {
                    // Build a straight path forward along the ball's heading
                    Pose current = follower.pose();
                    Pose chaseEnd = new Pose(
                            current.x() + MAX_CHASE_DISTANCE * Math.cos(targetBallHeading),
                            current.y() + MAX_CHASE_DISTANCE * Math.sin(targetBallHeading),
                            targetBallHeading
                    );

                    Path chasePath = Paths.line(current, chaseEnd).constant(targetBallHeading).with(Constants.foresightConfig.maxPathSpeed.at(0.2));
                    follower.follow(chasePath);
                    intake.swallow();
                    ballLostTimer.reset();

                    setState(AutoState.DRIVE_TO_BALL);
                }
                break;

            case DRIVE_TO_BALL:
                if (!detections.isEmpty()) ballLostTimer.reset();
                if (intakeHasBall() || !follower.isBusy() || stateTimer.seconds() > DRIVE_TIMEOUT_S) {
                    intake.stop();

                    // Generate a return path dynamically from wherever the robot picked up the ball
                    Pose pickupPose = follower.pose();
                    Path returnPath = Paths.line(pickupPose, lineEndPose)
                            .linear(pickupPose, lineEndPose).with(Constants.foresightConfig.maxPathSpeed.at(0.2));

                    follower.follow(returnPath);
                    setState(AutoState.RETURN_TO_END);
                }
                break;

            case RETURN_TO_END:
                if (!follower.isBusy()) {
                    setState(AutoState.DONE);
                } else if (stateTimer.seconds() > RETURN_TIMEOUT_S) {
                    follower.hold(follower.pose());  // stuck: stop pushing
                    setState(AutoState.DONE);
                }
                break;

            case DONE:
                // Robot is resting; vision was closed on the way in.
                break;
        }
    }

    private void setState(AutoState newState) {
        currentState = newState;
        stateTimer.reset();
        if (newState == AutoState.DONE) closeVision();
    }

    private double normalizeRadians(double angle) {
        while (angle > Math.PI) angle -= 2 * Math.PI;
        while (angle < -Math.PI) angle += 2 * Math.PI;
        return angle;
    }

    private boolean intakeHasBall() {
        if (ballSensor != null) {
            return ballSensor.getDistance(DistanceUnit.CM) < BALL_IN_INTAKE_CM;
        }
        return ballLostTimer.seconds() > BALL_LOST_S;
    }

    /** Closes the camera stream, the camera and the model, once. */
    private void closeVision() {
        if (visionClosed) return;
        visionClosed = true;
        FtcDashboard dashboard = FtcDashboard.getInstance();
        if (dashboard != null) dashboard.stopCameraStream();
        if (portal != null) portal.close();
        if (yolo != null) yolo.close();  // after the portal, so no frame is still using the model
    }
}
