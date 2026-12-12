package org.firstinspires.ftc.teamcode.alexp;

import android.util.Size;

import com.acmerobotics.dashboard.FtcDashboard;
import com.pedropathing.api.Paths;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.alexp.config.HardwareMapConfig;
import org.firstinspires.ftc.teamcode.alexp.subsystems.Intake;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.vision.yolo.Yolo26Processor;
import org.firstinspires.ftc.teamcode.vision.yolo.YoloDetection;
import org.firstinspires.ftc.vision.VisionPortal;

@Autonomous(name = "YOLO Ball Interrupt Auto")
public class YoloBallAuto extends LinearOpMode {

    public enum AutoState {
        SEARCH_LINE,
        TURN_TO_BALL,
        DRIVE_TO_BALL,
        RETURN_TO_END,
        DONE
    }

    private Intake intake;
    private DcMotor intakeMotor;
    private Follower follower;
    private AutoState currentState = AutoState.SEARCH_LINE;

    private final Pose startPose = new Pose(0, 0, Math.toRadians(0));
    private final Pose lineEndPose = new Pose(36, 0, Math.toRadians(0));

    private Path searchLinePath;
    private double targetBallHeading = 0;
    private long stateStartTime = 0;
    Yolo26Processor yolo = null;
    VisionPortal portal = null;

    @Override
    public void runOpMode() throws InterruptedException {
        intakeMotor = hardwareMap.get(DcMotor.class, HardwareMapConfig.INTAKE_MOTOR_ID);
        intake = new Intake();
        intake.init(hardwareMap,telemetry);
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();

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

        waitForStart();
        sleep(500);
        follower.follow(searchLinePath);

        while (opModeIsActive()) {
            follower.update();
            updateStateMachine();
            sleep(50);
        }
    }

    private void updateStateMachine() {
        switch (currentState) {
            case SEARCH_LINE:
                // 1. Check YOLO continuously while moving
                if (yoloDetectsBall()) {
                    Pose currentPose = follower.pose();

                    // Convert camera horizontal offset (yaw) into a field-centric heading
                    // Positive camera yaw = left (counter-clockwise) in Pedro Pathing
                    double angleToBallRad = getYoloHorizontalAngleRadians();
                    targetBallHeading = normalizeRadians(currentPose.heading() + angleToBallRad);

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
                // Wait until the robot finishes rotating toward the ball
                double headingError = Math.abs(normalizeRadians(targetBallHeading - follower.pose().heading()));
                if (headingError < Math.toRadians(2.5)) {
                    // Build a straight path forward along the ball's heading (e.g., 36 inches max)
                    Pose current = follower.pose();
                    double maxChaseDistance = 30.0;
                    Pose chaseEnd = new Pose(
                            current.x() + maxChaseDistance * Math.cos(targetBallHeading),
                            current.y() + maxChaseDistance * Math.sin(targetBallHeading),
                            targetBallHeading
                    );

                    Path chasePath = Paths.line(current, chaseEnd).constant(targetBallHeading).with(Constants.foresightConfig.maxPathSpeed.at(0.2));
                    follower.follow(chasePath);
                    runIntake();

                    setState(AutoState.DRIVE_TO_BALL);
                }
                break;

            case DRIVE_TO_BALL:
                if (intakeHasBall() || !follower.isBusy() || stateElapsedMs() > 2500) {
                    stopIntake();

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
                }
                break;

            case DONE:
                // Robot is resting at lineEndPose
                portal.close();
                yolo.close();
                break;
        }
    }

    private void setState(AutoState newState) {
        currentState = newState;
        stateStartTime = System.currentTimeMillis();
    }

    private long stateElapsedMs() {
        return System.currentTimeMillis() - stateStartTime;
    }

    private double normalizeRadians(double angle) {
        while (angle > Math.PI) angle -= 2 * Math.PI;
        while (angle < -Math.PI) angle += 2 * Math.PI;
        return angle;
    }

    // --- Replace these stubs with your YOLO and hardware methods ---
    private boolean yoloDetectsBall() {
        return (!yolo.getDetections().isEmpty());
    }
    private double getYoloHorizontalAngleRadians() {
        YoloDetection mostConfidentDetection = yolo.getDetections().get(0);
        return mostConfidentDetection.horizontalAngleDeg;
    }
    private boolean intakeHasBall() {
        return (yolo.getDetections().isEmpty());
    }
    private void runIntake() {intake.swallow();}
    private void stopIntake() {intake.stop();}
}
