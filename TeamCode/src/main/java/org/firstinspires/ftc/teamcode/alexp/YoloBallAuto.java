package org.firstinspires.ftc.teamcode.alexp;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.alexp.config.HardwareMapConfig;
import org.firstinspires.ftc.teamcode.alexp.subsystems.Intake;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "YOLO Ball Interrupt Auto")
public class YoloBallAuto extends OpMode {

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

    @Override
    public void init() {
        intakeMotor = hardwareMap.get(DcMotor.class, HardwareMapConfig.INTAKE_MOTOR_ID);
        intake = new Intake();
        intake.init(hardwareMap,telemetry);
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();

        // Build the initial straight search path
        searchLinePath = Paths.line(startPose, lineEndPose)
                .linear(startPose, lineEndPose);

        // Initialize your YOLO vision pipeline & intake hardware here
    }

    @Override
    public void start() {
        follower.follow(searchLinePath);
    }

    @Override
    public void loop() {
        follower.update();
        updateStateMachine();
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

                    Path chasePath = Paths.line(current, chaseEnd).constant(targetBallHeading);
                    follower.follow(chasePath);
                    runIntake(); // Turn on intake rollers

                    setState(AutoState.DRIVE_TO_BALL);
                }
                break;

            case DRIVE_TO_BALL:
                // Stop chasing as soon as the ball is acquired (or if path ends / times out)
                if (intakeHasBall() || !follower.isBusy() || stateElapsedMs() > 2500) {
                    stopIntake();

                    // Generate a return path dynamically from wherever the robot picked up the ball
                    Pose pickupPose = follower.pose();
                    Path returnPath = Paths.line(pickupPose, lineEndPose)
                            .linear(pickupPose, lineEndPose);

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
    private boolean yoloDetectsBall() { return false; }
    private double getYoloHorizontalAngleRadians() { return 0.0; }
    private boolean intakeHasBall() { return false; }
    private void runIntake() {intake.swallow();}
    private void stopIntake() {intake.stop();}
}
