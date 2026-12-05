package org.firstinspires.ftc.teamcode.alexp;

// All the CAPITAL_LETTER numbers in this file (GOAL_X_CM, SEARCH_SPEED_CM_S...) come from YoloAutoConfig.
import static org.firstinspires.ftc.teamcode.alexp.config.YoloAutoConfig.*;

import android.util.Size;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.api.Paths;
import com.pedropathing.config.Modifier;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.alexp.auto.BallLocalizer;
import org.firstinspires.ftc.teamcode.alexp.auto.PickupPlanner;
import org.firstinspires.ftc.teamcode.alexp.auto.PoseHistory;
import org.firstinspires.ftc.teamcode.alexp.auto.Units;
import org.firstinspires.ftc.teamcode.alexp.subsystems.Intake;
import org.firstinspires.ftc.teamcode.alexp.subsystems.Outtake;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.vision.yolo.Yolo26Processor;
import org.firstinspires.ftc.teamcode.vision.yolo.YoloDetection;
import org.firstinspires.ftc.vision.VisionPortal;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * YOLO + Pedro Pathing autonomous: find one ball, pick it up while facing the goal so the shooter scores it, park.
 *
 * <p><b>Students: read TeamCode/YOLO_AUTO_STUDENT_GUIDE.md first.</b> It explains every part of this file.
 *
 * <p>The intake and the shooter spin from PLAY. A ball that enters the intake fires forward right away, so the
 * robot must face the goal when it picks the ball up. {@link PickupPlanner} plans that.
 *
 * <h3>Units</h3>
 * We use <b>centimeters, seconds and degrees</b>: in YoloAutoConfig, in every comparison here, and in telemetry.
 * Pedro Pathing works in inches and radians (that's how it was tuned), so every {@link Pose} is in inches.
 * {@link Units} converts: {@code Units.pose(xCm, yCm, headingDeg)} makes a Pose, {@code distanceCm(a, b)} measures.
 *
 * <h3>How to read this file</h3>
 * <ol>
 *   <li><b>OpMode lifecycle:</b> the FTC SDK calls {@code init()} once, {@code init_loop()} again and again until
 *       PLAY, {@code start()} once, {@code loop()} about 100 times per second, and {@code stop()} at the end.</li>
 *   <li><b>State machine:</b> {@code updateStateMachine()} does one quick check for the current state, then
 *       returns. The {@code startSomething()} methods give Pedro its next job and switch the state.</li>
 *   <li><b>Vision:</b> reading YOLO, confirming a ball, measuring it while the robot stands still.</li>
 *   <li><b>Helpers and telemetry.</b></li>
 * </ol>
 *
 * <pre>
 * SCAN -> SEARCH_LINE -> AIM -> APPROACH -> VERIFY -> PICKUP -> SHOOT_WAIT -> PARK -> DONE
 * </pre>
 *
 * <p>Needs "Webcam 1" in the robot configuration. During INIT the robot doesn't move: the telemetry shows where it
 * thinks the ball is, and X on gamepad 1 saves a camera photo for training.
 */
@Autonomous(name = "YOLO Ball Auto", group = "Autonomous")
public class YoloBallAuto extends OpMode {

    /** The steps of the autonomous. The robot is always in exactly one of them. */
    public enum State {
        /** Stay at the start and look straight, right, then left. */
        SCAN,
        /** Drive the search line slowly while YOLO watches. */
        SEARCH_LINE,
        /** Stop, turn to face the ball, measure it from several still photos. */
        AIM,
        /** Drive to the spot behind the ball on the goal line, facing the ball. */
        APPROACH,
        /** Stop at the approach spot, measure again, re-plan if the ball isn't where we thought. */
        VERIFY,
        /** Drive through the ball, facing the goal. The ball is shot on the way. */
        PICKUP,
        /** Stand still while the ball goes through the shooter. */
        SHOOT_WAIT,
        /** Intake and shooter off, drive to the park spot. */
        PARK,
        /** Finished. */
        DONE
    }

    /** What {@link #lockOn} answers: still working, finished measuring, or the ball is gone. */
    private enum LockOn { WAITING, MEASURED, LOST }

    private static final Pose START = Units.pose(0, 0, 0);  // the robot starts at (0, 0) facing heading 0
    private static final int SCAN_STEPS = 3;                // straight, right, left
    private static final int MAX_LOST = 3;                  // lose the ball this many times -> give up and park
    private static final double ALREADY_THERE_CM = 2.5;     // closer than this counts as "already there"

    // ---- Hardware ----
    private Follower follower;     // Pedro Pathing: knows where the robot is and drives it
    private Intake intake;
    private Outtake outtake;       // the shooter
    private Yolo26Processor yolo;  // finds the balls in each camera picture
    private VisionPortal portal;   // the FTC SDK's camera system; gives the pictures to YOLO

    // ---- State machine ----
    private State state = State.SCAN;
    private long stateStartNanos;  // when the current state started (System.nanoTime(), in nanoseconds)
    private long autoStartNanos;   // when PLAY was pressed
    private String lastEvent = ""; // the last important thing that happened, shown in telemetry

    // ---- Vision: the newest YOLO answer, and where the robot was when its photo was taken ----
    private final PoseHistory poseHistory = new PoseHistory(128);
    private long lastFrameNanos = 0;    // the camera's timestamp of the newest photo
    private long frameTakenNanos = 0;   // when it was taken, on System.nanoTime() (estimated if the clocks differ)
    private boolean newFrame = false;   // true during the one loop where a new YOLO answer arrived
    private List<YoloDetection> detections = Collections.emptyList();
    private Pose robotAtFrame = START;  // where the robot was when the newest photo was taken
    private boolean poseAtFrameMatched = false;

    // ---- Search ----
    private int scanIndex = 0;                  // 0 = straight, 1 = right, 2 = left
    private Pose scanCenter = START;            // where the robot stands while scanning
    private State searchStateBeforeAim = State.SCAN;
    private Pose candidate = null;              // a ball seen while searching, not confirmed yet
    private int candidateFrames = 0;            // how many photos in a row have shown it
    private int lostCount = 0;

    // ---- Lock-on: wait until the robot is still on a heading, then collect photos ----
    private long onHeadingSinceNanos = 0;       // when the heading became right (0 = not right now)
    private long settledAtNanos = 0;            // when the robot counted as still (0 = not yet)
    private final List<Pose> samples = new ArrayList<>();  // ball positions from the still photos

    // ---- Target ----
    private Pose ballEstimate = null;           // our best guess of where the ball is on the field
    private double aimHeading = 0;              // the heading that faces the ball (radians, for Pedro)
    private PickupPlanner plan = null;          // the approach spot and the paths
    private int replans = 0;

    // =====================================================================================================
    // 1. OpMode lifecycle
    // =====================================================================================================

    /** Runs once when INIT is pressed. */
    @Override
    public void init() {
        // Telemetry goes to the Driver Station AND to FTC Dashboard (http://192.168.43.1:8080/dash).
        FtcDashboard dashboard = FtcDashboard.getInstance();
        if (dashboard != null) {
            telemetry = new MultipleTelemetry(telemetry, dashboard.getTelemetry());
        }

        follower = Constants.create(hardwareMap);
        follower.setPose(START);  // "the robot is at (0, 0), facing heading 0"
        follower.update();

        intake = new Intake();
        intake.init(hardwareMap, telemetry);
        outtake = new Outtake();
        outtake.init(hardwareMap, telemetry);

        // build() loads the model now, so a problem (missing file, bad model) shows at INIT and not mid-match.
        yolo = new Yolo26Processor.Builder()
                .setModel(MODEL)
                .setBackupModel(BACKUP_MODEL)
                .setMinConfidence((float) MIN_CONFIDENCE)
                .setNumThreads(YOLO_THREADS)
                .build();
        portal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .setCameraResolution(new Size(CAMERA_WIDTH_PX, CAMERA_HEIGHT_PX))
                .addProcessor(yolo)
                .enableLiveView(false)  // frees CPU for YOLO; watch with FTC Dashboard or the DS camera stream
                .build();
        if (STREAM_TO_DASHBOARD && dashboard != null) {
            dashboard.startCameraStream(portal, 10);
        }
    }

    /** Runs again and again after INIT, until PLAY. The robot doesn't move here: we only show what YOLO sees. */
    @Override
    public void init_loop() {
        if (gamepad1.xWasPressed()) {
            yolo.saveNextFrame();  // saves the next picture to /sdcard/FIRST/yolo-photos, for training
        }

        readYolo(START);
        YoloDetection ball = BallLocalizer.closestUsable(detections);

        telemetry.addLine("INIT: point the camera at a ball. The robot won't move. X = save a photo.");
        if (ball == null) {
            telemetry.addData("Ball", "none usable (%d boxes)", detections.size());
        } else {
            Pose fromRobot = BallLocalizer.robotRelative(ball);
            telemetry.addData("Ball (robot)", "%.1f cm ahead, %s  (%.0f%% sure)",
                    Units.inchesToCm(fromRobot.x()), leftOrRight(fromRobot.y()), ball.confidence * 100);
            telemetry.addData("Ball distance", "%.1f cm along the floor, angle %+.1f deg (+ = right)",
                    BallLocalizer.groundDistanceCm(ball), ball.horizontalAngleDeg);
        }
        telemetry.addData("Photos saved", "%d  (press X on gamepad 1)", yolo.getSavedPhotoCount());
        addYoloTelemetry();
        telemetry.update();
    }

    /** Runs once when PLAY is pressed. */
    @Override
    public void start() {
        autoStartNanos = System.nanoTime();
        startMotors();  // intake and shooter spin from the very beginning
        scanCenter = START;
        scanIndex = 0;
        startScanStep();
    }

    /** Runs about 100 times per second after PLAY. Every call must be quick: no sleep(), no long loops. */
    @Override
    public void loop() {
        follower.update();                           // 1. Pedro: read the odometry, drive the motors
        Pose pose = follower.pose();                 //    where the robot is now
        poseHistory.add(System.nanoTime(), pose);    // 2. remember it, to match it with photos later
        readYolo(pose);                              // 3. a new YOLO answer?
        checkTimeLimit();                            // 4. almost out of time?
        updateStateMachine(pose);                    // 5. do the current step
        addTelemetry(pose);                          // 6. show what's happening
        telemetry.update();
    }

    /** Runs once at the end. */
    @Override
    public void stop() {
        if (portal != null) portal.close();  // stop the camera first...
        if (yolo != null) yolo.close();      // ...then free YOLO's memory
    }

    // =====================================================================================================
    // 2. State machine
    // =====================================================================================================

    /** One quick check for the current state. If its job is done, start the next state. */
    private void updateStateMachine(Pose pose) {
        switch (state) {
            case SCAN:
                if (ballConfirmed()) {
                    startAim(pose);
                } else if (settled(scanHeading()) && secondsSince(settledAtNanos) > SCAN_DWELL_S) {
                    // Looked long enough in this direction: next direction, or the search line after the last one.
                    scanIndex++;
                    if (scanIndex < SCAN_STEPS) {
                        startScanStep();
                    } else {
                        startSearchLine();
                    }
                }
                break;

            case SEARCH_LINE:
                if (ballConfirmed()) {              // saw the same ball in 2 photos?
                    startAim(pose);                 //   yes: stop and face it
                } else if (!follower.isBusy()) {    // reached the end of the search line?
                    lastEvent = "No ball found on the search line";
                    startPark();                    //   yes: give up and park
                }
                break;                              // otherwise: keep driving, check again next loop

            case AIM:
                LockOn aimResult = lockOn(aimHeading);
                if (aimResult == LockOn.MEASURED) {
                    ballEstimate = median(samples);
                    replans = 0;
                    startApproach();
                } else if (aimResult == LockOn.LOST) {
                    lastEvent = "Lost the ball while aiming";
                    resumeSearch();
                }
                break;

            case APPROACH:
                if (!follower.isBusy() || stateSeconds() > APPROACH_TIMEOUT_S) {
                    startVerify();
                }
                break;

            case VERIFY:
                LockOn verifyResult = lockOn(plan.shotHeading);
                if (verifyResult == LockOn.MEASURED) {
                    // The best view we get: standing still, facing the ball from close. Plan again from it.
                    ballEstimate = median(samples);
                    plan = new PickupPlanner(ballEstimate, goal());
                    boolean farFromNewApproach = distanceCm(pose, plan.approach) > REPLAN_TOLERANCE_CM;
                    if (farFromNewApproach && replans < MAX_REPLANS) {
                        replans++;
                        lastEvent = "Ball moved: re-plan " + replans;
                        startApproach();
                    } else {
                        startPickup();
                    }
                } else if (verifyResult == LockOn.LOST) {
                    lastEvent = "Ball not seen at VERIFY: picking up at the last estimate";
                    startPickup();
                }
                break;

            case PICKUP:
                if (!follower.isBusy() || stateSeconds() > PICKUP_TIMEOUT_S) {
                    startShootWait();
                }
                break;

            case SHOOT_WAIT:
                if (stateSeconds() > SHOOT_WAIT_S) {
                    startPark();
                }
                break;

            case PARK:
                if (!follower.isBusy()) {
                    finish();
                }
                break;

            case DONE:
                break;
        }
    }

    /** Switches to a new state and resets the timers that belong to a state. */
    private void setState(State newState) {
        state = newState;
        stateStartNanos = System.nanoTime();
        onHeadingSinceNanos = 0;
        settledAtNanos = 0;
        samples.clear();
    }

    // ---- The startSomething() methods: give Pedro its next job, then switch the state ----

    /** Turn in place to the current scan direction, and look. */
    private void startScanStep() {
        follower.hold(new Pose(scanCenter.x(), scanCenter.y(), scanHeading()));
        resetCandidate();
        setState(State.SCAN);
    }

    /** Drive slowly to the end of the search line, facing forward. */
    private void startSearchLine() {
        Pose here = follower.pose();
        Pose searchEnd = Units.pose(SEARCH_END_X_CM, SEARCH_END_Y_CM, 0);
        if (distanceCm(here, searchEnd) < ALREADY_THERE_CM) {
            lastEvent = "No ball found";
            startPark();
            return;
        }
        follower.follow(Paths.line(here, searchEnd).constant(START.heading()).with(speedLimit(SEARCH_SPEED_CM_S)));
        resetCandidate();
        setState(State.SEARCH_LINE);
    }

    /** Stop where we are and turn to face the ball. */
    private void startAim(Pose here) {
        searchStateBeforeAim = state;  // so we know where to go back to if we lose the ball
        ballEstimate = candidate;
        aimHeading = Math.atan2(ballEstimate.y() - here.y(), ballEstimate.x() - here.x());
        follower.hold(new Pose(here.x(), here.y(), aimHeading));
        setState(State.AIM);
    }

    /** Plan the pickup, then drive to the approach spot behind the ball. */
    private void startApproach() {
        plan = new PickupPlanner(ballEstimate, goal());
        Pose here = follower.pose();
        if (plan.atApproach(here)) {  // already there
            startVerify();
            return;
        }
        follower.follow(plan.approachPath(here));
        setState(State.APPROACH);
    }

    /** Stand at the approach spot. Its heading is the shot heading: facing the ball, with the goal behind it. */
    private void startVerify() {
        follower.hold(plan.approach);
        setState(State.VERIFY);
    }

    /** Drive slowly through the ball, facing the goal. */
    private void startPickup() {
        Pose here = follower.pose();
        if (distanceCm(here, plan.pickupEnd) < ALREADY_THERE_CM) {
            startShootWait();
            return;
        }
        follower.follow(plan.pickupPath(here, speedLimit(PICKUP_SPEED_CM_S)));
        setState(State.PICKUP);
    }

    /** Stand still, facing the goal, while the ball goes through the shooter. */
    private void startShootWait() {
        follower.hold(follower.pose().withHeading(plan.shotHeading));
        setState(State.SHOOT_WAIT);
    }

    /** Motors off, then drive to the park spot. */
    private void startPark() {
        stopMotors();  // so the intake can't grab another ball and fire it in a random direction on the way
        Pose here = follower.pose();
        Pose park = Units.pose(PARK_X_CM, PARK_Y_CM, PARK_HEADING_DEG);
        if (distanceCm(here, park) < ALREADY_THERE_CM) {
            follower.hold(park);
            finish();
            return;
        }
        follower.follow(Paths.line(here, park).linear(here, park));
        setState(State.PARK);
    }

    private void finish() {
        stopMotors();
        setState(State.DONE);
    }

    /** The ball was lost while aiming: go back to searching where we were. */
    private void resumeSearch() {
        lostCount++;
        if (lostCount > MAX_LOST) {
            lastEvent = "Lost the ball too many times: parking";
            startPark();
            return;
        }
        if (searchStateBeforeAim == State.SCAN) {
            scanCenter = new Pose(follower.pose().x(), follower.pose().y(), START.heading());
            scanIndex++;  // skip the direction that gave the false alarm
            if (scanIndex < SCAN_STEPS) {
                startScanStep();
                return;
            }
        }
        startSearchLine();
    }

    /** Out of time: stop searching or chasing and park. A pickup that already started may finish. */
    private void checkTimeLimit() {
        boolean searchingOrChasing = state == State.SCAN || state == State.SEARCH_LINE || state == State.AIM
                || state == State.APPROACH || state == State.VERIFY;
        if (searchingOrChasing && secondsSince(autoStartNanos) > AUTO_TIME_LIMIT_S) {
            lastEvent = "Time limit: parking";
            startPark();
        }
    }

    // =====================================================================================================
    // 3. Vision
    // =====================================================================================================

    /** Gets YOLO's newest answer, and finds where the robot was when that photo was taken. */
    private void readYolo(Pose currentPose) {
        Yolo26Processor.Result result = yolo.getLatestResult();
        newFrame = result.frameTimeNanos != 0 && result.frameTimeNanos != lastFrameNanos;
        if (!newFrame) {
            return;  // same answer as last loop: nothing new to do
        }
        lastFrameNanos = result.frameTimeNanos;
        detections = result.detections;

        // The photo is ~0.1 s old. Where was the robot when it was taken?
        Pose matched = poseHistory.at(result.frameTimeNanos);
        if (matched != null) {
            poseAtFrameMatched = true;
            robotAtFrame = matched;
            frameTakenNanos = result.frameTimeNanos;
        } else {
            // No match (the camera clock may be different): use the pose now, and guess the photo time as
            // "now minus the time YOLO needed" (totalMs() is in milliseconds; 1 ms = 1,000,000 ns).
            poseAtFrameMatched = false;
            robotAtFrame = currentPose;
            frameTakenNanos = System.nanoTime() - (long) (result.totalMs() * 1e6);
        }
    }

    /** While searching: true once the same ball is seen in CONFIRM_FRAMES photos in a row. */
    private boolean ballConfirmed() {
        if (!newFrame) {
            return false;
        }
        YoloDetection ball = BallLocalizer.closestUsable(detections);
        if (ball == null) {
            resetCandidate();  // no ball in this photo: start counting again
            return false;
        }
        Pose spot = BallLocalizer.fieldPosition(ball, robotAtFrame);
        boolean sameBall = candidate != null && distanceCm(spot, candidate) < CONFIRM_MATCH_CM;
        if (sameBall) {
            candidateFrames++;
        } else {
            candidateFrames = 1;  // a new ball (or the first one): count from 1
        }
        candidate = spot;
        return candidateFrames >= CONFIRM_FRAMES;
    }

    private void resetCandidate() {
        candidate = null;
        candidateFrames = 0;
    }

    /**
     * Wait until the robot is still on {@code targetHeading}, then collect the ball's position from new photos
     * taken after it stopped. MEASURED after MEASURE_FRAMES photos (or at the timeout with at least one),
     * LOST if the timeout comes with none.
     */
    private LockOn lockOn(double targetHeading) {
        if (!settled(targetHeading)) {
            return LockOn.WAITING;
        }
        boolean photoTakenWhileStill = newFrame && frameTakenNanos > settledAtNanos;
        if (photoTakenWhileStill) {
            Pose spot = nearestBallTo(ballEstimate);
            if (spot != null) {
                samples.add(spot);
            }
        }
        if (samples.size() >= MEASURE_FRAMES) {
            return LockOn.MEASURED;
        }
        if (secondsSince(settledAtNanos) > MEASURE_TIMEOUT_S) {
            if (samples.isEmpty()) {
                return LockOn.LOST;
            }
            return LockOn.MEASURED;  // fewer photos than we wanted, but good enough
        }
        return LockOn.WAITING;
    }

    /** The field position of the ball closest to {@code expected}, if it's within TRACK_GATE_CM. Else null. */
    private Pose nearestBallTo(Pose expected) {
        Pose best = null;
        double bestDistanceCm = TRACK_GATE_CM;
        for (YoloDetection d : detections) {
            if (!BallLocalizer.isUsable(d)) {
                continue;
            }
            Pose spot = BallLocalizer.fieldPosition(d, robotAtFrame);
            double distance = distanceCm(spot, expected);
            if (distance < bestDistanceCm) {
                bestDistanceCm = distance;
                best = spot;
            }
        }
        return best;
    }

    /** True once the heading has stayed within AIM_TOLERANCE_DEG for SETTLE_S (or AIM_TIMEOUT_S passed). */
    private boolean settled(double targetHeading) {
        if (settledAtNanos != 0) {
            return true;  // already settled in this state
        }
        long now = System.nanoTime();
        double errorDeg = Math.abs(Math.toDegrees(PickupPlanner.wrapAngle(targetHeading - follower.pose().heading())));
        boolean onHeading = errorDeg <= AIM_TOLERANCE_DEG;

        if (!onHeading) {
            onHeadingSinceNanos = 0;          // not there (or wobbled away): reset
        } else if (onHeadingSinceNanos == 0) {
            onHeadingSinceNanos = now;        // just got there: start the clock
        }

        boolean steady = onHeadingSinceNanos != 0 && secondsSince(onHeadingSinceNanos) >= SETTLE_S;
        if (steady || stateSeconds() > AIM_TIMEOUT_S) {
            settledAtNanos = now;
            return true;
        }
        return false;
    }

    // =====================================================================================================
    // 4. Helpers
    // =====================================================================================================

    /** Scan directions: straight, right, left. In Pedro, turning right is a NEGATIVE heading. */
    private double scanHeading() {
        double[] offsetsDeg = {0, -SCAN_ANGLE_DEG, SCAN_ANGLE_DEG};
        int index = Math.min(scanIndex, offsetsDeg.length - 1);
        return scanCenter.heading() + Math.toRadians(offsetsDeg[index]);
    }

    private static Pose goal() {
        return Units.point(GOAL_X_CM, GOAL_Y_CM);
    }

    /** Distance between two Pedro Poses, in cm. */
    private static double distanceCm(Pose a, Pose b) {
        return Units.inchesToCm(a.distance(b));
    }

    /** A Pedro path modifier: no faster than this many cm per second while that path runs. */
    private static Modifier speedLimit(double cmPerSecond) {
        double inchesPerSecond = Units.cmToInches(cmPerSecond);  // Pedro's speeds are in inches per second
        return Constants.foresightConfig.maxPathSpeed.at(inchesPerSecond);
    }

    /** Intake and shooter on. swallow() and spit() are toggles, so only call them for what is off. */
    private void startMotors() {
        if (intake.intakeState != Intake.IntakeState.COLLECTING) {
            intake.swallow();
        }
        if (outtake.outtakeState != Outtake.OuttakeState.SHOOTING) {
            outtake.spit();
        }
    }

    private void stopMotors() {
        intake.stop();
        outtake.stop();
    }

    /**
     * The middle position: x and y are sorted separately, and the middle value of each is used.
     * One bad photo can't pull it away, unlike the average.
     */
    private static Pose median(List<Pose> points) {
        List<Double> xs = new ArrayList<>();
        List<Double> ys = new ArrayList<>();
        for (Pose p : points) {
            xs.add(p.x());
            ys.add(p.y());
        }
        Collections.sort(xs);
        Collections.sort(ys);
        int middle = points.size() / 2;
        if (points.size() % 2 == 1) {
            return new Pose(xs.get(middle), ys.get(middle));
        }
        // An even count has two middle values: use their average.
        return new Pose((xs.get(middle - 1) + xs.get(middle)) / 2, (ys.get(middle - 1) + ys.get(middle)) / 2);
    }

    /** Seconds since the current state started. */
    private double stateSeconds() {
        return secondsSince(stateStartNanos);
    }

    /** Seconds since a System.nanoTime() moment (1 second = 1,000,000,000 nanoseconds). */
    private static double secondsSince(long nanos) {
        return (System.nanoTime() - nanos) / 1e9;
    }

    /** "17.6 cm LEFT" or "17.6 cm RIGHT", from a Pedro Y value in inches (Pedro: + = left). */
    private static String leftOrRight(double yInches) {
        double yCm = Units.inchesToCm(yInches);
        if (yCm >= 0) {
            return String.format(Locale.US, "%.1f cm LEFT", yCm);
        }
        return String.format(Locale.US, "%.1f cm RIGHT", -yCm);
    }

    // =====================================================================================================
    // Telemetry (everything shown in cm, seconds and degrees)
    // =====================================================================================================

    private void addTelemetry(Pose pose) {
        telemetry.addData("State", "%s  (%.1f s, auto %.1f s)", state, stateSeconds(), secondsSince(autoStartNanos));
        if (!lastEvent.isEmpty()) {
            telemetry.addData("Event", lastEvent);
        }
        telemetry.addData("Robot", format(pose, true));
        if (ballEstimate != null) {
            telemetry.addData("Ball (field)", format(ballEstimate, false));
        }
        if (plan != null) {
            telemetry.addData("Shot heading", "%.0f deg, from %.0f cm",
                    Math.toDegrees(plan.shotHeading), plan.shotDistanceCm());
            telemetry.addData("Approach", format(plan.approach, true));
        }
        if (state == State.AIM || state == State.VERIFY) {
            telemetry.addData("Samples", "%d / %d", samples.size(), MEASURE_FRAMES);
        }
        addYoloTelemetry();
    }

    private void addYoloTelemetry() {
        double ageSeconds = -1;
        if (lastFrameNanos != 0) {
            ageSeconds = secondsSince(lastFrameNanos);
        }
        telemetry.addData("YOLO", "%.1f FPS, %d boxes, frame age %.2f s", yolo.getProcessingFps(),
                detections.size(), ageSeconds);
        if (poseAtFrameMatched) {
            telemetry.addData("Pose @ frame", "matched (latency-compensated)");
        } else {
            telemetry.addData("Pose @ frame", "current");
        }
        telemetry.addData("Model", "%s (%s)", yolo.getModelPath(), yolo.getEngineName());
        if (yolo.getLastError() != null) {
            telemetry.addData("YOLO error", yolo.getLastError());
        }
    }

    /** A Pedro Pose as text in cm and degrees: "x 30.5 cm  y -8.9 cm  h 45 deg". Heading from -180 to 180. */
    private static String format(Pose p, boolean withHeading) {
        double xCm = Units.inchesToCm(p.x());
        double yCm = Units.inchesToCm(p.y());
        if (!withHeading) {
            return String.format(Locale.US, "x %.1f cm  y %.1f cm", xCm, yCm);
        }
        return String.format(Locale.US, "x %.1f cm  y %.1f cm  h %.0f deg", xCm, yCm, Units.headingDeg(p));
    }
}
