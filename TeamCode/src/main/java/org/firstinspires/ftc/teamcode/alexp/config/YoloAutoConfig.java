package org.firstinspires.ftc.teamcode.alexp.config;

import com.acmerobotics.dashboard.config.Config;

/**
 * Tunable numbers for {@code YoloBallAuto}. How to measure and tune them: TeamCode/YOLO_AUTO_STUDENT_GUIDE.md,
 * section 8. Numbers marked PLACEHOLDER are guesses: measure them on the real robot and field.
 *
 * <p><b>Units: centimeters (_CM), seconds (_S), degrees (_DEG), cm per second (_CM_S), pixels (_PX).</b>
 * The end of each name tells you the unit. (Inside, the code converts to the inches Pedro Pathing was tuned in.)
 *
 * <p>Coordinates, as used by this auto:
 * <ul>
 *   <li>(0, 0) is the robot's center where it starts.</li>
 *   <li>+X is the way the robot faces at the start.</li>
 *   <li>+Y is the robot's LEFT at the start, so the right side is minus Y.</li>
 *   <li>Heading 0 = facing +X. Positive heading = turned left (counter-clockwise).</li>
 * </ul>
 *
 * <p>Everything is public static so FTC Dashboard (http://192.168.43.1:8080/dash, Config tab) can change it live.
 */
@Config
public class YoloAutoConfig {

    // ---------------- Field (MEASURE THESE) ----------------
    /** Goal (bucket) position. PLACEHOLDER: "ahead and to the right" of the start. */
    public static double GOAL_X_CM = 150;
    public static double GOAL_Y_CM = -60;

    /** End of the search line, driven slowly while YOLO looks for a ball. */
    public static double SEARCH_END_X_CM = 90;
    public static double SEARCH_END_Y_CM = 0;

    /** Where to park after the shot, or when no ball was found. */
    public static double PARK_X_CM = 0;
    public static double PARK_Y_CM = 0;
    public static double PARK_HEADING_DEG = 0;

    // ---------------- Search ----------------
    /** Scan in place before the line: look straight, then this many degrees right, then left. */
    public static double SCAN_ANGLE_DEG = 35;
    /** How long to look at each scan direction once the robot is still. */
    public static double SCAN_DWELL_S = 0.5;
    /** Speed limit on the search line. Slower = sharper photos. */
    public static double SEARCH_SPEED_CM_S = 45;

    // ---------------- Robot and camera (MEASURE THESE) ----------------
    /** Camera lens distance ahead of the robot's center. Camera is centered and faces forward. PLACEHOLDER. */
    public static double CAMERA_FORWARD_CM = 18;
    /** Camera lens distance to the left of the robot's center (0 = centered). */
    public static double CAMERA_LEFT_CM = 0;
    /** Camera lens height above the floor. PLACEHOLDER. */
    public static double CAMERA_HEIGHT_CM = 20;
    /** C270 focal length in pixels at 640x480 (the SDK's built-in calibration). Adjust if distances are off by a ratio. */
    public static double CAMERA_FX_PX = 822;
    /** Camera frame size in pixels; must match the VisionPortal resolution. */
    public static int CAMERA_WIDTH_PX = 640;
    public static int CAMERA_HEIGHT_PX = 480;
    /** Front edge of the intake, ahead of the robot's center. PLACEHOLDER. */
    public static double INTAKE_FRONT_CM = 23;

    // ---------------- Ball detection ----------------
    /** Ball diameter. */
    public static double BALL_DIAMETER_CM = 7.5;
    /** Ignore YOLO boxes less sure than this (0 to 1). */
    public static double MIN_CONFIDENCE = 0.50;
    /** Ignore balls farther than this (distance estimates get poor far away). */
    public static double MAX_BALL_RANGE_CM = 240;
    /** Ignore boxes this close to the left/right edge of the picture: the ball is cut off, so its size is wrong. */
    public static double EDGE_MARGIN_PX = 4;
    /** A ball must be seen in this many photos in a row, at about the same spot, before we chase it. */
    public static int CONFIRM_FRAMES = 2;
    /** "About the same spot" for the confirmation above. */
    public static double CONFIRM_MATCH_CM = 20;
    /** While measuring, a detection farther than this from the current estimate is a different ball. */
    public static double TRACK_GATE_CM = 45;
    /** Photos to use (median) when the robot stops to measure the ball. */
    public static int MEASURE_FRAMES = 5;
    /** Give up measuring after this long; use what we have, or go back to searching if nothing. */
    public static double MEASURE_TIMEOUT_S = 1.2;

    // ---------------- Turning / settling ----------------
    /** Heading counts as reached within this many degrees. */
    public static double AIM_TOLERANCE_DEG = 3;
    /** The heading must stay reached this long before photos count (lets the robot stop wobbling). */
    public static double SETTLE_S = 0.15;
    /** Stop waiting for the heading after this long and continue anyway. */
    public static double AIM_TIMEOUT_S = 1.5;

    // ---------------- Pickup ----------------
    /** The robot's center never gets closer than this to the ball, except on the final pickup line. */
    public static double CLEARANCE_CM = 38;
    /** The approach spot is this far behind the ball, on the line from the goal through the ball. */
    public static double APPROACH_BACKOFF_CM = 50;
    /** The intake's front edge ends this far past the ball's center. */
    public static double PICKUP_OVERDRIVE_CM = 10;
    /** Speed limit on the pickup line. */
    public static double PICKUP_SPEED_CM_S = 38;
    /** Re-plan if the ball estimate at VERIFY moved more than this. */
    public static double REPLAN_TOLERANCE_CM = 8;
    /** At most this many re-plans, then pick up with the latest estimate. */
    public static int MAX_REPLANS = 2;
    public static double APPROACH_TIMEOUT_S = 5;
    public static double PICKUP_TIMEOUT_S = 3;
    /** After the pickup line, stand still this long so the ball goes through the shooter. */
    public static double SHOOT_WAIT_S = 1.5;

    // ---------------- Match ----------------
    /** After this many seconds, stop searching/chasing and park. Autonomous is 30 s. */
    public static double AUTO_TIME_LIMIT_S = 26;

    // ---------------- YOLO ----------------
    public static String MODEL = "yolo/balls26n_256x192_int8.tflite";
    /** Loaded if MODEL can't be (the PC emulator can't run LiteRT). */
    public static String BACKUP_MODEL = "yolo/balls26n_256x192.onnx";
    /** CPU threads for YOLO. 3 leaves one core for the OpMode and Pedro. */
    public static int YOLO_THREADS = 3;
    /** Send the camera with YOLO boxes to FTC Dashboard (only costs CPU while the page is open). */
    public static boolean STREAM_TO_DASHBOARD = true;
}
