package org.firstinspires.ftc.teamcode.alexp.auto;

import static org.firstinspires.ftc.teamcode.alexp.config.YoloAutoConfig.BALL_DIAMETER_IN;
import static org.firstinspires.ftc.teamcode.alexp.config.YoloAutoConfig.CAMERA_FORWARD_IN;
import static org.firstinspires.ftc.teamcode.alexp.config.YoloAutoConfig.CAMERA_FX_PX;
import static org.firstinspires.ftc.teamcode.alexp.config.YoloAutoConfig.CAMERA_HEIGHT_IN;
import static org.firstinspires.ftc.teamcode.alexp.config.YoloAutoConfig.CAMERA_LEFT_IN;
import static org.firstinspires.ftc.teamcode.alexp.config.YoloAutoConfig.CAMERA_WIDTH_PX;
import static org.firstinspires.ftc.teamcode.alexp.config.YoloAutoConfig.EDGE_MARGIN_PX;
import static org.firstinspires.ftc.teamcode.alexp.config.YoloAutoConfig.MAX_BALL_RANGE_IN;
import static org.firstinspires.ftc.teamcode.alexp.config.YoloAutoConfig.MIN_CONFIDENCE;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.vision.yolo.YoloDetection;

import java.util.List;

/**
 * Turns a YOLO box in the picture into a spot on the field. Student guide: section 4.
 *
 * <p>Example (camera 7 in ahead of the robot's center, 8 in high, ball 2.95 in):
 * <ol>
 *   <li>A box 60 px wide: 2.95 x 822 / 60 = 40.5 in from the lens to the ball ({@link #slantDistance}).</li>
 *   <li>Along the floor: square root of (40.5 squared - 6.5 squared) = 39.9 in ({@link #groundDistance}).</li>
 *   <li>YOLO says +10 deg (right). Pedro counts left as +, so the direction is -10 deg.</li>
 *   <li>From the robot's center: 7 + 39.9 cos(-10) = 46.3 in ahead, 39.9 sin(-10) = -6.9 in left, so 6.9 in
 *       right ({@link #robotRelative}).</li>
 *   <li>On the field: rotate by the robot's heading and add the robot's position ({@link #toField}).</li>
 * </ol>
 *
 * <p>The camera is on the robot's center line, facing forward ({@code CAMERA_LEFT_IN} handles a side offset).
 * Ball positions come back as {@link Pose}s whose heading is not used (0).
 */
public final class BallLocalizer {

    private BallLocalizer() {}

    /** True if this box can give a trustworthy position. */
    public static boolean isUsable(YoloDetection d) {
        if (d.confidence < MIN_CONFIDENCE) return false;
        // Cut off by the left/right edge of the picture: the box is narrower than the ball, so the distance is wrong.
        if (d.left < EDGE_MARGIN_PX || d.right > CAMERA_WIDTH_PX - EDGE_MARGIN_PX) return false;
        double ground = groundDistance(d);
        return ground > 0 && ground <= MAX_BALL_RANGE_IN;
    }

    /** The closest usable ball (biggest box), or null if there is none. */
    public static YoloDetection closestUsable(List<YoloDetection> detections) {
        YoloDetection best = null;
        for (YoloDetection d : detections) {
            if (!isUsable(d)) continue;
            if (best == null || sizePx(d) > sizePx(best)) best = d;
        }
        return best;
    }

    /**
     * Straight-line distance from the camera lens to the ball's center, from the ball's size in the picture:
     * distance = real diameter x focal length / diameter in pixels. Returns -1 for an empty box.
     */
    public static double slantDistance(YoloDetection d) {
        double size = sizePx(d);
        if (size < 1) return -1;
        return BALL_DIAMETER_IN * CAMERA_FX_PX / size;
    }

    /** Distance along the floor from the camera lens to the ball (removes the camera height). 0 if impossible. */
    public static double groundDistance(YoloDetection d) {
        double slant = slantDistance(d);
        double drop = CAMERA_HEIGHT_IN - BALL_DIAMETER_IN / 2;  // lens height above the ball's center
        if (slant <= Math.abs(drop)) return 0;
        return Math.sqrt(slant * slant - drop * drop);
    }

    /** Ball position relative to the robot's center: x = inches forward, y = inches to the LEFT. */
    public static Pose robotRelative(YoloDetection d) {
        double ground = groundDistance(d);
        // YOLO angles are + = right. Pedro angles are + = left (counter-clockwise). So flip the sign.
        double bearing = -Math.toRadians(d.horizontalAngleDeg);
        return new Pose(
                CAMERA_FORWARD_IN + ground * Math.cos(bearing),
                CAMERA_LEFT_IN + ground * Math.sin(bearing));
    }

    /**
     * A robot-relative point moved onto the field, given where the robot was when the photo was taken.
     * If the robot faces heading 0, "ahead" is +X and "left" is +Y, so we just add. If it is turned, the
     * ahead/left arrow is turned by the same angle first (a rotation, with cos and sin).
     */
    public static Pose toField(Pose robotRelative, Pose robotPose) {
        double ahead = robotRelative.x();
        double left = robotRelative.y();
        double cos = Math.cos(robotPose.heading());
        double sin = Math.sin(robotPose.heading());
        double fieldX = robotPose.x() + ahead * cos - left * sin;
        double fieldY = robotPose.y() + ahead * sin + left * cos;
        return new Pose(fieldX, fieldY);
    }

    /** Shortcut: detection + robot pose at the photo's time -> ball position on the field. */
    public static Pose fieldPosition(YoloDetection d, Pose robotPoseAtFrame) {
        return toField(robotRelative(d), robotPoseAtFrame);
    }

    /** The ball's size in pixels. The larger side, so a ball cut off at the top or bottom still measures right. */
    private static double sizePx(YoloDetection d) {
        return Math.max(d.width(), d.height());
    }
}
