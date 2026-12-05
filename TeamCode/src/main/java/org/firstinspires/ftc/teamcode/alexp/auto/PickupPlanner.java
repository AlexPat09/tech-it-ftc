package org.firstinspires.ftc.teamcode.alexp.auto;

import static org.firstinspires.ftc.teamcode.alexp.config.YoloAutoConfig.APPROACH_BACKOFF_CM;
import static org.firstinspires.ftc.teamcode.alexp.config.YoloAutoConfig.CLEARANCE_CM;
import static org.firstinspires.ftc.teamcode.alexp.config.YoloAutoConfig.INTAKE_FRONT_CM;
import static org.firstinspires.ftc.teamcode.alexp.config.YoloAutoConfig.PICKUP_OVERDRIVE_CM;

import com.pedropathing.api.Paths;
import com.pedropathing.config.Modifier;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import java.util.ArrayList;
import java.util.List;

/**
 * Plans how to pick up a ball so that it is shot into the goal. Student guide: section 5.
 *
 * <p>The intake and shooter are always running, and the ball fires forward the moment it is picked up. So the robot
 * must face the goal when it touches the ball. It comes from behind the ball:
 * <pre>
 *     approach ●──── pickup line ────► ● ball ─ ─ ─ ─ ─ ─ ─► ◆ goal
 * </pre>
 * <ol>
 *   <li>Drive to the approach spot, behind the ball on the goal line, facing the ball. If the straight way there
 *       passes too close to the ball (which would shoot it the wrong way), go around it.</li>
 *   <li>Drive straight through the ball, facing the goal.</li>
 * </ol>
 *
 * <p>Example: ball at (75, 12) cm, goal at (150, -60) cm gives shot heading -44 deg, approach (38.9, 46.6) cm,
 * pickup end (65.6, 21.0) cm.
 *
 * <p>Units: all Poses here are Pedro Poses (inches, radians), like everything Pedro uses. The distances from
 * {@code YoloAutoConfig} are in cm and are converted once, at the top of the constructor (see {@link Units}).
 */
public final class PickupPlanner {

    /** When going around the ball, the corners are at most 45 degrees apart on the circle around it. */
    private static final double MAX_STEP_RAD = Math.toRadians(45);
    /** Points closer than 1 inch (2.5 cm) are merged: Pedro can't follow a line of length zero. */
    private static final double MIN_SEGMENT_IN = 1.0;

    public final Pose ball;
    public final Pose goal;
    /** Direction from the ball to the goal, in radians. The robot faces this way while picking up. */
    public final double shotHeading;
    /** The spot behind the ball on the goal line, facing the goal. */
    public final Pose approach;
    /** Where the robot's center stops: the front of the intake is PICKUP_OVERDRIVE_CM past the ball's center. */
    public final Pose pickupEnd;

    public PickupPlanner(Pose ball, Pose goal) {
        this.ball = ball;
        this.goal = goal;
        this.shotHeading = Math.atan2(goal.y() - ball.y(), goal.x() - ball.x());

        // Config numbers are in cm; Pedro Poses are in inches.
        double backoffIn = Units.cmToInches(APPROACH_BACKOFF_CM);
        double intakeFrontIn = Units.cmToInches(INTAKE_FRONT_CM);
        double overdriveIn = Units.cmToInches(PICKUP_OVERDRIVE_CM);

        // The approach spot must be outside the "go around" corners, or the last piece would cut inside the circle.
        backoffIn = Math.max(backoffIn, cornerDistance(MAX_STEP_RAD) + MIN_SEGMENT_IN);

        // Behind the ball = a NEGATIVE distance along the shot heading.
        this.approach = pointAt(ball, shotHeading, -backoffIn).withHeading(shotHeading);

        // The robot's center stops (INTAKE_FRONT_CM - PICKUP_OVERDRIVE_CM) before the ball's center,
        // so the front of the intake ends PICKUP_OVERDRIVE_CM past it.
        double centerToBallIn = overdriveIn - intakeFrontIn;
        this.pickupEnd = pointAt(ball, shotHeading, centerToBallIn).withHeading(shotHeading);
    }

    /** Distance from the ball to the goal in cm: how far the shot is. */
    public double shotDistanceCm() {
        return Units.inchesToCm(ball.distance(goal));
    }

    /** True if the straight line from {@code from} to the approach spot stays clear of the ball. */
    public boolean directApproachIsClear(Pose from) {
        double closest = distanceToSegment(ball, from, approach);
        if (closest >= clearanceInches()) {
            return true;
        }
        // The robot may already be inside the clearance circle. Then moving away is fine: only "closer than now" is bad.
        return closest >= from.distance(ball) - 0.5;
    }

    /**
     * The corner points of the way to the approach spot, from {@code from} to the approach spot. Just those two if
     * the straight line is clear. If not, extra corners around the ball:
     * <pre>
     *                    ●───────●
     *                  ╱           ╲
     *      approach ●   (   ball    )   ● robot
     *                  ╲           ╱
     *                    ●───────●
     * </pre>
     * The corners are on a circle a bit bigger than CLEARANCE_CM, placed so that every straight piece between two
     * corners just touches the CLEARANCE_CM circle and never goes inside it.
     */
    public List<Pose> approachWaypoints(Pose from) {
        List<Pose> points = new ArrayList<>();
        points.add(from);

        if (!directApproachIsClear(from)) {
            // Angles of the robot and of the approach spot, seen from the ball.
            double startAngle = Math.atan2(from.y() - ball.y(), from.x() - ball.x());
            double endAngle = Math.atan2(approach.y() - ball.y(), approach.x() - ball.x());
            double sweep = wrapAngle(endAngle - startAngle);  // the short way around: between -180 and 180 deg

            // Split the sweep into equal steps of at most 45 degrees.
            int steps = (int) Math.ceil(Math.abs(sweep) / MAX_STEP_RAD);
            if (steps < 1) steps = 1;
            double step = sweep / steps;
            double radius = cornerDistance(Math.abs(step));

            // The first corner is straight out from the ball toward the robot, so the robot drives straight
            // toward (or away from) the ball to reach it, and that piece can't cut the circle either.
            for (int i = 0; i <= steps; i++) {
                addIfFar(points, pointAt(ball, startAngle + i * step, radius));
            }
        }

        addIfFar(points, approach);
        return points;
    }

    /** The Pedro path to the approach spot, facing the ball the whole way so the camera keeps it in view. */
    public Path approachPath(Pose from) {
        List<Pose> points = approachWaypoints(from);
        Path[] legs = new Path[points.size() - 1];
        for (int i = 0; i < legs.length; i++) {
            legs[i] = Paths.line(points.get(i), points.get(i + 1)).facingPoint(ball);
        }
        if (legs.length == 1) {
            return legs[0];
        }
        return Paths.path(legs);  // several straight pieces, one after the other
    }

    /** True when there is nothing to drive: the robot is already at the approach spot. */
    public boolean atApproach(Pose from) {
        return approachWaypoints(from).size() < 2;
    }

    /** The straight pickup line through the ball, always facing the goal. Pass a speed limit as a modifier. */
    public Path pickupPath(Pose from, Modifier... modifiers) {
        return Paths.line(from, pickupEnd).constant(shotHeading).with(modifiers);
    }

    // =====================================================================================================
    // Geometry helpers
    // =====================================================================================================

    /** CLEARANCE_CM in inches, for comparing with Pedro Poses. */
    private static double clearanceInches() {
        return Units.cmToInches(CLEARANCE_CM);
    }

    /**
     * How far from the ball (inches) to put the corners, so that a straight piece between two corners
     * {@code stepRad} apart just touches the clearance circle. (The middle of that piece is the closest point to
     * the ball, at corner distance x cos(step / 2). Set that equal to the clearance.)
     */
    private static double cornerDistance(double stepRad) {
        return clearanceInches() / Math.cos(stepRad / 2);
    }

    /** The point {@code distance} inches away from {@code start}, in the direction {@code angle} (radians). */
    private static Pose pointAt(Pose start, double angle, double distance) {
        return new Pose(start.x() + distance * Math.cos(angle), start.y() + distance * Math.sin(angle));
    }

    /** Adds the point, unless it's less than MIN_SEGMENT_IN (1 inch) from the last one. */
    private static void addIfFar(List<Pose> points, Pose p) {
        Pose last = points.get(points.size() - 1);
        if (p.distance(last) >= MIN_SEGMENT_IN) {
            points.add(p);
        }
    }

    /**
     * Shortest distance from point p to the straight piece from a to b. Finds the point of the piece closest to p
     * (as a fraction t from 0 = at a, to 1 = at b), then measures the distance to it.
     */
    static double distanceToSegment(Pose p, Pose a, Pose b) {
        double dx = b.x() - a.x();
        double dy = b.y() - a.y();
        double lengthSquared = dx * dx + dy * dy;
        double t = 0;
        if (lengthSquared > 1e-9) {
            t = ((p.x() - a.x()) * dx + (p.y() - a.y()) * dy) / lengthSquared;
            t = Math.max(0, Math.min(1, t));  // stay on the piece, not on the infinite line
        }
        double closestX = a.x() + t * dx;
        double closestY = a.y() + t * dy;
        return Math.hypot(p.x() - closestX, p.y() - closestY);
    }

    /**
     * An angle moved into the range -180..180 degrees (in radians: -pi..pi), by adding or removing full turns.
     * Example: 350 degrees becomes -10 degrees. Use it before comparing two headings.
     */
    public static double wrapAngle(double angle) {
        while (angle > Math.PI) angle -= 2 * Math.PI;
        while (angle <= -Math.PI) angle += 2 * Math.PI;
        return angle;
    }
}
