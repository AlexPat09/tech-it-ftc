package org.firstinspires.ftc.teamcode.alexp.auto;

import com.pedropathing.math.Pose;

/**
 * Centimeters and degrees for us, inches and radians for Pedro Pathing.
 *
 * <p>We write every number in <b>centimeters, seconds and degrees</b> ({@code YoloAutoConfig}), and telemetry shows
 * the same units. But Pedro Pathing was tuned in <b>inches</b> (pedro/Constants.java), and it counts angles in
 * <b>radians</b>. So:
 * <ul>
 *   <li>A Pedro {@link Pose} is ALWAYS in inches and radians. Never put centimeters into one directly.</li>
 *   <li>Make a Pose from cm and degrees with {@link #pose(double, double, double)} or {@link #point}.</li>
 *   <li>Show a Pose in cm with {@link #inchesToCm(double)}, and its heading with {@link #headingDeg(Pose)}.</li>
 * </ul>
 */
public final class Units {

    /** 1 inch = 2.54 cm, exactly. */
    public static final double CM_PER_INCH = 2.54;

    private Units() {}

    public static double cmToInches(double cm) {
        return cm / CM_PER_INCH;
    }

    public static double inchesToCm(double inches) {
        return inches * CM_PER_INCH;
    }

    /** A Pedro Pose from a position in cm and a heading in degrees. */
    public static Pose pose(double xCm, double yCm, double headingDeg) {
        return new Pose(cmToInches(xCm), cmToInches(yCm), Math.toRadians(headingDeg));
    }

    /** A Pedro Pose for a point (no heading) from a position in cm. */
    public static Pose point(double xCm, double yCm) {
        return new Pose(cmToInches(xCm), cmToInches(yCm));
    }

    /** A Pose's heading in degrees, from -180 to 180 (Pedro stores 0 to 360, so -44 deg would show as 316). */
    public static double headingDeg(Pose pose) {
        return Math.toDegrees(PickupPlanner.wrapAngle(pose.heading()));
    }
}
