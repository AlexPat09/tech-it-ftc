package org.firstinspires.ftc.teamcode.alexp.auto;

import com.pedropathing.math.Pose;

/**
 * Remembers where the robot was over the last second or so: a short diary, one line per loop. Student guide:
 * section 4, "The photo is a little old".
 *
 * <p>YOLO finishes a camera frame 0.1-0.2 s after the photo was taken. If the robot is moving, the pose "now" is
 * not where the robot was when the photo was taken. This finds the pose at the photo's time
 * ({@code Yolo26Processor.Result.frameTimeNanos}), so a moving detection lands on the right spot of the field.
 *
 * <p>Times are {@link System#nanoTime()}, the same clock the camera frames use.
 */
public final class PoseHistory {

    /** A frame time farther than this from every stored pose is not covered: 0.06 s (in nanoseconds). */
    private static final long MAX_GAP_NANOS = 60_000_000L;

    private final long[] times;
    private final Pose[] poses;
    private int next = 0;
    private int size = 0;

    public PoseHistory(int capacity) {
        times = new long[capacity];
        poses = new Pose[capacity];
    }

    /** Call once per loop, right after {@code follower.update()}. */
    public void add(long timeNanos, Pose pose) {
        times[next] = timeNanos;
        poses[next] = pose;
        next = (next + 1) % times.length;
        if (size < times.length) size++;
    }

    /**
     * The stored pose closest in time to {@code timeNanos}, or null if that time isn't covered: no history yet, the
     * frame is older than the history, or the camera clock isn't {@code System.nanoTime()}.
     */
    public Pose at(long timeNanos) {
        Pose best = null;
        long bestGap = Long.MAX_VALUE;
        for (int i = 0; i < size; i++) {
            long gap = Math.abs(times[i] - timeNanos);
            if (gap < bestGap) {
                bestGap = gap;
                best = poses[i];
            }
        }
        return bestGap <= MAX_GAP_NANOS ? best : null;
    }

    public void clear() {
        size = 0;
        next = 0;
    }
}
