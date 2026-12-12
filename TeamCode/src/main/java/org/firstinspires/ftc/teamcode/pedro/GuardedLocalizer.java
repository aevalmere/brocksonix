package org.firstinspires.ftc.teamcode.pedro;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;

import java.util.function.LongSupplier;

/**
 * Wraps the Pinpoint localizer and drops frames that can't be real. Constants.create() puts it
 * between the PinpointLocalizer and the Follower, so every OpMode that builds the Follower
 * there reads poses through it. The tuners and Drive Test build the PinpointLocalizer
 * themselves and see raw frames.
 *
 * Why: on Dec 10 2026, after a 121 ms loop stall, the Pinpoint read exactly (0, 0, 0) with zero
 * velocity for two loops, then good values again. Pedro's ManualDrive.driveOrHold held that
 * pose, and the robot drove 35 in. toward the field origin.
 *
 * A frame is dropped (the last accepted pose and velocity are returned instead) when its x, y
 * moved from the last accepted pose farther than MAX_SPEED_IN_PER_SEC x the time since then
 * plus JUMP_SLACK_IN, or when it is exactly (0, 0, 0) more than JUMP_SLACK_IN from the last
 * accepted pose (after a long stall the speed limit alone would let a zero frame through).
 * After MAX_REJECTED_LOOPS dropped frames in a row the next frame is accepted whatever it says,
 * so a real Pinpoint reset or a real long move can't lock the robot onto a stale pose.
 *
 * NaN frames pass through unchanged and are not counted: the rest of the code already treats
 * a NaN pose as "don't aim, don't move" (Robot.canFire, RemoteTune, DriveRoute, RobotState
 * never saves it). A NaN frame doesn't move the last accepted pose.
 *
 * Every setPose (relocalize, start pose, setX/Y/Heading, which Pedro sends through setPose)
 * goes to the Pinpoint and becomes the new last accepted pose, so a relocalize is never dropped.
 */
@Configurable
public class GuardedLocalizer implements Localizer {
    /** Off: every frame passes through as the Pinpoint read it. */
    public static boolean GUARD_ON = true;
    /** Faster than the robot can drive, inches/second. */
    public static double MAX_SPEED_IN_PER_SEC = 150;
    /** Allowed on top of the speed limit, inches, for noise and timing. */
    public static double JUMP_SLACK_IN = 4;
    /** After this many dropped frames in a row, the next one is accepted. */
    public static int MAX_REJECTED_LOOPS = 10;

    private final Localizer inner;
    private final LongSupplier nanoClock;

    /** The last frame passed on, or null until the first update after construction or reset. */
    private MotionState accepted = null;
    /** What state() returns: the last accepted frame, or a NaN frame passed through. */
    private MotionState current = null;
    private long acceptedNanos;
    private int rejectedInARow = 0;
    private int rejectedTotal = 0;

    public GuardedLocalizer(Localizer inner) {
        this(inner, System::nanoTime);
    }

    /** For the tests, with a clock they control. */
    GuardedLocalizer(Localizer inner, LongSupplier nanoClock) {
        this.inner = inner;
        this.nanoClock = nanoClock;
    }

    @Override
    public void update() {
        inner.update();
        MotionState frame = inner.state();
        long now = nanoClock.getAsLong();
        if (!GUARD_ON || accepted == null || frame == null) {
            accept(frame, now);
            return;
        }
        Pose pose = frame.pose();
        if (hasNaN(pose)) {
            // Passed on as is (see the class comment), without moving the last accepted pose.
            current = frame;
            return;
        }
        if (isBad(pose, now) && rejectedInARow < MAX_REJECTED_LOOPS) {
            rejectedInARow++;
            rejectedTotal++;
            current = accepted;
            return;
        }
        accept(frame, now);
    }

    private void accept(MotionState frame, long now) {
        accepted = frame;
        current = frame;
        acceptedNanos = now;
        rejectedInARow = 0;
    }

    private boolean isBad(Pose pose, long now) {
        Pose last = accepted.pose();
        if (hasNaN(last)) return false;
        double moved = Math.hypot(pose.x() - last.x(), pose.y() - last.y());
        double seconds = (now - acceptedNanos) / 1e9;
        if (moved > MAX_SPEED_IN_PER_SEC * seconds + JUMP_SLACK_IN) return true;
        boolean zero = pose.x() == 0 && pose.y() == 0 && pose.heading() == 0;
        return zero && moved > JUMP_SLACK_IN;
    }

    private static boolean hasNaN(Pose pose) {
        return Double.isNaN(pose.x()) || Double.isNaN(pose.y()) || Double.isNaN(pose.heading());
    }

    @Override
    public MotionState state() {
        return current != null ? current : inner.state();
    }

    @Override
    public void setPose(Pose pose) {
        inner.setPose(pose);
        accept(inner.state(), nanoClock.getAsLong());
    }

    @Override
    public void reset() {
        inner.reset();
        accepted = null;
        current = null;
        rejectedInARow = 0;
    }

    /** Frames dropped since this localizer was built. */
    public int rejectedFrames() {
        return rejectedTotal;
    }
}
