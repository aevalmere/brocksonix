package org.firstinspires.ftc.teamcode.pedro;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/** GuardedLocalizer: drops impossible Pinpoint frames, passes everything else and every setPose. */
public class GuardedLocalizerTest {
    private static final double EPS = 1e-9;
    /** 20 ms loops, in nanoseconds. */
    private static final long LOOP = 20_000_000L;

    /** Returns whatever the test puts in next, like a Pinpoint would. */
    private static class FakeLocalizer implements Localizer {
        MotionState next = MotionState.ofVelocity(new Pose(0, 0, 0), Velocity.zero());
        MotionState state = next;
        Pose lastSet = null;

        @Override public void setPose(Pose pose) {
            lastSet = pose;
            next = MotionState.ofVelocity(pose, Velocity.zero());
            state = next;
        }
        @Override public MotionState state() { return state; }
        @Override public void update() { state = next; }
        @Override public void reset() { }
    }

    private final FakeLocalizer pinpoint = new FakeLocalizer();
    private long now = 0;
    private final GuardedLocalizer guard = new GuardedLocalizer(pinpoint, () -> now);

    private boolean savedOn;
    private int savedMax;

    @Before
    public void save() {
        savedOn = GuardedLocalizer.GUARD_ON;
        savedMax = GuardedLocalizer.MAX_REJECTED_LOOPS;
        GuardedLocalizer.GUARD_ON = true;
        GuardedLocalizer.MAX_REJECTED_LOOPS = 10;
    }

    @After
    public void restore() {
        GuardedLocalizer.GUARD_ON = savedOn;
        GuardedLocalizer.MAX_REJECTED_LOOPS = savedMax;
    }

    /** One loop: the Pinpoint reads this pose and velocity. */
    private MotionState loop(double x, double y, double h, double vx, double vy) {
        now += LOOP;
        pinpoint.next = MotionState.ofVelocity(new Pose(x, y, h), new Velocity(vx, vy, 0));
        guard.update();
        return pinpoint.next;
    }

    private void assertPose(double x, double y, Pose pose) {
        assertEquals(x, pose.x(), EPS);
        assertEquals(y, pose.y(), EPS);
    }

    @Test
    public void normalMotionPasses() {
        for (int i = 0; i < 50; i++) {
            MotionState frame = loop(100 + i, 120 + 0.5 * i, 1, 50, 25);
            assertSame(frame, guard.state());
        }
        assertEquals(0, guard.rejectedFrames());
    }

    @Test
    public void theFirstFrameIsAcceptedAsIs() {
        // Far from the fake's starting (0, 0, 0): nothing to compare with yet.
        MotionState frame = loop(116, 123, 1, 0, 0);
        assertSame(frame, guard.state());
        assertEquals(0, guard.rejectedFrames());
    }

    @Test
    public void oneAndTwoZeroFramesAreReplacedByTheLastGoodOne() {
        loop(116.0, 122.5, 1, 30, 40);
        MotionState good = loop(116.57, 122.99, 1, 30, 40);
        // The robot log: a 121 ms stall, then (0, 0, 0) with zero velocity for two loops.
        now += 101_000_000L;
        loop(0, 0, 0, 0, 0);
        assertSame(good, guard.state());
        assertSame(good.velocity(), guard.velocity());
        loop(0, 0, 0, 0, 0);
        assertSame(good, guard.state());
        assertPose(116.57, 122.99, guard.pose());
        assertEquals(2, guard.rejectedFrames());

        MotionState back = loop(117.03, 123.79, 1, 30, 40);
        assertSame(back, guard.state());
        assertEquals(2, guard.rejectedFrames());
    }

    @Test
    public void aZeroFrameAfterALongStallIsStillDropped() {
        MotionState good = loop(100, 100, 1, 0, 0);
        now += 2_000_000_000L;  // 2 s: the speed limit alone would allow 300 in.
        loop(0, 0, 0, 0, 0);
        assertSame(good, guard.state());
        assertEquals(1, guard.rejectedFrames());
    }

    @Test
    public void aJumpIsDropped() {
        MotionState good = loop(50, 50, 0, 0, 0);
        loop(80, 50, 0, 0, 0);  // 30 in. in 20 ms
        assertSame(good, guard.state());
        assertEquals(1, guard.rejectedFrames());
    }

    @Test
    public void nanPassesThroughAndDoesNotMoveTheLastGoodPose() {
        loop(50, 50, 0, 0, 0);
        MotionState nan = loop(Double.NaN, Double.NaN, Double.NaN, 0, 0);
        assertSame(nan, guard.state());
        assertTrue(Double.isNaN(guard.pose().x()));
        assertEquals(0, guard.rejectedFrames());
        // A zero frame after the NaN is still compared with (50, 50).
        loop(0, 0, 0, 0, 0);
        assertPose(50, 50, guard.pose());
        assertEquals(1, guard.rejectedFrames());
    }

    @Test
    public void setPoseFarAwayIsAcceptedAtOnce() {
        loop(10, 10, 0, 0, 0);
        guard.setPose(new Pose(130, 130, 2));
        assertPose(130, 130, pinpoint.lastSet);
        assertPose(130, 130, guard.pose());
        MotionState frame = loop(130.5, 130, 2, 0, 0);
        assertSame(frame, guard.state());
        assertEquals(0, guard.rejectedFrames());
    }

    @Test
    public void setXGoesThroughSetPose() {
        loop(10, 10, 0, 0, 0);
        guard.setX(100);
        assertPose(100, 10, pinpoint.lastSet);
        MotionState frame = loop(100, 10, 0, 0, 0);
        assertSame(frame, guard.state());
    }

    @Test
    public void afterTheLimitABadFrameIsAccepted() {
        MotionState good = loop(100, 100, 1, 0, 0);
        // A real Pinpoint reset: (0, 0, 0) from now on. 10 dropped, the 11th accepted.
        for (int i = 0; i < 10; i++) {
            loop(0, 0, 0, 0, 0);
            assertSame(good, guard.state());
        }
        MotionState reset = loop(0, 0, 0, 0, 0);
        assertSame(reset, guard.state());
        assertEquals(10, guard.rejectedFrames());
        // And it stays accepted.
        MotionState next = loop(0.5, 0, 0, 0, 0);
        assertSame(next, guard.state());
        assertEquals(10, guard.rejectedFrames());
    }

    @Test
    public void guardOffPassesEverything() {
        GuardedLocalizer.GUARD_ON = false;
        loop(100, 100, 1, 0, 0);
        MotionState zero = loop(0, 0, 0, 0, 0);
        assertSame(zero, guard.state());
        MotionState jump = loop(140, 5, 0, 0, 0);
        assertSame(jump, guard.state());
        assertEquals(0, guard.rejectedFrames());
    }
}
