package org.firstinspires.ftc.teamcode.zenith;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;

import org.horizon36596.zenith.AutoFile;
import org.junit.Test;

import java.util.Arrays;

/**
 * The heading a path ends on, which is the heading the robot shoots from at the stop after
 * it. The walk over a whole file is checked by the headless sim (ZenithAutoHeadlessTest).
 */
public class ShotStopsTest {
    private static final double EPS = 1e-9;
    private static final Pose FROM = new Pose(0, 0, 0);
    /** An end point whose own heading (1) is not what any of the modes below end on. */
    private static final Pose TO = new Pose(0, 10, 1);

    private static AutoFile.Heading heading(String mode, double headingRad, double fromRad, double toRad) {
        return new AutoFile.Heading(mode, headingRad, fromRad, toRad, 0, 0);
    }

    @Test
    public void constantEndsOnItsHeadingNotTheEndPoints() {
        // Solo Auto's last drive backs out at 180 to a point written with 90.
        assertEquals(Math.PI, ShotStops.endHeading(heading("constant", Math.PI, 0, 0), FROM, TO), EPS);
    }

    @Test
    public void linearEndsOnItsLastHeading() {
        assertEquals(2, ShotStops.endHeading(heading("linear", 0, 0.5, 2), FROM, TO), EPS);
    }

    @Test
    public void tangentEndsAlongTheLastStretch() {
        assertEquals(Math.PI / 2, ShotStops.endHeading(heading("tangent", 0, 0, 0), FROM, TO), EPS);
        // Nothing to take the direction from: the end point's own heading.
        assertEquals(1, ShotStops.endHeading(heading("tangent", 0, 0, 0), null, TO), EPS);
    }

    @Test
    public void piecewiseEndsOnItsLastRange() {
        AutoFile.Heading piecewise = new AutoFile.Heading("piecewise", 0, 0, 0, 0, 0, Arrays.asList(
                new AutoFile.HeadingRange(0, 0.5, heading("constant", 3, 0, 0)),
                new AutoFile.HeadingRange(0.5, 1, heading("linear", 0, 1.2, 1.5))));
        assertEquals(1.5, ShotStops.endHeading(piecewise, FROM, TO), EPS);
    }

    @Test
    public void anUnknownModeFallsBackToTheEndPoint() {
        assertEquals(1, ShotStops.endHeading(heading("somethingNew", 0, 0, 0), FROM, TO), EPS);
        assertEquals(1, ShotStops.endHeading(null, FROM, TO), EPS);
        assertTrue(Double.isNaN(ShotStops.endHeading(null, FROM, new Pose(0, 10, Double.NaN))));
    }
}
