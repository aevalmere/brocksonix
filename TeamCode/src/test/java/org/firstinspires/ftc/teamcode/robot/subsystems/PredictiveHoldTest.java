package org.firstinspires.ftc.teamcode.robot.subsystems;

import static org.junit.Assert.assertEquals;

import com.pedropathing.math.Pose;

import org.junit.Test;

/** Drive.limitStop: the predicted stop is kept, cut back to the limit, or dropped if NaN. */
public class PredictiveHoldTest {
    private static final double EPS = 1e-9;
    private final Pose robot = new Pose(10, 20, 0.5);

    @Test
    public void aNearStopIsKept() {
        Pose stop = Drive.limitStop(robot, new Pose(16, 28, 0.6), 24);
        assertEquals(16, stop.x(), EPS);
        assertEquals(28, stop.y(), EPS);
        assertEquals(0.6, stop.heading(), EPS);
    }

    @Test
    public void aFarStopIsCutBackAlongTheSameLine() {
        // 30 in. away (18, 24 = 3-4-5): cut to 24 in., still pointing the same way.
        Pose stop = Drive.limitStop(robot, new Pose(28, 44, 0.6), 24);
        assertEquals(10 + 18 * 0.8, stop.x(), EPS);
        assertEquals(20 + 24 * 0.8, stop.y(), EPS);
        assertEquals(0.6, stop.heading(), EPS);
    }

    @Test
    public void aNaNPredictionHoldsWhereTheRobotIs() {
        Pose stop = Drive.limitStop(robot, new Pose(Double.NaN, 28, 0.6), 24);
        assertEquals(10, stop.x(), EPS);
        assertEquals(20, stop.y(), EPS);
        assertEquals(0.5, stop.heading(), EPS);
    }
}
