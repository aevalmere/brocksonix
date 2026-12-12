package org.firstinspires.ftc.teamcode.opmodes.auto;

import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;

import org.junit.Test;

/** When the Reset auto agrees to drive (ResetAuto.problem). */
public class ResetAutoTest {
    private static final Pose START = new Pose(55.16, 5.87, Math.PI);
    private static final Pose PARKED = new Pose(12.9, 90.7, Math.PI / 2);

    @Test
    public void runsAfterSoloOrSmartAuto() {
        assertNull(ResetAuto.problem("solo-auto", PARKED, true, START));
        assertNull(ResetAuto.problem("smart-auto", PARKED, true, START));
    }

    @Test
    public void needsOneOfThoseAutosFirst() {
        assertNotNull(ResetAuto.problem(null, PARKED, true, START));
        assertNotNull(ResetAuto.problem("ghost-auto", PARKED, true, START));
    }

    @Test
    public void needsATrustedPose() {
        assertNotNull(ResetAuto.problem("solo-auto", null, false, START));
        assertNotNull(ResetAuto.problem("solo-auto", PARKED, false, START));
    }

    @Test
    public void refusesAPoseAtTheOrigin() {
        String problem = ResetAuto.problem("solo-auto", new Pose(0, 0, 0), true, START);
        assertNotNull(problem);
        assertTrue(problem, problem.contains("can't be right"));
        assertNotNull(ResetAuto.problem("solo-auto", new Pose(Double.NaN, 40, 0), true, START));
    }
}
