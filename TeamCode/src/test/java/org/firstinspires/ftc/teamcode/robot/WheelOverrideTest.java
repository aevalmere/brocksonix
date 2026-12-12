package org.firstinspires.ftc.teamcode.robot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** Remote Tune's wheel seam (Robot.wheelOverride): the encoder check and the exact target under a trim. */
public class WheelOverrideTest {
    @Test
    public void pushedHardButNotTurningLooksDead() {
        assertTrue(Robot.pushedNotTurning(0.5, 20, 0.3, 100));
        assertFalse(Robot.pushedNotTurning(0.5, 1500, 0.3, 100));
        // Gentle power: the wheel may really be that slow.
        assertFalse(Robot.pushedNotTurning(0.2, 0, 0.3, 100));
        assertFalse(Robot.pushedNotTurning(0.3, 0, 0.3, 100));
    }

    @Test
    public void theTargetIsExactWhateverTheTrim() {
        // Shooter adds the trim to any target above 0, so the seam takes it back out.
        assertEquals(3000, Robot.overrideTarget(3000, 0), 0);
        assertEquals(2900, Robot.overrideTarget(3000, 100), 0);
        assertEquals(3150, Robot.overrideTarget(3000, -150), 0);
    }

    @Test
    public void zeroStaysOffAndNothingGoesNegative() {
        assertEquals(0, Robot.overrideTarget(0, 100), 0);
        assertEquals(0, Robot.overrideTarget(0, -100), 0);
        assertEquals(0, Robot.overrideTarget(-50, 0), 0);
        assertEquals(0, Robot.overrideTarget(80, 100), 0);
    }
}
