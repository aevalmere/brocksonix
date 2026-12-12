package org.firstinspires.ftc.teamcode.robot.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** The shooter's reading filter: a one-sample jump is dropped, a ball's dip and a lasting change pass. */
public class ShooterGlitchTest {
    @Test
    public void aShortJumpKeepsTheLastReading() {
        assertEquals(3471, Shooter.withoutGlitch(3257, 3471, 0, 150, 60), 1e-9);
        assertEquals(3471, Shooter.withoutGlitch(3900, 3471, 40, 150, 60), 1e-9);
    }

    @Test
    public void aJumpThatLastsIsBelieved() {
        assertEquals(3257, Shooter.withoutGlitch(3257, 3471, 61, 150, 60), 1e-9);
    }

    @Test
    public void aBallsDipPasses() {
        assertEquals(3386, Shooter.withoutGlitch(3386, 3471, 0, 150, 60), 1e-9);
        assertFalse(Shooter.isJump(3386, 3471, 150));
    }

    @Test
    public void zeroTurnsTheFilterOff() {
        assertEquals(3000, Shooter.withoutGlitch(3000, 3471, 0, 0, 60), 1e-9);
        assertTrue(Shooter.isJump(3000, 3471, 150));
    }
}
