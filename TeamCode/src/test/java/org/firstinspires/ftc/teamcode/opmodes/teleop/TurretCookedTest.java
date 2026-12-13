package org.firstinspires.ftc.teamcode.opmodes.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/** TurretCooked.aimTurn: which way the aim lock turns, the damping, the push for a small error and the cap. */
public class TurretCookedTest {
    private double kp, kd, min, close, max;

    @Before
    public void save() {
        kp = TurretCooked.AIM_KP;
        kd = TurretCooked.AIM_KD;
        min = TurretCooked.AIM_MIN_POWER;
        close = TurretCooked.AIM_CLOSE_DEG;
        max = TurretCooked.AIM_MAX_POWER;
        TurretCooked.AIM_KP = 1.5;
        TurretCooked.AIM_KD = 0.1;
        TurretCooked.AIM_MIN_POWER = 0.06;
        TurretCooked.AIM_CLOSE_DEG = 1;
        TurretCooked.AIM_MAX_POWER = 0.7;
    }

    @After
    public void restore() {
        TurretCooked.AIM_KP = kp;
        TurretCooked.AIM_KD = kd;
        TurretCooked.AIM_MIN_POWER = min;
        TurretCooked.AIM_CLOSE_DEG = close;
        TurretCooked.AIM_MAX_POWER = max;
    }

    @Test
    public void onTheAimAndStillGivesNoTurn() {
        assertEquals(0, TurretCooked.aimTurn(0, 0), 1e-9);
    }

    @Test
    public void turnsTowardTheAim() {
        // 10° to go counter-clockwise: positive power, the P part plus the push.
        assertEquals(1.5 * Math.toRadians(10) + 0.06, TurretCooked.aimTurn(10, 0), 1e-9);
        assertEquals(-(1.5 * Math.toRadians(10) + 0.06), TurretCooked.aimTurn(-10, 0), 1e-9);
    }

    @Test
    public void closeToTheAimThePushIsLeftOut() {
        assertEquals(1.5 * Math.toRadians(0.5), TurretCooked.aimTurn(0.5, 0), 1e-9);
    }

    @Test
    public void turningTowardTheAimIsDamped() {
        assertTrue(TurretCooked.aimTurn(10, 1.0) < TurretCooked.aimTurn(10, 0));
        assertEquals(1.5 * Math.toRadians(10) + 0.06 - 0.1, TurretCooked.aimTurn(10, 1.0), 1e-9);
    }

    @Test
    public void neverTurnsHarderThanTheCap() {
        assertEquals(0.7, TurretCooked.aimTurn(120, 0), 1e-9);
        assertEquals(-0.7, TurretCooked.aimTurn(-120, 0), 1e-9);
    }

    @Test
    public void nanGivesNoTurn() {
        assertEquals(0, TurretCooked.aimTurn(Double.NaN, 0), 0);
        // A NaN turn rate counts as standing still.
        assertEquals(TurretCooked.aimTurn(10, 0), TurretCooked.aimTurn(10, Double.NaN), 1e-9);
    }

    @Test
    public void theStatusLineSaysWhatTheLockDoes() {
        assertEquals("no aim (relocalize?)", TurretCooked.aimLockStatus(true, Double.NaN));
        assertTrue(TurretCooked.aimLockStatus(true, 2).startsWith("ON"));
        assertTrue(TurretCooked.aimLockStatus(false, 2).startsWith("off (hold LT)"));
    }
}
