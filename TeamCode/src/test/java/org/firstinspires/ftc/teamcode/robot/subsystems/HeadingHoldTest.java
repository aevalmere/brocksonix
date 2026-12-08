package org.firstinspires.ftc.teamcode.robot.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/** Drive.headingHoldTurn: which way it turns, the short way round, damping and the cap. */
public class HeadingHoldTest {
    private double kp, kd, max;

    @Before
    public void save() {
        kp = Drive.HEADING_KP;
        kd = Drive.HEADING_KD;
        max = Drive.HEADING_MAX_POWER;
        Drive.HEADING_KP = 1.5;
        Drive.HEADING_KD = 0.1;
        Drive.HEADING_MAX_POWER = 0.5;
    }

    @After
    public void restore() {
        Drive.HEADING_KP = kp;
        Drive.HEADING_KD = kd;
        Drive.HEADING_MAX_POWER = max;
    }

    @Test
    public void onTargetAndStillGivesNoTurn() {
        assertEquals(0, Drive.headingHoldTurn(1.0, 1.0, 0), 1e-9);
    }

    @Test
    public void turnedClockwiseOfTargetTurnsBackCounterClockwise() {
        // Target 0, robot at -0.1 rad (turned right): positive (counter-clockwise) power.
        assertEquals(0.15, Drive.headingHoldTurn(0, -0.1, 0), 1e-9);
        assertEquals(-0.15, Drive.headingHoldTurn(0, 0.1, 0), 1e-9);
    }

    @Test
    public void goesTheShortWayAcrossPlusMinus180() {
        // Target 179°, robot at -179° (= 181°): 2° clockwise is the short way, not 358° the other.
        double turn = Drive.headingHoldTurn(Math.toRadians(179), Math.toRadians(-179), 0);
        assertTrue("should turn clockwise (negative), got " + turn, turn < 0);
        assertEquals(-1.5 * Math.toRadians(2), turn, 1e-9);
    }

    @Test
    public void turningTowardTargetIsDamped() {
        // Error +0.1 rad, already turning toward it at 0.5 rad/s: 0.15 - 0.05.
        assertEquals(0.10, Drive.headingHoldTurn(0.1, 0, 0.5), 1e-9);
    }

    @Test
    public void neverTurnsHarderThanTheCap() {
        assertEquals(0.5, Drive.headingHoldTurn(Math.PI / 2, 0, 0), 1e-9);
        assertEquals(-0.5, Drive.headingHoldTurn(-Math.PI / 2, 0, 0), 1e-9);
    }
}
