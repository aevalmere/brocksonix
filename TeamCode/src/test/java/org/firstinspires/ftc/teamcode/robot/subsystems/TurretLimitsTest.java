package org.firstinspires.ftc.teamcode.robot.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/** Turret: which angle inside the limits it picks, the servo position for an angle, and how an encoder reading is unwrapped. */
public class TurretLimitsTest {
    private static final double EPS = 1e-9;

    private double min, max, center, degPerPosition;
    private boolean reversed;

    @Before
    public void setUp() {
        min = Turret.MIN_DEG;
        max = Turret.MAX_DEG;
        center = Turret.CENTER_POSITION;
        degPerPosition = Turret.DEG_PER_POSITION;
        reversed = Turret.REVERSED;
        Turret.CENTER_POSITION = 0.5;
        Turret.DEG_PER_POSITION = 300;
        Turret.REVERSED = false;
    }

    @After
    public void putBack() {
        Turret.MIN_DEG = min;
        Turret.MAX_DEG = max;
        Turret.CENTER_POSITION = center;
        Turret.DEG_PER_POSITION = degPerPosition;
        Turret.REVERSED = reversed;
    }

    @Test
    public void insideTheLimitsGoesStraightThere() {
        Turret.MIN_DEG = -150;
        Turret.MAX_DEG = 150;
        assertEquals(90, Turret.reachableAngle(90, 0), EPS);
        assertEquals(-120, Turret.reachableAngle(-120, 0), EPS);
    }

    @Test
    public void behindTheTurretCannotBeReached() {
        Turret.MIN_DEG = -150;
        Turret.MAX_DEG = 150;
        assertTrue(Double.isNaN(Turret.reachableAngle(170, 0)));
        assertTrue(Double.isNaN(Turret.reachableAngle(-170, 0)));
    }

    @Test
    public void moreThanOneTurnPicksTheNearerWay() {
        // 400 degrees of travel: -170 is also reachable as 190.
        Turret.MIN_DEG = -200;
        Turret.MAX_DEG = 200;
        assertEquals(190, Turret.reachableAngle(-170, 150), EPS);
        assertEquals(-170, Turret.reachableAngle(-170, -100), EPS);
    }

    @Test
    public void positionFollowsTheAngleAndClips() {
        assertEquals(0.5, Turret.positionFor(0), EPS);
        assertEquals(0.8, Turret.positionFor(90), EPS);
        Turret.REVERSED = true;
        assertEquals(0.2, Turret.positionFor(90), EPS);
        assertEquals(1, Turret.positionFor(-1000), EPS);
    }

    @Test
    public void encoderReadingLandsInsideTheTravel() {
        // Limits within -180..180: a reading stays as it is.
        Turret.MIN_DEG = -170;
        Turret.MAX_DEG = 170;
        assertEquals(-100, Turret.unwrapped(-100), EPS);
        assertEquals(160, Turret.unwrapped(160 - 720), EPS);
        // Limits past 180 on one side: 200 reads as -160 on the encoder, and comes back as 200.
        Turret.MIN_DEG = -100;
        Turret.MAX_DEG = 220;
        assertEquals(200, Turret.unwrapped(-160), EPS);
        assertEquals(-90, Turret.unwrapped(-90), EPS);
    }
}
