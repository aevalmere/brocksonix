package org.firstinspires.ftc.teamcode.robot.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/** Turret: which angle inside the limits it picks, the servo position for an angle and back, and the angle estimate. */
public class TurretLimitsTest {
    private static final double EPS = 1e-9;

    private double min, max, center, degPerPosition, turret2Offset;
    private boolean reversed, turret2Reversed;

    @Before
    public void setUp() {
        min = Turret.MIN_DEG;
        max = Turret.MAX_DEG;
        center = Turret.CENTER_POSITION;
        degPerPosition = Turret.DEG_PER_POSITION;
        reversed = Turret.REVERSED;
        turret2Offset = Turret.TURRET2_OFFSET;
        turret2Reversed = Turret.TURRET2_REVERSED;
        Turret.CENTER_POSITION = 0.5;
        Turret.DEG_PER_POSITION = 300;
        Turret.REVERSED = false;
        Turret.TURRET2_OFFSET = 0;
        Turret.TURRET2_REVERSED = false;
    }

    @After
    public void putBack() {
        Turret.MIN_DEG = min;
        Turret.MAX_DEG = max;
        Turret.CENTER_POSITION = center;
        Turret.DEG_PER_POSITION = degPerPosition;
        Turret.REVERSED = reversed;
        Turret.TURRET2_OFFSET = turret2Offset;
        Turret.TURRET2_REVERSED = turret2Reversed;
    }

    @Test
    public void turret2GetsTheSamePositionPlusItsOffset() {
        Turret.TURRET2_OFFSET = 0.02;
        assertEquals(0.72, Turret.turret2Position(0.7), EPS);
    }

    @Test
    public void reversedTurret2IsMirroredThenOffset() {
        Turret.TURRET2_REVERSED = true;
        assertEquals(0.3, Turret.turret2Position(0.7), EPS);
        assertEquals(0.5, Turret.turret2Position(0.5), EPS);
        Turret.TURRET2_OFFSET = 0.02;
        assertEquals(0.32, Turret.turret2Position(0.7), EPS);
        // Still clipped to the servo's range.
        assertEquals(1.0, Turret.turret2Position(0.0), EPS);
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
    public void estimateMovesAtTheServoSpeedAndStopsOnTheTarget() {
        // 300 deg/s for 0.1 s: 30 degrees toward the target, either way.
        assertEquals(30, Turret.estimateToward(0, 90, 0.1, 300), EPS);
        assertEquals(-30, Turret.estimateToward(0, -90, 0.1, 300), EPS);
        // Closer than one step: lands on the target, never past it.
        assertEquals(90, Turret.estimateToward(80, 90, 0.1, 300), EPS);
        // No time, or a bad negative time: stays put.
        assertEquals(10, Turret.estimateToward(10, 90, 0, 300), EPS);
        assertEquals(10, Turret.estimateToward(10, 90, -1, 300), EPS);
    }

    @Test
    public void angleForIsTheInverseOfPositionFor() {
        assertEquals(45, Turret.angleFor(Turret.positionFor(45)), EPS);
        Turret.REVERSED = true;
        assertEquals(-60, Turret.angleFor(Turret.positionFor(-60)), EPS);
    }
}
