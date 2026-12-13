package org.firstinspires.ftc.teamcode.robot.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.util.Angles;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/**
 * Turret: the travel limits worked out from the servo-safe range, which angle inside the limits it
 * picks, and the angle estimate. The math is checked with numbers the tests set themselves (the
 * Dec 11 2026 five-point calibration, or simple ones), so retuning the turret on the robot cannot
 * break them. The tests named "theRobotsNumbers..." use the numbers in Turret as they are, and
 * check what every calibration has to keep true. Every number is put back afterwards.
 */
public class TurretLimitsTest {
    private static final double EPS = 1e-9;
    private static final double MEASURED_EPS = 1e-6;

    /** Turret Test, raw mode (Dec 11 2026): {angle in degrees, turret's servo position}. */
    private static final double[][] MEASURED = {
            {-180, 0.09}, {-90, 0.27}, {0, 0.47}, {90, 0.65}, {180, 0.83},
    };
    /** The two numbers are a straight-line fit, so each measured point is only close to it. */
    private static final double FIT_POSITION = 0.0085;
    private static final double FIT_DEG = 4.2;

    private double center, degPerPosition, turret2Offset, minServo, maxServo, freeMin, freeMax;
    private boolean reversed, turret2Reversed, turret1On, turret2On;

    @Before
    public void setUp() {
        center = Turret.CENTER_POSITION;
        degPerPosition = Turret.DEG_PER_POSITION;
        reversed = Turret.REVERSED;
        turret2Offset = Turret.TURRET2_OFFSET;
        turret2Reversed = Turret.TURRET2_REVERSED;
        minServo = Turret.MIN_SERVO_POSITION;
        maxServo = Turret.MAX_SERVO_POSITION;
        freeMin = Turret.FREE_MIN_POSITION;
        freeMax = Turret.FREE_MAX_POSITION;
        turret1On = Turret.TURRET1_ON;
        turret2On = Turret.TURRET2_ON;
    }

    @After
    public void putBack() {
        Turret.CENTER_POSITION = center;
        Turret.DEG_PER_POSITION = degPerPosition;
        Turret.REVERSED = reversed;
        Turret.TURRET2_OFFSET = turret2Offset;
        Turret.TURRET2_REVERSED = turret2Reversed;
        Turret.MIN_SERVO_POSITION = minServo;
        Turret.MAX_SERVO_POSITION = maxServo;
        Turret.FREE_MIN_POSITION = freeMin;
        Turret.FREE_MAX_POSITION = freeMax;
        Turret.TURRET1_ON = turret1On;
        Turret.TURRET2_ON = turret2On;
    }

    /** The Dec 11 2026 calibration the tests below were written around. The robot's numbers have moved since. */
    private static void useDec11Numbers() {
        Turret.CENTER_POSITION = 0.462;
        Turret.DEG_PER_POSITION = 90 / 0.186;
        Turret.REVERSED = false;
        Turret.TURRET2_OFFSET = 0.015;
        Turret.TURRET2_REVERSED = true;
        Turret.MIN_SERVO_POSITION = 0;
        Turret.MAX_SERVO_POSITION = 0.98;
        Turret.FREE_MIN_POSITION = 0;
        Turret.FREE_MAX_POSITION = 1;
    }

    /** Simple numbers for the tests that check the math, not the robot. */
    private static void useSimpleNumbers() {
        Turret.CENTER_POSITION = 0.5;
        Turret.DEG_PER_POSITION = 300;
        Turret.REVERSED = false;
        Turret.TURRET2_OFFSET = 0;
        Turret.TURRET2_REVERSED = false;
        Turret.MIN_SERVO_POSITION = 0;
        Turret.MAX_SERVO_POSITION = 1;
        Turret.FREE_MIN_POSITION = 0;
        Turret.FREE_MAX_POSITION = 1;
    }

    @Test
    public void allFiveMeasuredPointsMatch() {
        useDec11Numbers();
        for (double[] point : MEASURED) {
            assertEquals("position for " + point[0], point[1], Turret.positionFor(point[0]), FIT_POSITION);
            assertEquals("angle for " + point[1], point[0], Turret.angleFor(point[1]), FIT_DEG);
        }
    }

    @Test
    public void limitsComeFromTheServoSafeRange() {
        useDec11Numbers();
        // turret2 = 1 - p + 0.015 <= 0.98 means p >= 0.035; turret <= 0.98 means p <= 0.98.
        assertEquals(0.035, Turret.minPosition(), EPS);
        assertEquals(0.98, Turret.maxPosition(), EPS);
        assertEquals(-206.61, Turret.minDeg(), 0.01);
        assertEquals(250.65, Turret.maxDeg(), 0.01);
        assertTrue(Turret.turret2Position(Turret.positionFor(Turret.minDeg())) <= 0.98 + EPS);
        assertTrue(Turret.turret2Position(Turret.positionFor(Turret.maxDeg())) <= 0.98 + EPS);
    }

    @Test
    public void theRobotsNumbersReachEveryAimWithBothServosSafe() {
        double low = Turret.MIN_SERVO_POSITION;
        double high = Turret.MAX_SERVO_POSITION;
        // With a full turn of travel every aim has to be reachable. With less (FREE_MIN_POSITION or
        // FREE_MAX_POSITION set for a tight turret) some aims are in the gap: the rest must still be safe.
        boolean fullTurn = Turret.maxDeg() - Turret.minDeg() >= 360;
        for (int aim = -180; aim <= 180; aim++) {
            double angle = Turret.reachableAngle(aim, 0);
            if (!fullTurn && Double.isNaN(angle)) continue;
            assertFalse("aim " + aim, Double.isNaN(angle));
            assertTrue("aim " + aim, angle >= Turret.minDeg() - EPS && angle <= Turret.maxDeg() + EPS);
            double turret = Turret.positionFor(angle);
            double turret2 = Turret.turret2Position(turret);
            assertTrue("turret at aim " + aim, turret >= low - EPS && turret <= high + EPS);
            assertTrue("turret2 at aim " + aim, turret2 >= low - EPS && turret2 <= high + EPS);
            // Not clipped: the position really points at the aim.
            assertEquals("aim " + aim, angle, Turret.angleFor(turret), MEASURED_EPS);
        }
    }

    @Test
    public void theRobotsNumbersKeepTheFrontInsideTheTravel() {
        assertFalse(Double.isNaN(Turret.roomAroundFrontDeg()));
    }

    @Test
    public void roomAroundTheFrontIsTheSmallerSideOfTheBestWayRound() {
        useDec11Numbers();
        // The front in the middle of the travel: 206.6 degrees one way, 250.6 the other.
        assertEquals(206.61, Turret.roomAroundFrontDeg(), 0.01);
        // The front half a turn lower (Dec 12 2026): the travel is -19.4 to 435.5. Aimed at 0 there
        // are 19.4 degrees one way; aimed at 360, 75.5 the other way, and that is the most there is.
        Turret.CENTER_POSITION = 0.08;
        Turret.TURRET2_OFFSET = 0.02;
        assertEquals(-19.35, Turret.minDeg(), 0.01);
        assertEquals(435.48, Turret.maxDeg(), 0.01);
        assertEquals(75.48, Turret.roomAroundFrontDeg(), 0.01);
    }

    @Test
    public void noRoomAroundAFrontOutsideTheTravel() {
        useSimpleNumbers();
        // Positions 0.6 to 0.9 are 30 to 120 degrees: the front is not in there.
        Turret.MIN_SERVO_POSITION = 0.6;
        Turret.MAX_SERVO_POSITION = 0.9;
        assertTrue(Double.isNaN(Turret.roomAroundFrontDeg()));
    }

    @Test
    public void theSameServoTypeOnBothPortsIsFine() {
        assertNull(Turret.pulseRangeProblem(new double[]{500, 2500}, new double[]{500, 2500}));
        // A servo that can't say its range (a fake one in the sim) is not a problem.
        assertNull(Turret.pulseRangeProblem(null, new double[]{500, 2500}));
    }

    @Test
    public void twoServoTypesMakeTheSamePositionTwoAngles() {
        double[] one = {500, 2500};
        double[] two = {600, 2400};
        String problem = Turret.pulseRangeProblem(one, two);
        assertNotNull(problem);
        assertTrue(problem, problem.contains("500 to 2500") && problem.contains("600 to 2400"));
        // Both agree in the middle and drift apart toward the ends: 80 us at position 0.9.
        assertEquals(0, Turret.pulseUs(one, 0.5) - Turret.pulseUs(two, 0.5), EPS);
        assertEquals(80, Turret.pulseUs(one, 0.9) - Turret.pulseUs(two, 0.9), 1e-6);
    }

    @Test
    public void aFreeLimitCutsOneEndOnly() {
        useDec11Numbers();
        // The turret gets tight past raw 0.70: the high end stops there, the low end stays where it was.
        Turret.FREE_MAX_POSITION = 0.70;
        assertEquals(0.035, Turret.minPosition(), EPS);
        assertEquals(0.70, Turret.maxPosition(), EPS);
        assertEquals(-206.61, Turret.minDeg(), 0.01);
        assertEquals(115.16, Turret.maxDeg(), 0.01);
        // Right is still there. 150 (back left) is in the gap now, either way round.
        assertEquals(-100, Turret.reachableAngle(-100, 0), EPS);
        assertTrue(Double.isNaN(Turret.reachableAngle(150, 0)));
        // MAX_SERVO_POSITION at the same number cuts the low end too, since turret2 is mirrored.
        Turret.FREE_MAX_POSITION = 1;
        Turret.MAX_SERVO_POSITION = 0.70;
        assertEquals(0.315, Turret.minPosition(), EPS);
    }

    @Test
    public void freeLimitsNeverWidenTheSafeRange() {
        useDec11Numbers();
        Turret.FREE_MIN_POSITION = -1;
        Turret.FREE_MAX_POSITION = 2;
        assertEquals(0.035, Turret.minPosition(), EPS);
        assertEquals(0.98, Turret.maxPosition(), EPS);
        // A NaN (bad Panels value) is no limit either.
        Turret.FREE_MIN_POSITION = Double.NaN;
        Turret.FREE_MAX_POSITION = Double.NaN;
        assertEquals(0.035, Turret.minPosition(), EPS);
        assertEquals(0.98, Turret.maxPosition(), EPS);
    }

    @Test
    public void freeLimitsTheWrongWayRoundHoldOnePosition() {
        useDec11Numbers();
        Turret.FREE_MIN_POSITION = 0.8;
        Turret.FREE_MAX_POSITION = 0.2;
        assertEquals(0.8, Turret.minPosition(), EPS);
        assertEquals(0.8, Turret.maxPosition(), EPS);
        assertEquals(0.8, Turret.positionFor(0), EPS);
    }

    @Test
    public void twoServosOnOnePortPairShareItsSupply() {
        // The pairs are ports 0-1, 2-3 and 4-5.
        assertNotNull(Turret.portProblem(true, 0, 1));
        assertNotNull(Turret.portProblem(true, 5, 4));
        String problem = Turret.portProblem(true, 2, 3);
        assertTrue(problem, problem.contains("port 2") && problem.contains("port 3"));
    }

    @Test
    public void differentPortPairsOrHubsAreFine() {
        assertNull(Turret.portProblem(true, 1, 2));
        assertNull(Turret.portProblem(true, 0, 5));
        // Each hub has its own supply.
        assertNull(Turret.portProblem(false, 0, 1));
        // Servos that can't say their port (the sim's fake ones) are not a problem.
        assertNull(Turret.portProblem(true, 0, 0));
        assertNull(Turret.portProblem(true, -1, 0));
    }

    @Test
    public void aServoThatIsOffIsNamed() {
        Turret.TURRET1_ON = true;
        Turret.TURRET2_ON = true;
        assertNull(Turret.servosOffProblem());
        Turret.TURRET2_ON = false;
        assertTrue(Turret.servosOffProblem().contains("turret2 is off"));
        Turret.TURRET1_ON = false;
        assertTrue(Turret.servosOffProblem().contains("both servos are off"));
        Turret.TURRET2_ON = true;
        assertTrue(Turret.servosOffProblem().contains("turret is off"));
    }

    @Test
    public void rightIsMinusNinetyOnly() {
        useDec11Numbers();
        // 270 is past the high limit (about 250.6), so right can only be -90: position near 0.27.
        assertEquals(-90, Turret.reachableAngle(-90, 0), EPS);
        assertEquals(0.27, Turret.positionFor(Turret.reachableAngle(-90, 0)), FIT_POSITION);
        assertEquals(-90, Turret.reachableAngle(-90, 240), EPS);
    }

    @Test
    public void inTheOverlapItPicksTheNearerWay() {
        useDec11Numbers();
        // -160 is also reachable as 200.
        assertEquals(200, Turret.reachableAngle(-160, 240), EPS);
        assertEquals(-160, Turret.reachableAngle(-160, -150), EPS);
        assertEquals(-30, Turret.reachableAngle(-30, 0), EPS);
        assertEquals(-200, Turret.reachableAngle(160, -190), EPS);
    }

    @Test
    public void lessThanATurnLeavesAGap() {
        useDec11Numbers();
        // 0.6 limits both servos, and turret2 is mirrored: turret2 <= 0.6 means turret >= 0.415.
        // That leaves 0.415..0.6, about -22.7 to 66.8 degrees.
        Turret.MAX_SERVO_POSITION = 0.6;
        assertEquals(0.415, Turret.minPosition(), EPS);
        assertEquals(0.6, Turret.maxPosition(), EPS);
        assertEquals(30, Turret.reachableAngle(30, 0), EPS);
        assertEquals(-10, Turret.reachableAngle(-10, 0), EPS);
        assertTrue(Double.isNaN(Turret.reachableAngle(180, 0)));
        assertEquals(Turret.maxDeg(), Turret.nearestLimit(90), EPS);
        assertEquals(Turret.minDeg(), Turret.nearestLimit(-100), EPS);
    }

    @Test
    public void aGapAimWaitsAtTheNearestLimit() {
        useSimpleNumbers();
        Turret.MIN_SERVO_POSITION = 0.2;
        Turret.MAX_SERVO_POSITION = 0.8;
        // Limits -90 and 90: 170 is nearer 90, -120 nearer -90.
        assertEquals(-90, Turret.minDeg(), EPS);
        assertEquals(90, Turret.maxDeg(), EPS);
        assertTrue(Double.isNaN(Turret.reachableAngle(170, 0)));
        assertEquals(90, Turret.nearestLimit(170), EPS);
        assertEquals(-90, Turret.nearestLimit(-120), EPS);
        assertEquals(0.8, Turret.positionFor(1000), EPS);
        assertEquals(0.2, Turret.positionFor(-1000), EPS);
    }

    @Test
    public void reversedFlipsTheLimits() {
        useSimpleNumbers();
        Turret.MIN_SERVO_POSITION = 0.2;
        Turret.MAX_SERVO_POSITION = 0.9;
        Turret.REVERSED = true;
        // Positions 0.2..0.9 now mean 90..-120 degrees.
        assertEquals(-120, Turret.minDeg(), EPS);
        assertEquals(90, Turret.maxDeg(), EPS);
        assertEquals(0.2, Turret.positionFor(90), EPS);
    }

    @Test
    public void turret2GetsTheSamePositionPlusItsOffset() {
        useSimpleNumbers();
        Turret.TURRET2_OFFSET = 0.02;
        assertEquals(0.72, Turret.turret2Position(0.7), EPS);
    }

    @Test
    public void reversedTurret2IsMirroredThenOffset() {
        useSimpleNumbers();
        Turret.TURRET2_REVERSED = true;
        assertEquals(0.3, Turret.turret2Position(0.7), EPS);
        assertEquals(0.5, Turret.turret2Position(0.5), EPS);
        Turret.TURRET2_OFFSET = 0.02;
        assertEquals(0.32, Turret.turret2Position(0.7), EPS);
        // Still clipped to the safe range.
        Turret.MAX_SERVO_POSITION = 0.98;
        assertEquals(0.98, Turret.turret2Position(0.0), EPS);
    }

    @Test
    public void positionFollowsTheAngleAndClips() {
        useSimpleNumbers();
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
        useSimpleNumbers();
        assertEquals(45, Turret.angleFor(Turret.positionFor(45)), EPS);
        Turret.REVERSED = true;
        assertEquals(-60, Turret.angleFor(Turret.positionFor(-60)), EPS);
    }

    /** The numbers in the code now (Dec 12 2026): travel about -19.4 to +435.5 degrees. */
    private static void useRobotNumbers() {
        Turret.CENTER_POSITION = 0.08;
        Turret.DEG_PER_POSITION = 90 / 0.186;
        Turret.REVERSED = false;
        Turret.TURRET2_OFFSET = 0.02;
        Turret.TURRET2_REVERSED = true;
        Turret.MIN_SERVO_POSITION = 0;
        Turret.MAX_SERVO_POSITION = 0.98;
    }

    @Test
    public void backArcUsesOneCopyOfTheBack() {
        useRobotNumbers();
        // Servo 0.1 is straight back: about +9.7 degrees. One turn on is 369.7 (servo 0.84).
        double back = Turret.angleFor(0.1);
        double[] window = Turret.arcWindow(back, 90);
        // The low copy loses 61 degrees to the travel's end, the high copy 24: the high copy wins.
        assertEquals(back + 360 - 90, window[0], 1e-6);
        assertEquals(Turret.maxDeg(), window[1], 1e-6);
        assertTrue(window[1] - window[0] > 150);
    }

    @Test
    public void backArcNeverGoesThroughTheFront() {
        useRobotNumbers();
        double back = Turret.angleFor(0.1);
        double[] w = Turret.arcWindow(back, 90);
        // Every aim that points inside the arc is the one angle in the window, whichever side it is on.
        for (double aim = -179; aim <= 180; aim += 5) {
            double r = Turret.reachableAngle(aim, w[0], w[0], w[1]);
            if (!Double.isNaN(r)) {
                assertTrue(r >= w[0] - EPS && r <= w[1] + EPS);
                // The position sent is on the same side of the front (servo 0.47 +- 0.1) as the back.
                double position = Turret.positionFor(r);
                assertTrue("aim " + aim + " goes to servo " + position, position > 0.6 || position < 0.3);
            }
        }
        // Straight ahead (servo 0.47 is -0.39*484 = about 188 from the back) is out.
        assertTrue(Double.isNaN(Turret.reachableAngle(Angles.wrapDegrees(Turret.angleFor(0.47)), w[0], w[0], w[1])));
    }

    @Test
    public void noArcIsTheOldRule() {
        useDec11Numbers();
        for (double aim = -180; aim <= 180; aim += 15) {
            assertEquals(Turret.reachableAngle(aim, 20), Turret.reachableAngle(aim, 20, Double.NaN, Double.NaN), EPS);
        }
        assertEquals(Turret.nearestLimit(300), Turret.nearestLimit(300, Double.NaN, Double.NaN), EPS);
        assertTrue(Turret.arcWindow(Double.NaN, 90) == null);
        assertTrue(Turret.arcWindow(180, 180) == null);
    }

    @Test
    public void aimOutsideTheArcGoesToTheNearerEnd() {
        // A window of 270 to 435 (the 0.84 copy): an aim at 250 is nearer the low end, 40 the high end.
        assertEquals(270, Turret.nearestLimit(-110, 270, 435), EPS);
        assertEquals(435, Turret.nearestLimit(70, 270, 435), EPS);
    }
}
