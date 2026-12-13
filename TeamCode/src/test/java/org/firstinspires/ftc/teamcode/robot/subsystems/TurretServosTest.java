package org.firstinspires.ftc.teamcode.robot.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.robot.hardware.HardwareNames;
import org.horizon36596.simloop.fakehardware.FakeHardwareMap;
import org.horizon36596.simloop.fakehardware.FakeServo;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/**
 * Turret on the sim's fake servos: what each servo is really sent, with one servo off
 * (TURRET1_ON, TURRET2_ON) and with the travel cut (FREE_MAX_POSITION). The numbers are
 * simple ones the tests set themselves, and every number is put back afterwards.
 */
public class TurretServosTest {
    private static final double EPS = 1e-9;

    private double center, degPerPosition, turret2Offset, minServo, maxServo, freeMin, freeMax;
    private boolean reversed, turret2Reversed, turret1On, turret2On;
    private FakeServo servo1, servo2;
    private Turret turret;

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

        // Position 0.5 is the front, 0.1 of position is 30 degrees, turret2 is mirrored.
        Turret.CENTER_POSITION = 0.5;
        Turret.DEG_PER_POSITION = 300;
        Turret.REVERSED = false;
        Turret.TURRET2_OFFSET = 0.02;
        Turret.TURRET2_REVERSED = true;
        Turret.MIN_SERVO_POSITION = 0;
        Turret.MAX_SERVO_POSITION = 0.98;
        Turret.FREE_MIN_POSITION = 0;
        Turret.FREE_MAX_POSITION = 1;
        Turret.TURRET1_ON = true;
        Turret.TURRET2_ON = true;

        FakeHardwareMap hardwareMap = new FakeHardwareMap();
        servo1 = new FakeServo();
        servo2 = new FakeServo();
        hardwareMap.register(HardwareNames.TURRET_1, servo1);
        hardwareMap.register(HardwareNames.TURRET_2, servo2);
        turret = new Turret(hardwareMap);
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

    @Test
    public void bothServosGetThePositionTurret2Mirrored() {
        turret.setTestPosition(0.3);
        turret.update();
        assertEquals(0.3, servo1.getPosition(), EPS);
        assertEquals(0.72, servo2.getPosition(), EPS);
        // The fake servos can't say their port, so no port warning in the sim.
        assertEquals(null, turret.portProblem());
    }

    @Test
    public void aServoThatIsOffGetsNoSignalAndNoWrites() {
        turret.setTestPosition(0.3);
        turret.update();
        Turret.TURRET2_ON = false;
        turret.setTestPosition(0.6);
        turret.update();
        assertEquals(0.6, servo1.getPosition(), EPS);
        assertFalse(servo2.isPwmEnabled());
        // Still the position from before it went off: a write would turn its signal back on.
        assertEquals(0.72, servo2.getPosition(), EPS);

        // Back on: the signal returns and it is sent to where the turret is now.
        Turret.TURRET2_ON = true;
        turret.update();
        assertTrue(servo2.isPwmEnabled());
        assertEquals(0.42, servo2.getPosition(), EPS);
    }

    @Test
    public void theSwitchesWorkWhileAimingToo() {
        // What TeleOp and auto do: no test position, just an angle.
        Turret.TURRET1_ON = false;
        turret.setTargetDeg(30);
        turret.update();
        assertFalse(servo1.isPwmEnabled());
        // 30 degrees is position 0.6, so turret2 (mirrored, plus its offset) gets 0.42.
        assertEquals(0.42, servo2.getPosition(), EPS);
        assertTrue(servo2.isPwmEnabled());
    }

    @Test
    public void aFreeLimitHoldsRawModeAndAimingBack() {
        Turret.FREE_MAX_POSITION = 0.7;
        turret.setTestPosition(0.9);
        turret.update();
        assertEquals(0.7, servo1.getPosition(), EPS);

        // Aiming: 120 degrees would be position 0.9. The turret waits at the limit and says it can't reach.
        turret.setTestPosition(null);
        turret.setTargetDeg(120);
        turret.update();
        assertEquals(0.7, servo1.getPosition(), EPS);
        assertFalse(turret.canReach());
        // 30 degrees (position 0.6) is still fine.
        turret.setTargetDeg(30);
        turret.update();
        assertEquals(0.6, servo1.getPosition(), EPS);
        assertTrue(turret.canReach());
    }
}
