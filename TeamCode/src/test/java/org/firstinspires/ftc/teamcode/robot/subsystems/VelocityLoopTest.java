package org.firstinspires.ftc.teamcode.robot.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class VelocityLoopTest {
    private static final double KF = 0.03, KV = 0.0002, KP = 0.0008, KI = 0.002;

    @Test
    public void zeroOrNegativeTargetGivesZeroPower() {
        VelocityLoop loop = new VelocityLoop();
        assertEquals(0, loop.power(0, 500, 0.02, 1, KF, KV, KP, KI), 1e-9);
        assertEquals(0, loop.power(-100, 500, 0.02, 1, KF, KV, KP, KI), 1e-9);
    }

    @Test
    public void onTargetGivesFeedforwardOnly() {
        VelocityLoop loop = new VelocityLoop();
        assertEquals(KF + KV * 4000, loop.power(4000, 4000, 0.02, 1, KF, KV, KP, 0), 1e-9);
    }

    @Test
    public void errorAddsPAndVoltageScalesIt() {
        VelocityLoop loop = new VelocityLoop();
        double base = KF + KV * 2000 + KP * 200;
        assertEquals(base, loop.power(2000, 1800, 0.02, 1, KF, KV, KP, 0), 1e-9);
        assertEquals(base * 1.2, loop.power(2000, 1800, 0.02, 1.2, KF, KV, KP, 0), 1e-9);
    }

    @Test
    public void powerStaysBetweenZeroAndOne() {
        VelocityLoop loop = new VelocityLoop();
        assertEquals(1, loop.power(6000, 0, 0.02, 1, KF, 0.001, 0.01, 0), 1e-9);
        // Far over target: the P part pulls under 0, but this loop never drives backward.
        assertEquals(0, loop.power(100, 6000, 0.02, 1, 0, 0, 0.01, 0), 1e-9);
    }

    @Test
    public void integralClearsASteadyMissAndStopsAtTheLimit() {
        VelocityLoop loop = new VelocityLoop();
        double first = loop.power(4000, 3900, 0.05, 1, KF, KV, KP, KI);
        double later = first;
        for (int i = 0; i < 20; i++) later = loop.power(4000, 3900, 0.05, 1, KF, KV, KP, KI);
        assertTrue("I part should add power over time", later > first);
        // At full power with the wheel still short, the integral must not wind up: once the wheel catches up the power comes down fast.
        VelocityLoop capped = new VelocityLoop();
        for (int i = 0; i < 200; i++) capped.power(6000, 0, 0.05, 1, KF, 0.001, 0.01, KI);
        assertTrue(capped.power(1000, 1000, 0.05, 1, KF, KV, KP, KI) < 0.5);
    }

    @Test
    public void nanGivesZero() {
        VelocityLoop loop = new VelocityLoop();
        assertEquals(0, loop.power(4000, Double.NaN, 0.02, 1, KF, KV, KP, KI), 1e-9);
        // And the loop works again afterwards.
        assertTrue(loop.power(4000, 3900, 0.02, 1, KF, KV, KP, KI) > 0);
    }
}
