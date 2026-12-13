package org.firstinspires.ftc.teamcode.opmodes.test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class Transfer2AutotuneTest {
    /** Runs the autotune against a first-order wheel: power = kf0 + kv0 x rpm at the battery's nominal volts, lag tau0. */
    private static Transfer2Autotune run(double kf0, double kv0, double tau0, double volts, double encoderSign) {
        Transfer2Autotune tune = new Transfer2Autotune();
        double dt = 0.02, now = 0, rpm = 0, power = 0;
        tune.start(now);
        for (int i = 0; i < 2000 && !tune.done(); i++) {
            power = tune.update(now, encoderSign * rpm, volts);
            double effective = power * volts / 12;
            double steady = Math.max(0, (effective - kf0) / kv0);
            rpm += (steady - rpm) * dt / tau0;
            now += dt;
        }
        return tune;
    }

    @Test
    public void findsTheLineAndTheLag() {
        Transfer2Autotune tune = run(0.05, 0.00018, 0.1, 12, 1);
        assertTrue(tune.done());
        assertNull(tune.problem, tune.problem);
        assertEquals(0.05, tune.kf, 0.01);
        assertEquals(0.00018, tune.kv, 0.00002);
        assertEquals(0.1, tune.tau, 0.06);
        assertTrue(tune.kp >= 0.25 * tune.kv - 1e-12 && tune.kp <= 4 * tune.kv + 1e-12);
    }

    @Test
    public void aLowBatteryDoesNotChangeTheNominalNumbers() {
        Transfer2Autotune tune = run(0.05, 0.00018, 0.1, 11, 1);
        assertNull(tune.problem, tune.problem);
        assertEquals(0.05, tune.kf, 0.015);
        assertEquals(0.00018, tune.kv, 0.00002);
    }

    @Test
    public void aDeadOrBackwardEncoderIsReported() {
        Transfer2Autotune tune = run(0.05, 0.00018, 0.1, 12, 0);
        assertTrue(tune.done());
        assertNotNull(tune.problem);
        Transfer2Autotune backward = run(0.05, 0.00018, 0.1, 12, -1);
        assertNotNull(backward.problem);
    }

    @Test
    public void givesPowerOnlyWhileRunning() {
        Transfer2Autotune tune = new Transfer2Autotune();
        assertEquals(0, tune.update(0, 500, 12), 0);
        tune.start(0);
        assertEquals(Transfer2Autotune.POWERS[0], tune.update(0.1, 0, 12), 0);
        tune.cancel();
        assertEquals(0, tune.update(0.2, 0, 12), 0);
    }
}
