package org.firstinspires.ftc.teamcode.opmodes.test;

import org.firstinspires.ftc.teamcode.robot.hardware.VoltageCache;

/**
 * Measures transfer2's feedforward on the robot, for Shooter Test (Options). It steps the motor
 * open loop through POWERS, holding each HOLD_S seconds, and reads the speed it settles at.
 *
 * Feedforward: the steady power at each speed is a straight line, power = kF + kV x RPM (power
 * taken at the nominal battery, VoltageCache.NOMINAL_VOLTS, so it matches Transfer's
 * compensation). A least-squares line through the steps gives kV (its slope) and kF (where it
 * crosses 0 RPM).
 *
 * Lag: the first step starts from rest, so the time it takes to reach 63 % of its steady speed is
 * the wheel's time constant tau, with the hub's 50 ms speed window included.
 *
 * kP is a rule of thumb, not a measurement: the loop gain kP / kV is set so the loop's response
 * (1 + kP / kV) / tau stays near 8 rad/s, well under what the hub's late speed reading can hold
 * without ringing, and kept between 0.25 and 4 times kV. Raise or lower it by hand after.
 * kI stays 0.
 *
 * Needs no balls in the rail and the wheel off: at the top power transfer2 would throw one.
 */
final class Transfer2Autotune {
    static final double[] POWERS = {0.3, 0.45, 0.6, 0.75, 0.9};
    static final double HOLD_S = 1.2;
    /** The last this-many seconds of each step are averaged for its speed. */
    static final double AVERAGE_S = 0.4;
    /** A step slower than this didn't turn: dead or backward encoder, or a wrong direction. */
    static final double MIN_RPM = 150;
    static final double TARGET_RESPONSE_RAD_PER_S = 8;

    private int step = -1;
    private double stepStart = 0;
    private double sumRpm, sumVolts;
    private int count;
    private final double[] stepRpm = new double[POWERS.length];
    private final double[] stepPower = new double[POWERS.length];
    private double[] firstTimes = new double[0];
    private double[] firstRpms = new double[0];
    private int firstCount = 0;

    private boolean done = false;
    String problem = null;
    double kf, kv, kp, tau;

    boolean running() {
        return step >= 0 && !done;
    }

    boolean done() {
        return done;
    }

    int stepNumber() {
        return step + 1;
    }

    void start(double now) {
        step = 0;
        stepStart = now;
        done = false;
        problem = null;
        sumRpm = sumVolts = 0;
        count = 0;
        firstTimes = new double[4000];
        firstRpms = new double[4000];
        firstCount = 0;
    }

    void cancel() {
        step = -1;
        done = false;
    }

    /** Call every loop while running. Returns the raw power to send now (0 once done). */
    double update(double now, double rpm, double volts) {
        if (!running()) return 0;
        double into = now - stepStart;
        if (step == 0 && firstCount < firstTimes.length) {
            firstTimes[firstCount] = into;
            firstRpms[firstCount] = rpm;
            firstCount++;
        }
        if (into >= HOLD_S - AVERAGE_S) {
            sumRpm += rpm;
            sumVolts += volts;
            count++;
        }
        if (into >= HOLD_S) {
            stepRpm[step] = count > 0 ? sumRpm / count : 0;
            stepPower[step] = POWERS[step] * (count > 0 ? sumVolts / count : VoltageCache.NOMINAL_VOLTS) / VoltageCache.NOMINAL_VOLTS;
            step++;
            stepStart = now;
            sumRpm = sumVolts = 0;
            count = 0;
            if (step >= POWERS.length) {
                finish();
                return 0;
            }
        }
        return POWERS[step];
    }

    private void finish() {
        done = true;
        if (stepRpm[0] < MIN_RPM) {
            problem = String.format("The first step only reached %.0f RPM at %.2f power: it didn't turn, or the RPM reads the wrong way. Check the encoder cable, Transfer.REVERSED_2 and T2_ENCODER_REVERSED.", stepRpm[0], POWERS[0]);
            return;
        }
        double meanR = 0, meanP = 0;
        for (int i = 0; i < POWERS.length; i++) {
            meanR += stepRpm[i];
            meanP += stepPower[i];
        }
        meanR /= POWERS.length;
        meanP /= POWERS.length;
        double cov = 0, var = 0;
        for (int i = 0; i < POWERS.length; i++) {
            cov += (stepRpm[i] - meanR) * (stepPower[i] - meanP);
            var += (stepRpm[i] - meanR) * (stepRpm[i] - meanR);
        }
        if (var < 1e-6 || cov <= 0) {
            problem = "The speed did not rise with power, so there is no line to fit. Check the encoder.";
            return;
        }
        kv = cov / var;
        kf = meanP - kv * meanR;
        // Lag: the first time the first step reaches 63 % of where it settled.
        double goal = 0.632 * stepRpm[0];
        tau = HOLD_S;
        for (int i = 0; i < firstCount; i++) {
            if (firstRpms[i] >= goal) {
                tau = firstTimes[i];
                break;
            }
        }
        double loopGain = Math.max(0.25, Math.min(4, TARGET_RESPONSE_RAD_PER_S * tau - 1));
        kp = kv * loopGain;
    }

    /** The speed step i settled at, for the laptop. */
    double stepRpm(int i) {
        return stepRpm[i];
    }

    /** One line per step, for the screen. */
    String steps() {
        StringBuilder text = new StringBuilder();
        for (int i = 0; i < POWERS.length; i++) {
            if (i > 0) text.append(", ");
            text.append(String.format("%.2f: %.0f RPM", POWERS[i], stepRpm[i]));
        }
        return text.toString();
    }
}
