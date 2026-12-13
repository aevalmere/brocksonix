package org.firstinspires.ftc.teamcode.robot.subsystems;

/**
 * The power a small wheel needs to hold a speed (transfer2): kF + kV x target, plus kP x error and
 * kI x the error added up over time, times a battery factor, kept from 0 to 1. The same idea as
 * Shooter's controller, without the slide, the brake, kD or kA: transfer2 is light and runs
 * only forward in closed loop (its backward hold is plain open-loop power). The integral stops
 * growing while the power is already at a limit, and is cleared when the target is 0.
 */
public final class VelocityLoop {
    /** A long loop (a hiccup) must not add a big chunk to the integral at once. */
    private static final double MAX_DT = 0.1;

    private double integral = 0;

    public void reset() {
        integral = 0;
    }

    /** Power 0 to 1 for a target RPM (positive only; 0 or less gives 0). compensation is VoltageCache.compensation(), or 1. */
    public double power(double target, double rpm, double dt, double compensation,
                        double kf, double kv, double kp, double ki) {
        if (!(target > 0)) {
            integral = 0;
            return 0;
        }
        double error = target - rpm;
        double rest = (kf + kv * target + kp * error) * compensation;
        double before = rest + ki * integral * compensation;
        // Anti-windup: at a limit in the direction the error pushes, add up no more.
        boolean atLimit = (before >= 1 && error > 0) || (before <= 0 && error < 0);
        if (!atLimit && dt > 0) integral += error * Math.min(dt, MAX_DT);
        if (ki > 0) integral = Math.max(-1 / ki, Math.min(1 / ki, integral));
        else integral = 0;
        double result = rest + ki * integral * compensation;
        // A bad Panels value (NaN) must not stay in the integral or reach the motor.
        if (Double.isNaN(integral)) integral = 0;
        if (Double.isNaN(result)) return 0;
        return Math.max(0, Math.min(1, result));
    }
}
