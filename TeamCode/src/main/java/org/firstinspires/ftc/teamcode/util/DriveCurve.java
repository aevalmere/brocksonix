package org.firstinspires.ftc.teamcode.util;

/**
 * Stick shaping: small stick movements give fine control, full stick still
 * gives full speed.
 *
 * 1. Deadband: anything under it counts as 0, and the rest of the stick is
 *    stretched so the output starts from 0 right past the deadband (no jump).
 * 2. Cubic blend: out = w * x³ + (1 - w) * x. w = 0 is a straight line,
 *    w = 1 is a full cube. Most teams land around 0.5 to 0.8.
 */
public final class DriveCurve {
    private DriveCurve() {}

    public static double shape(double stick, double deadband, double cubicWeight) {
        double magnitude = Math.min(Math.abs(stick), 1);
        if (magnitude <= deadband) return 0;
        double x = (magnitude - deadband) / (1 - deadband);
        double shaped = cubicWeight * x * x * x + (1 - cubicWeight) * x;
        return Math.copySign(shaped, stick);
    }

    /**
     * The stick reading that shape() turns into output, so shape(stickFor(out, d, w), d, w) is out.
     * Remote Tune's spin sends a turn power through the sticks' own path with it. Found by halving
     * (there is no neat formula for the cubic's inverse); shape() only climbs, so halving finds it.
     */
    public static double stickFor(double output, double deadband, double cubicWeight) {
        double target = Math.min(Math.abs(output), 1);
        if (target == 0) return 0;
        double low = deadband;
        double high = 1;
        for (int i = 0; i < 50; i++) {
            double middle = (low + high) / 2;
            if (shape(middle, deadband, cubicWeight) < target) low = middle;
            else high = middle;
        }
        return Math.copySign(high, output);
    }
}
