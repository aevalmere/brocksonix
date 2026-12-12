package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;

/**
 * One ForesightTuner result as plain numbers, plus the battery voltage it was tuned at.
 *
 * A robot drives and brakes harder on a full battery than on a tired one, so one tune is only
 * right at one voltage. Constants keeps three tunes (low, full and fresh battery) and between()
 * blends the two on either side of the battery voltage, read once when the Follower is built (at init). It is not
 * re-blended during the OpMode: Foresight reads some of its settings (like the natural
 * deceleration) only when it is built, so changing them later would only half take.
 *
 * To copy a ForesightTuner printout in, match each printed line to the field with the same
 * name (the comment on each field shows which).
 */
public class ForesightTune {
    /** Battery voltage at rest, just before the tune, the way create() reads it at init. */
    public final double volts;

    // Controller.proportional(...) values. "Primary" is used past 2.5 in. of error, "secondary" under it.
    public double primaryForwardP;          // primaryTranslationalForward
    public double secondaryForwardP;        // secondaryTranslationalForward
    public double primaryStrafeP;           // primaryTranslationalLateral
    public double secondaryStrafeP;         // secondaryTranslationalLateral
    public double coastF;                   // c.coast, proportionalFeedforward
    public double brakeF;                   // c.brake, proportionalFeedforward
    public double headingP;                 // c.headingFeedback
    public double headingBrakeA;            // c.headingBrakeCoefficients, first number
    public double headingBrakeB;            // c.headingBrakeCoefficients, second number
    public double linearBrakeForward;       // c.linearBrakeCoefficients, first number
    public double linearBrakeStrafe;        // c.linearBrakeCoefficients, second number
    public double quadraticBrakeForward;    // c.quadraticBrakeCoefficients, first number
    public double quadraticBrakeStrafe;     // c.quadraticBrakeCoefficients, second number
    public double maxForwardVelocity;       // c.maxAchievableForwardVelocity
    public double maxStrafeVelocity;        // c.maxAchievableStrafeVelocity
    public double naturalForwardDeceleration;
    public double naturalStrafeDeceleration;

    /** Where the translational controllers switch from secondary to primary, inches. The tuner always prints 2.5. */
    public static final double PRIMARY_ABOVE_IN = 2.5;

    public ForesightTune(double volts) {
        this.volts = volts;
    }

    /**
     * The tune for this battery voltage: low at or below low.volts, full at or above
     * full.volts, a straight-line blend between. Full may be null (not tuned yet): then
     * it is low alone. An unknown voltage (NaN) gets full, or low if there is no full.
     */
    public static ForesightTune between(ForesightTune low, ForesightTune full, double volts) {
        if (full == null) return low;
        if (Double.isNaN(volts)) return full;
        double t = (volts - low.volts) / (full.volts - low.volts);
        t = Math.max(0, Math.min(1, t));

        ForesightTune m = new ForesightTune(volts);
        m.primaryForwardP = blend(low.primaryForwardP, full.primaryForwardP, t);
        m.secondaryForwardP = blend(low.secondaryForwardP, full.secondaryForwardP, t);
        m.primaryStrafeP = blend(low.primaryStrafeP, full.primaryStrafeP, t);
        m.secondaryStrafeP = blend(low.secondaryStrafeP, full.secondaryStrafeP, t);
        m.coastF = blend(low.coastF, full.coastF, t);
        m.brakeF = blend(low.brakeF, full.brakeF, t);
        m.headingP = blend(low.headingP, full.headingP, t);
        m.headingBrakeA = blend(low.headingBrakeA, full.headingBrakeA, t);
        m.headingBrakeB = blend(low.headingBrakeB, full.headingBrakeB, t);
        m.linearBrakeForward = blend(low.linearBrakeForward, full.linearBrakeForward, t);
        m.linearBrakeStrafe = blend(low.linearBrakeStrafe, full.linearBrakeStrafe, t);
        m.quadraticBrakeForward = blend(low.quadraticBrakeForward, full.quadraticBrakeForward, t);
        m.quadraticBrakeStrafe = blend(low.quadraticBrakeStrafe, full.quadraticBrakeStrafe, t);
        m.maxForwardVelocity = blend(low.maxForwardVelocity, full.maxForwardVelocity, t);
        m.maxStrafeVelocity = blend(low.maxStrafeVelocity, full.maxStrafeVelocity, t);
        m.naturalForwardDeceleration = blend(low.naturalForwardDeceleration, full.naturalForwardDeceleration, t);
        m.naturalStrafeDeceleration = blend(low.naturalStrafeDeceleration, full.naturalStrafeDeceleration, t);
        return m;
    }

    private static double blend(double low, double full, double t) {
        return low + (full - low) * t;
    }

    /** A new ForesightConfig every call (see Constants.foresightConfig() for why). */
    public ForesightConfig toConfig() {
        return new ForesightConfig(c -> {
            c.forwardTranslational.set(Controller.piecewise(Controller.proportional(secondaryForwardP))
                    .put(PRIMARY_ABOVE_IN, Controller.proportional(primaryForwardP)));
            c.strafeTranslational.set(Controller.piecewise(Controller.proportional(secondaryStrafeP))
                    .put(PRIMARY_ABOVE_IN, Controller.proportional(primaryStrafeP)));

            c.coast.set(Controller.proportionalFeedforward(coastF));
            c.brake.set(Controller.proportionalFeedforward(brakeF));

            c.headingFeedback.set(Controller.proportional(headingP));
            c.headingBrakeCoefficients.set(Vector2D.cartesian(headingBrakeA, headingBrakeB));

            c.linearBrakeCoefficients.set(Matrix.diag(linearBrakeForward, linearBrakeStrafe));
            c.quadraticBrakeCoefficients.set(Matrix.diag(quadraticBrakeForward, quadraticBrakeStrafe));

            c.maxAchievableForwardVelocity.set(maxForwardVelocity);
            c.maxAchievableStrafeVelocity.set(maxStrafeVelocity);
            c.naturalForwardDeceleration.set(naturalForwardDeceleration);
            c.naturalStrafeDeceleration.set(naturalStrafeDeceleration);
        });
    }
}
