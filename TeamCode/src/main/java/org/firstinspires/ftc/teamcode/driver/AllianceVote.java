package org.firstinspires.ftc.teamcode.driver;

import org.firstinspires.ftc.teamcode.field.Alliance;

/**
 * Turns the alliance the HIVE tags say, frame by frame, into one decision. A frame can show
 * the wrong thing for a moment (a tag at the edge, tags of both alliances in view), so an
 * alliance is only decided once the same one has been the only answer for HOLD_MS. A frame
 * that shows nothing, or a mix, starts the wait over. AllianceSelector uses this in init.
 */
final class AllianceVote {
    /** How long the same alliance must be the only one seen before it is picked, ms. */
    static double HOLD_MS = 500;

    private Alliance candidate = null;
    private double since = 0;

    /**
     * @param seen what this frame's tags say (null: nothing, or a mix)
     * @return the alliance to pick, or null while nothing is decided
     */
    Alliance update(Alliance seen, double nowMs) {
        if (seen == null) {
            candidate = null;
            return null;
        }
        if (seen != candidate) {
            candidate = seen;
            since = nowMs;
        }
        return nowMs - since >= HOLD_MS ? seen : null;
    }
}
