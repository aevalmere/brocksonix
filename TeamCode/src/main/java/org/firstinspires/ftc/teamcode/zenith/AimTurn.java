package org.firstinspires.ftc.teamcode.zenith;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.agateflow.Geofence;
import org.firstinspires.ftc.teamcode.agateflow.Zone;
import org.firstinspires.ftc.teamcode.util.Angles;

import java.util.List;
import java.util.Locale;

/**
 * Where a robot with a locked turret turns onto its aim (LockedTurret). The turret can't turn, so the
 * whole robot does, and a robot that stopped at a shot stop flush on a wall, or beside a FLOWER,
 * would swing a corner into it. This picks the nearest spot, no more than maxShiftIn from where the
 * robot is, where the robot fits at every heading of the turn:
 * - first where it stands (no move), then rings of spots 1 in. further out, every ANGLE_STEP_DEG;
 * - a spot counts when the move there (heading unchanged) and the whole turn on the spot keep the
 *   margin from the walls and every FieldZones zone (Geofence, the same outline check Remote Tune uses),
 *   and the shot from there is still in range (the heading comes back NaN when it is not).
 * The heading is worked out again at each spot, since the aim point is a different bearing from there.
 * Plain geometry, no robot: the tests run it with a made-up heading.
 */
final class AimTurn {
    /** The heading at a spot (its own heading is the robot's now), radians, or NaN when no shot is possible from there. */
    interface HeadingAt {
        double at(Pose spot);
    }

    /** First the move (stage, heading unchanged), then the turn (aim). */
    static final class Plan {
        final Pose stage;
        final Pose aim;
        /** For the Driver Station. */
        final String note;
        /** False when no spot was clear and the robot will turn where it stands, as close to clear as it gets. */
        final boolean clear;

        Plan(Pose stage, Pose aim, String note, boolean clear) {
            this.stage = stage;
            this.aim = aim;
            this.note = note;
            this.clear = clear;
        }

        /** The robot has to move before it turns. */
        boolean moves(Pose now) {
            return Math.hypot(stage.x() - now.x(), stage.y() - now.y()) > 0.05;
        }
    }

    /** Spots on each ring, every this many degrees. */
    static final double ANGLE_STEP_DEG = 20;
    /** Rings are this many inches apart. */
    static final double RING_STEP_IN = 1;

    private AimTurn() {}

    /**
     * @param margin     inches the outline keeps from every wall and zone while it moves and turns
     * @param maxShiftIn the furthest the robot may move to find room
     * @return null when there is no shot to aim at even where the robot stands (or its pose is NaN)
     */
    static Plan plan(Pose now, HeadingAt headingAt, List<Zone> zones, double margin, double maxShiftIn) {
        if (now == null || Double.isNaN(now.x()) || Double.isNaN(now.y()) || Double.isNaN(now.heading())) return null;
        Plan here = tryAt(now, now.x(), now.y(), headingAt, zones, margin);
        if (here == null) return null;
        if (here.clear) return here;
        for (double r = RING_STEP_IN; r <= maxShiftIn + 1e-9; r += RING_STEP_IN) {
            for (double deg = 0; deg < 360 - 1e-9; deg += ANGLE_STEP_DEG) {
                double x = now.x() + r * Math.cos(Math.toRadians(deg));
                double y = now.y() + r * Math.sin(Math.toRadians(deg));
                Plan plan = tryAt(now, x, y, headingAt, zones, margin);
                if (plan != null && plan.clear) {
                    return new Plan(plan.stage, plan.aim, String.format(Locale.US,
                            "moves %.1f in. for room to turn, then turns %.0f deg", r, turnDeg(plan)), true);
                }
            }
        }
        return new Plan(here.stage, here.aim, String.format(Locale.US,
                "no room to turn within %.0f in.: turns where it stands, %.0f deg", maxShiftIn, turnDeg(here)), false);
    }

    /** The plan for (x, y), or null with no shot from there. Clear only when the move and the turn both keep the margin. */
    private static Plan tryAt(Pose now, double x, double y, HeadingAt headingAt, List<Zone> zones, double margin) {
        Pose stage = new Pose(x, y, now.heading());
        double heading = headingAt.at(stage);
        if (Double.isNaN(heading)) return null;
        Pose aim = new Pose(x, y, heading);
        boolean moved = Math.hypot(x - now.x(), y - now.y()) > 0.05;
        boolean clear = (!moved || Geofence.checkMove(now, stage, 1, margin, zones) == null)
                && Geofence.checkMove(stage, aim, 1, margin, zones) == null;
        return new Plan(stage, aim, String.format(Locale.US, "turns %.0f deg", turnDeg(stage, aim)), clear);
    }

    private static double turnDeg(Plan plan) {
        return turnDeg(plan.stage, plan.aim);
    }

    private static double turnDeg(Pose from, Pose to) {
        return Math.toDegrees(Angles.wrapRadians(to.heading() - from.heading()));
    }
}
