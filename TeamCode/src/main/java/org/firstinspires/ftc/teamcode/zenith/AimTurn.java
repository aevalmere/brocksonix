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

    /** A drive that turns may start its turn at these fractions of the way, earliest first. */
    static final double[] TURN_STARTS = {0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7};

    /**
     * For a straight drive from from to to that also turns (the short way round): the earliest fraction of
     * the way at which the turn may start so that nothing is hit. Before it the robot keeps its heading, so
     * a robot that starts flush on a wall drives clear of it first; from there to finish of the way it turns
     * steadily. Checked with Geofence on the whole outline: the straight part may start closer than margin
     * to something but never comes closer, and the turn starts only where everything is margin away and
     * keeps margin to the end.
     * NaN when no start in TURN_STARTS is clear: the caller must not drive it.
     */
    static double turnStart(Pose from, Pose to, double finish, List<Zone> zones, double margin) {
        for (double begin : TURN_STARTS) {
            if (begin >= finish - 0.05) break;
            Pose mid = new Pose(from.x() + begin * (to.x() - from.x()), from.y() + begin * (to.y() - from.y()), from.heading());
            // No turning at all while anything is closer than margin, even where the drive would outrun the corner.
            if (Geofence.checkPose(mid, margin, zones) != null) continue;
            boolean straightClear = begin == 0 || Geofence.checkMove(from, mid, 1, margin, zones) == null;
            if (straightClear && Geofence.checkMove(mid, to, (finish - begin) / (1 - begin), margin, zones) == null) return begin;
        }
        return Double.NaN;
    }

    /** The heading of that drive at a fraction of the way: from's until begin, then steadily to to's, there by finish. */
    static double headingAlong(double fromHeading, double toHeading, double begin, double finish, double fraction) {
        double turn = Angles.wrapRadians(toHeading - fromHeading);
        double part = (fraction - begin) / Math.max(finish - begin, 1e-6);
        return fromHeading + turn * Math.max(0, Math.min(1, part));
    }

    private static double turnDeg(Plan plan) {
        return turnDeg(plan.stage, plan.aim);
    }

    private static double turnDeg(Pose from, Pose to) {
        return Math.toDegrees(Angles.wrapRadians(to.heading() - from.heading()));
    }
}
