package org.firstinspires.ftc.teamcode.agateflow;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.AtomicPath;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.curves.bezier.BezierCurve;

import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.util.Angles;

import java.util.List;

/**
 * One Pedro Bezier from where the robot is to one pose, made on the spot, the way
 * Zenith checks a path: the robot's outline (AgateFlow's ROBOT_FRONT, ROBOT_BACK,
 * ROBOT_HALF_WIDTH) is swept along the curve, and it must keep WALL_ROOM from the
 * walls and ZONE_ROOM from every other zone. ParkGuard parks with it (QUICK_PARK).
 *
 * How it picks the curve: a cubic Bezier, start to end. The end comes in along the
 * nearest wall when the end is next to one (so an overshoot runs along the wall, not
 * into it), or straight from the start. Its control points are pushed further out,
 * and to either side, until the outline clears everything. Of the curves that clear,
 * the quickest wins (a speed profile along the curve: TOP_SPEED, ACCEL, DECEL, and
 * slower in tight turns). If none clears, the one that comes least close wins, and
 * the note says so: parking anyway beats not parking.
 *
 * Unlike AgateFlow it doesn't simulate Foresight, so it can't promise the robot stays
 * on the curve at speed. It is meant for short, simple drives like parking, where
 * always having a path matters more.
 */
@Configurable
public final class QuickPath {
    // TODO(15): Park a few times and compare the Driver Station's "takes" with the real drive: raise TOP_SPEED and ACCEL if it arrives early, lower them if late.
    /** Top speed used for the time estimate, in/s. */
    public static double TOP_SPEED = 75;
    /** Speeding up and slowing down, in/s^2. */
    public static double ACCEL = 150;
    public static double DECEL = 120;
    /** Sideways acceleration allowed in turns, in/s^2: a tight turn is driven slower. */
    public static double TURN_ACCEL = 150;
    /** Turning on the spot, radians/second, for a drive that is mostly a turn. */
    public static double TURN_RATE = 5;
    /** Time from the end of the path until the robot has settled, seconds. */
    public static double SETTLE_SECONDS = 0.25;
    // TODO(15): Watch parks from far away: the robot must never end against a wall. Raise this if one ends up touching it.
    /** Room the outline keeps from a field wall, inches. The park must not end against one (it would push into it). */
    public static double WALL_ROOM = 2.0;
    /** Room the outline keeps from every other zone, inches. */
    public static double ZONE_ROOM = 1.0;
    /** The robot finishes turning to the end heading by this fraction of the path. */
    public static double TURN_FINISH = 0.7;
    /** A wall closer than this to the end (inches, from the robot's center) makes the end come in along it. */
    public static double ALONG_WALL_WITHIN = 16;

    private static final int SAMPLES = 60;
    private static final double[] END_PULL = {0.15, 0.3, 0.45};
    /** How far the first control point is pushed to the side, as a fraction of the distance: further out until it clears. */
    private static final double[] SIDE_PUSH = {0, 0.2, -0.2, 0.4, -0.4, 0.6, -0.6, 0.8, -0.8, 1.0, -1.0, 1.3, -1.3};
    /** How far along the first control point sits, as a fraction of the way to the second. */
    private static final double[] START_REACH = {1.0 / 3, 2.0 / 3};

    private QuickPath() {}

    /** The curve chosen and how long it takes. path is null when the robot is already there. */
    public static final class Result {
        public final Path path;
        public final Pose start, end;
        /** Estimated seconds from now until settled at the end. */
        public final double seconds;
        public final double length;
        /** Least room the outline keeps along the curve, past what the walls and zones ask for (negative: too close). */
        public final double worstRoom;
        /** Empty, or what went wrong (nothing cleared). */
        public final String note;
        /** The control points, x then y, for drawing and tests. */
        final double[] controls;

        Result(Path path, Pose start, Pose end, double seconds, double length, double worstRoom, String note, double[] controls) {
            this.path = path;
            this.start = start;
            this.end = end;
            this.seconds = seconds;
            this.length = length;
            this.worstRoom = worstRoom;
            this.note = note;
            this.controls = controls;
        }

        public boolean clear() {
            return worstRoom >= 0;
        }
    }

    /**
     * The quickest clear Bezier from start to end (field coordinates), or the closest
     * to clear. {@code vx, vy}: the robot's velocity now, field in/s (the curve leaves
     * along it when moving). {@code zones}: walls and zones, like FieldMap.snapshot().zones.
     */
    public static Result plan(Pose start, double vx, double vy, Pose end, List<Zone> zones) {
        return plan(start, vx, vy, end, zones, WALL_ROOM, ZONE_ROOM);
    }

    /**
     * plan() with its own room from walls and zones instead of WALL_ROOM and ZONE_ROOM
     * (Remote Tune asks for its fence margin from both).
     */
    public static Result plan(Pose start, double vx, double vy, Pose end, List<Zone> zones, double wallRoom, double zoneRoom) {
        double dx = end.x() - start.x(), dy = end.y() - start.y();
        double length = Math.hypot(dx, dy);
        if (length < 0.5) {
            double turn = Math.abs(Angles.wrapRadians(end.heading() - start.heading()));
            return new Result(null, start, end, turn / TURN_RATE + SETTLE_SECONDS, 0, 0, "", null);
        }
        double[] startRoom = new double[zones.size()];
        for (int i = 0; i < zones.size(); i++) {
            startRoom[i] = room(zones.get(i), start.x(), start.y(), start.heading(), wallRoom, zoneRoom);
        }

        // Ways to come in: along the nearest wall if the end is beside one, and straight from the start.
        double[][] approaches = {alongWall(end, dx, dy), {dx / length, dy / length}};
        double speed = Math.hypot(vx, vy);
        double[] leave = speed > 6 ? new double[]{vx / speed, vy / speed} : null;

        Result best = null, closest = null;
        for (double[] in : approaches) {
            if (in == null) continue;
            for (double pull : END_PULL) {
                double reach = Math.max(4, Math.min(40, pull * length));
                double p2x = clampToField(end.x() - reach * in[0]), p2y = clampToField(end.y() - reach * in[1]);
                double ux = p2x - start.x(), uy = p2y - start.y();
                double toP2 = Math.max(Math.hypot(ux, uy), 1e-6);
                if (leave != null) {
                    ux = leave[0];
                    uy = leave[1];
                } else {
                    ux /= toP2;
                    uy /= toP2;
                }
                for (double push : SIDE_PUSH) {
                    for (double reachOut : START_REACH) {
                        double side = push * length;
                        double p1x = clampToField(start.x() + toP2 * reachOut * ux - side * uy);
                        double p1y = clampToField(start.y() + toP2 * reachOut * uy + side * ux);
                        double[] c = {start.x(), start.y(), p1x, p1y, p2x, p2y, end.x(), end.y()};
                        Result tried = evaluate(c, start, end, speed, zones, startRoom, best, wallRoom, zoneRoom);
                        if (tried == null) continue;
                        if (tried.clear() && (best == null || tried.seconds < best.seconds)) best = tried;
                        if (closest == null || tried.worstRoom > closest.worstRoom) closest = tried;
                    }
                }
            }
        }
        if (best != null) return best;
        return new Result(closest.path, start, end, closest.seconds, closest.length, closest.worstRoom,
                String.format("no curve clears everything: driving the closest (%.1f in. too close)", -closest.worstRoom), closest.controls);
    }

    /**
     * Times the curve and sweeps the outline along it. Null if it can't beat {@code best}
     * (a clear curve found already): slower, or found too close partway.
     */
    private static Result evaluate(double[] c, Pose start, Pose end, double startSpeed, List<Zone> zones, double[] startRoom, Result best,
                                   double wallRoom, double zoneRoom) {
        double h0 = start.heading(), turn = Angles.wrapRadians(end.heading() - start.heading());
        double[] xs = new double[SAMPLES + 1], ys = new double[SAMPLES + 1];
        for (int i = 0; i <= SAMPLES; i++) {
            double t = (double) i / SAMPLES, u = 1 - t;
            double a = u * u * u, b = 3 * u * u * t, d = 3 * u * t * t, e = t * t * t;
            xs[i] = a * c[0] + b * c[2] + d * c[4] + e * c[6];
            ys[i] = a * c[1] + b * c[3] + d * c[5] + e * c[7];
        }
        double seconds = Math.max(profileSeconds(xs, ys, startSpeed), Math.abs(turn) / TURN_RATE) + SETTLE_SECONDS;
        if (best != null && seconds >= best.seconds) return null;
        double worst = Double.POSITIVE_INFINITY, along = 0;
        for (int i = 0; i <= SAMPLES; i++) {
            if (i > 0) along += Math.hypot(xs[i] - xs[i - 1], ys[i] - ys[i - 1]);
            double t = (double) i / SAMPLES;
            double heading = h0 + turn * Math.min(1, t / Math.max(TURN_FINISH, 1e-6));
            for (int z = 0; z < zones.size(); z++) {
                // A start already too close (parked against a wall, say) may leave: that zone counts once 6 in. away.
                if (startRoom[z] < 0 && along < 6) continue;
                worst = Math.min(worst, room(zones.get(z), xs[i], ys[i], heading, wallRoom, zoneRoom));
            }
            if (best != null && worst < 0) return null;
        }
        double length = along;
        Path path = new AtomicPath(new BezierCurve(new Pose(c[0], c[1]), new Pose(c[2], c[3]), new Pose(c[4], c[5]), new Pose(c[6], c[7])))
                .linear(start.heading(), end.heading(), TURN_FINISH);
        return new Result(path, start, end, seconds, length, worst, "", c);
    }

    /** Room between the outline at (x, y, heading) and this zone, past what it asks for. */
    private static double room(Zone zone, double x, double y, double heading, double wallRoom, double zoneRoom) {
        double need = zone.wall ? wallRoom : zoneRoom;
        // Cheap first: far from the zone, the outline can't be close.
        double far = zone.distance(x, y) - AgateFlow.ROBOT_RADIUS - need;
        if (far > 0) return far;
        return zone.outlineDistance(x, y, heading, AgateFlow.ROBOT_FRONT, AgateFlow.ROBOT_BACK, AgateFlow.ROBOT_HALF_WIDTH) - need;
    }

    /** Seconds to drive the sampled curve from startSpeed to a stop: top speed, slower in turns, accelerating and braking. */
    private static double profileSeconds(double[] xs, double[] ys, double startSpeed) {
        int n = xs.length;
        double[] ds = new double[n], limit = new double[n], v = new double[n];
        for (int i = 1; i < n; i++) ds[i] = Math.hypot(xs[i] - xs[i - 1], ys[i] - ys[i - 1]);
        for (int i = 0; i < n; i++) {
            limit[i] = TOP_SPEED;
            if (i > 0 && i < n - 1 && ds[i] > 1e-9 && ds[i + 1] > 1e-9) {
                double a1 = Math.atan2(ys[i] - ys[i - 1], xs[i] - xs[i - 1]);
                double a2 = Math.atan2(ys[i + 1] - ys[i], xs[i + 1] - xs[i]);
                double curvature = Math.abs(Angles.wrapRadians(a2 - a1)) / ((ds[i] + ds[i + 1]) / 2);
                if (curvature > 1e-9) limit[i] = Math.min(TOP_SPEED, Math.sqrt(TURN_ACCEL / curvature));
            }
        }
        v[0] = Math.min(startSpeed, limit[0]);
        for (int i = 1; i < n; i++) v[i] = Math.min(limit[i], Math.sqrt(v[i - 1] * v[i - 1] + 2 * ACCEL * ds[i]));
        v[n - 1] = 0;
        for (int i = n - 2; i >= 0; i--) v[i] = Math.min(v[i], Math.sqrt(v[i + 1] * v[i + 1] + 2 * DECEL * ds[i + 1]));
        double seconds = 0;
        for (int i = 1; i < n; i++) {
            double average = (v[i] + v[i - 1]) / 2;
            seconds += ds[i] / Math.max(average, 1);
        }
        return seconds;
    }

    /**
     * Direction to come in along the field wall nearest the end, pointing the way the
     * robot is going (from the start's side), or null if no wall is that close.
     */
    private static double[] alongWall(Pose end, double dx, double dy) {
        double x = end.x(), y = end.y(), s = Field.SIZE;
        double[] gaps = {x, s - x, y, s - y};
        int nearest = 0;
        for (int i = 1; i < 4; i++) if (gaps[i] < gaps[nearest]) nearest = i;
        if (gaps[nearest] > ALONG_WALL_WITHIN) return null;
        // Red and blue walls run along y; audience and far walls along x.
        if (nearest < 2) return new double[]{0, dy >= 0 ? 1 : -1};
        return new double[]{dx >= 0 ? 1 : -1, 0};
    }

    private static double clampToField(double v) {
        return Math.max(1, Math.min(Field.SIZE - 1, v));
    }
}
