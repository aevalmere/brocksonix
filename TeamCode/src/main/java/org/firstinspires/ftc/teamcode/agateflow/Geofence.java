package org.firstinspires.ftc.teamcode.agateflow;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.field.FieldZones;
import org.firstinspires.ftc.teamcode.util.Angles;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Where the laptop may send the robot (opmodes/test/RemoteTune). A target is allowed only if the
 * robot's whole outline there (AgateFlow's ROBOT_FRONT, ROBOT_BACK and ROBOT_HALF_WIDTH, flower
 * intake up, the rectangle ShootingZone.robotOutline draws) keeps margin inches from the four
 * field walls and from every FieldZones zone (the HIVE frame ends and the FLOWERS), and the move
 * there keeps that room the whole way. Stricter than AgateFlow and QuickPath on purpose: a drill
 * driven from a laptop should never come near anything.
 *
 * checkMove sweeps the outline along a straight line from the robot to the target, turning the
 * way the path turns: the short way round, finished by turnFinish of the way. A robot that starts
 * closer than margin to something (just relocalized in a corner, say) may move away from it but
 * never closer. checkSpin does the same for a whole turn on the spot (Remote Tune's spin).
 *
 * Every check returns null when the move is allowed, else the reason, in words for the laptop.
 */
public final class Geofence {
    /** The swept outline is checked at least every this many inches ... */
    private static final double STEP_IN = 1.0;
    /** ... and every this many radians of turn. */
    private static final double STEP_RAD = Math.toRadians(5);
    /** A start already too close may come this much closer (rounding along the way), inches. */
    private static final double START_SLACK = 0.05;

    private Geofence() {}

    /** The four walls and every FieldZones zone, built now (so Panels edits to FieldZones count). */
    public static List<Zone> zones() {
        List<Zone> zones = new ArrayList<>(new FieldMap().snapshot().zones);
        zones.addAll(FieldZones.zones());
        return zones;
    }

    /** Null if the whole outline at pose keeps margin from every zone and wall; else why not. */
    public static String checkPose(Pose pose, double margin, List<Zone> zones) {
        if (isBad(pose)) return "the target has a NaN";
        for (Zone zone : zones) {
            double room = room(zone, pose.x(), pose.y(), pose.heading());
            if (room < margin) {
                return String.format(Locale.US, "the robot there would be %.1f in. from %s (needs %.1f)", room, zone.name, margin);
            }
        }
        return null;
    }

    /**
     * Null if the target passes checkPose and the outline, moved in a straight line from from to
     * to while turning the short way round (done by turnFinish of the way, 1 for evenly), keeps
     * margin from everything, or for something it starts closer to than margin, never comes closer.
     */
    public static String checkMove(Pose from, Pose to, double turnFinish, double margin, List<Zone> zones) {
        if (isBad(from)) return "the robot's pose has a NaN";
        String end = checkPose(to, margin, zones);
        if (end != null) return end;
        double dx = to.x() - from.x(), dy = to.y() - from.y();
        double turn = Angles.wrapRadians(to.heading() - from.heading());
        int steps = (int) Math.ceil(Math.max(Math.hypot(dx, dy) / STEP_IN, Math.abs(turn) / STEP_RAD));
        steps = Math.max(steps, 1);
        double finish = Math.max(turnFinish, 1e-6);
        for (Zone zone : zones) {
            double start = room(zone, from.x(), from.y(), from.heading());
            boolean startsClose = start < margin;
            double floor = startsClose ? start - START_SLACK : margin;
            for (int i = 1; i <= steps; i++) {
                double t = (double) i / steps;
                double heading = from.heading() + turn * Math.min(1, t / finish);
                double room = room(zone, from.x() + t * dx, from.y() + t * dy, heading);
                if (room >= floor) continue;
                if (startsClose) {
                    return String.format(Locale.US, "the robot starts %.1f in. from %s and the way there comes closer (%.1f)", start, zone.name, room);
                }
                return String.format(Locale.US, "the way there passes %.1f in. from %s (needs %.1f)", room, zone.name, margin);
            }
        }
        return null;
    }

    /**
     * Null if a whole turn on the spot at pose keeps margin from everything, or for something the
     * robot already starts closer to than margin, never comes closer; else why not.
     */
    public static String checkSpin(Pose pose, double margin, List<Zone> zones) {
        if (isBad(pose)) return "the robot's pose has a NaN";
        int steps = (int) Math.ceil(2 * Math.PI / STEP_RAD);
        for (Zone zone : zones) {
            double start = room(zone, pose.x(), pose.y(), pose.heading());
            boolean startsClose = start < margin;
            double floor = startsClose ? start - START_SLACK : margin;
            for (int i = 1; i <= steps; i++) {
                double heading = pose.heading() + 2 * Math.PI * i / steps;
                double room = room(zone, pose.x(), pose.y(), heading);
                if (room >= floor) continue;
                if (startsClose) {
                    return String.format(Locale.US, "the robot starts %.1f in. from %s and a spin on the spot comes closer (%.1f)", start, zone.name, room);
                }
                return String.format(Locale.US, "a spin on the spot comes %.1f in. from %s (needs %.1f)", room, zone.name, margin);
            }
        }
        return null;
    }

    /** Room between the robot's outline at (x, y, heading) and the zone, inches. Negative: overlapping. */
    static double room(Zone zone, double x, double y, double heading) {
        return zone.outlineDistance(x, y, heading, AgateFlow.ROBOT_FRONT, AgateFlow.ROBOT_BACK, AgateFlow.ROBOT_HALF_WIDTH);
    }

    private static boolean isBad(Pose pose) {
        return pose == null || !isFinite(pose.x()) || !isFinite(pose.y()) || !isFinite(pose.heading());
    }

    private static boolean isFinite(double v) {
        return !Double.isNaN(v) && !Double.isInfinite(v);
    }
}
