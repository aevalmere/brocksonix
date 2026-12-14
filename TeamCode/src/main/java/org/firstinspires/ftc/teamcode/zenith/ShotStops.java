package org.firstinspires.ftc.teamcode.zenith;

import com.pedropathing.math.Pose;

import org.horizon36596.zenith.AutoFile;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * Where an auto file shoots from, worked out at init. It walks the file's steps and
 * remembers, for every shooting command, where the path before it ends, and which stops
 * can come next as the auto runs (a branch's two sides never follow each other). TeamZenithRobot uses it to aim the turret and set the wheel for the
 * next shot while the robot is still driving there (Robot.aimFrom), and to turn the
 * wheel off once no shots are left (Robot.wheelOff).
 *
 * The hive camera's looks (lookForFarCell, lookForAudienceCell, waitForFarCellUp) are aim stops too: the camera
 * rides on the turret, so the turret is pre-aimed at the cell from the look's stop on the way
 * there. They count for the preset only, never as shots, so they don't keep the wheel on.
 *
 * Poses here are still in the file's frame (center origin, written for red).
 *
 * A stop is unknown (null) when the file doesn't say where the robot will be:
 * shootContinuous fires along a path, and after a branch the two sides may end in
 * different places. Right before a branch whose two sides stop in different places, the
 * next stop is unknown too. The robot then aims live on the way, as it did before. A
 * branch whose two sides end at the same spot keeps it.
 */
final class ShotStops {
    /** The named commands that fire (TeamZenithRobot.registerCommands). */
    private static final List<String> SHOOTING = Arrays.asList("shoot", "shootAll", "shootAllWithRetry", "shootPreload", "shootContinuous");
    /** The named commands that look at the HIVE with the turret's camera (TeamZenithRobot.registerCommands). */
    private static final List<String> LOOKING = Arrays.asList("lookForFarCell", "lookForAudienceCell", "waitForFarCellUp");

    // Every aim stop (shot or look) in file order, with where it is taken from and whether it fires.
    private final List<String> ids = new ArrayList<>();
    private final List<Pose> poses = new ArrayList<>();
    private final List<Boolean> shots = new ArrayList<>();
    // The stops that can run next after each stop (by index), as the auto runs, not as the file
    // is written: a branch's two sides never follow each other. startNext: the first ones.
    private final List<List<Integer>> next = new ArrayList<>();
    private final List<Integer> startNext = new ArrayList<>();
    // For each path step, the stops it can drive toward (by index): see poseAfterPath.
    private final java.util.Map<String, List<Integer>> pathNext = new java.util.HashMap<>();

    /** Where the walk is: the robot's pose (null: unknown) and the stops still waiting for their next one (-1: Start). */
    private static final class Flow {
        Pose at;
        List<Integer> waiting;
        /** Path steps since the last aim stop: they all drive toward the next one. */
        List<String> paths = new ArrayList<>();

        Flow(Pose at, List<Integer> waiting) {
            this.at = at;
            this.waiting = waiting;
        }

        Flow copy() {
            Flow copy = new Flow(at, new ArrayList<>(waiting));
            copy.paths = new ArrayList<>(paths);
            return copy;
        }
    }

    private ShotStops() {}

    static ShotStops of(Pose start, List<AutoFile.Step> steps) {
        ShotStops stops = new ShotStops();
        stops.walk(steps, new Flow(start, new ArrayList<>(Arrays.asList(-1))));
        return stops;
    }

    /** Is this step a shooting command? */
    boolean isShot(String stepId) {
        int i = ids.indexOf(stepId);
        return i >= 0 && shots.get(i);
    }

    /** Is this step a shot or a look, after which the turret is preset for the next one? */
    boolean isAimStop(String stepId) {
        return ids.contains(stepId);
    }

    /** Can a shooting command (not a look) still run after this step? A null id asks about the whole file. */
    boolean anyAfter(String stepId) {
        List<Integer> toVisit = new ArrayList<>(nextOf(stepId));
        boolean[] seen = new boolean[ids.size()];
        while (!toVisit.isEmpty()) {
            int i = toVisit.remove(toVisit.size() - 1);
            if (seen[i]) continue;
            seen[i] = true;
            if (shots.get(i)) return true;
            toVisit.addAll(next.get(i));
        }
        return false;
    }

    /**
     * Where the next shot or look after this step is taken from, or null if unknown or there is
     * none. Right before a branch whose sides stop in different places, that is unknown too. A
     * null id gives the first.
     */
    Pose poseAfter(String stepId) {
        List<Integer> candidates = nextOf(stepId);
        if (candidates.isEmpty()) return null;
        Pose first = poses.get(candidates.get(0));
        for (int i : candidates) {
            if (!samePlace(first, poses.get(i))) return null;
        }
        return first;
    }

    /**
     * Where the next shot or look after this path step is taken from, or null if unknown or none:
     * the stop the path is driving toward. Unlike poseAfter, this is known for the first path of a
     * branch's side, so the turret can start turning when the side is decided.
     */
    Pose poseAfterPath(String pathId) {
        List<Integer> candidates = pathNext.get(pathId);
        if (candidates == null || candidates.isEmpty()) return null;
        Pose first = poses.get(candidates.get(0));
        for (int i : candidates) {
            if (!samePlace(first, poses.get(i))) return null;
        }
        return first;
    }

    /** Does this path step drive toward a look (never a shot), whichever way the auto runs? */
    boolean drivesToLook(String pathId) {
        List<Integer> candidates = pathNext.get(pathId);
        if (candidates == null || candidates.isEmpty()) return false;
        for (int i : candidates) {
            if (shots.get(i)) return false;
        }
        return true;
    }

    private List<Integer> nextOf(String stepId) {
        if (stepId == null) return startNext;
        int i = ids.indexOf(stepId);
        return i < 0 ? new ArrayList<Integer>() : next.get(i);
    }

    /** Adds the steps' aim stops and moves the flow past them. */
    private void walk(List<AutoFile.Step> steps, Flow flow) {
        for (AutoFile.Step step : steps) {
            if (step instanceof AutoFile.PathStep) {
                flow.at = endOf((AutoFile.PathStep) step, flow.at);
                flow.paths.add(step.id);
            } else if (step instanceof AutoFile.CommandStep) {
                String name = ((AutoFile.CommandStep) step).name;
                if (SHOOTING.contains(name) || LOOKING.contains(name)) {
                    int index = ids.size();
                    ids.add(step.id);
                    poses.add(name.equals("shootContinuous") ? null : flow.at);
                    shots.add(SHOOTING.contains(name));
                    next.add(new ArrayList<Integer>());
                    for (int waiting : flow.waiting) {
                        (waiting < 0 ? startNext : next.get(waiting)).add(index);
                    }
                    flow.waiting = new ArrayList<>(Arrays.asList(index));
                    for (String path : flow.paths) {
                        List<Integer> toward = pathNext.get(path);
                        if (toward == null) pathNext.put(path, toward = new ArrayList<Integer>());
                        toward.add(index);
                    }
                    flow.paths = new ArrayList<>();
                }
            } else if (step instanceof AutoFile.SequenceStep) {
                walk(((AutoFile.SequenceStep) step).steps, flow);
            } else if (step instanceof AutoFile.ParallelStep) {
                // Only one child drives (they all need the drive), so in order is good enough.
                walk(((AutoFile.ParallelStep) step).steps, flow);
            } else if (step instanceof AutoFile.BranchStep) {
                Flow afterThen = flow.copy();
                walk(((AutoFile.BranchStep) step).then, afterThen);
                Flow afterElse = flow.copy();
                walk(((AutoFile.BranchStep) step).otherwise, afterElse);
                flow.at = samePlace(afterThen.at, afterElse.at) ? afterThen.at : null;
                flow.waiting = new ArrayList<>(afterThen.waiting);
                for (int waiting : afterElse.waiting) {
                    if (!flow.waiting.contains(waiting)) flow.waiting.add(waiting);
                }
                flow.paths = new ArrayList<>(afterThen.paths);
                for (String path : afterElse.paths) {
                    if (!flow.paths.contains(path)) flow.paths.add(path);
                }
            }
        }
    }

    /** Both known and at the same pose (to 0.01 in and 0.01 rad). */
    static boolean samePlace(Pose a, Pose b) {
        if (a == null || b == null) return false;
        return Math.abs(a.x() - b.x()) < 0.01 && Math.abs(a.y() - b.y()) < 0.01
                && Math.abs(a.heading() - b.heading()) < 0.01;
    }

    /** Where a path leaves the robot: its last point, at the heading its heading mode ends on. */
    private static Pose endOf(AutoFile.PathStep path, Pose before) {
        if (path.segments.isEmpty()) return before;
        AutoFile.Segment last = path.segments.get(path.segments.size() - 1);
        if (last.to == null) return null;
        // The point the path's last stretch comes from, for a tangent heading.
        Pose from = before;
        if (!last.control.isEmpty()) from = last.control.get(last.control.size() - 1);
        else if (last.from != null) from = last.from;
        else if (path.segments.size() > 1) from = path.segments.get(path.segments.size() - 2).to;
        double heading = endHeading(path.heading, from, last.to);
        if (Double.isNaN(heading)) return null;
        return new Pose(last.to.x(), last.to.y(), heading);
    }

    /**
     * The heading a path ends on, in radians. The end point's own heading is only the
     * answer for modes this doesn't know (and NaN there means unknown).
     *
     * @param from the point the last stretch comes from (null: unknown), for a tangent heading
     */
    static double endHeading(AutoFile.Heading heading, Pose from, Pose to) {
        if (heading == null) return to.heading();
        switch (heading.mode) {
            case "constant":
                return heading.headingRad;
            case "linear":
                return heading.toRad;
            case "piecewise":
                if (heading.ranges == null || heading.ranges.isEmpty()) return to.heading();
                return endHeading(heading.ranges.get(heading.ranges.size() - 1).heading, from, to);
            case "tangent":
                if (from == null || Math.hypot(to.x() - from.x(), to.y() - from.y()) < 0.01) return to.heading();
                return Math.atan2(to.y() - from.y(), to.x() - from.x());
            default:
                return to.heading();
        }
    }
}
