package org.firstinspires.ftc.teamcode.zenith;

import com.pedropathing.math.Pose;

import org.horizon36596.zenith.AutoFile;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/**
 * Where an auto file shoots from, worked out at init. It walks the file's steps in the
 * order they are written and remembers, for every shooting command, where the path
 * before it ends. TeamZenithRobot uses it to aim the turret and set the wheel for the
 * next shot while the robot is still driving there (Robot.aimFrom), and to turn the
 * wheel off once no shots are left (Robot.wheelOff).
 *
 * Poses here are still in the file's frame (center origin, written for red).
 *
 * A stop is unknown (null) when the file doesn't say where the robot will be:
 * shootContinuous fires along a path, and after a branch the two sides may end in
 * different places. The robot then aims live on the way, as it did before.
 */
final class ShotStops {
    /** The named commands that fire (TeamZenithRobot.registerCommands). */
    private static final List<String> SHOOTING = Arrays.asList("shoot", "shootAll", "shootAllWithRetry", "shootPreload", "shootContinuous");

    private final List<String> ids = new ArrayList<>();
    private final List<Pose> poses = new ArrayList<>();

    private ShotStops() {}

    static ShotStops of(Pose start, List<AutoFile.Step> steps) {
        ShotStops stops = new ShotStops();
        stops.walk(steps, start);
        return stops;
    }

    /** Is this step a shooting command? */
    boolean isShot(String stepId) {
        return ids.contains(stepId);
    }

    /** Is there a shooting command after this step? A null id asks about the whole file. */
    boolean anyAfter(String stepId) {
        return ids.indexOf(stepId) + 1 < ids.size();
    }

    /** Where the next shot after this step is taken from, or null if unknown or there is none. A null id gives the first. */
    Pose poseAfter(String stepId) {
        return anyAfter(stepId) ? poses.get(ids.indexOf(stepId) + 1) : null;
    }

    /** Adds the steps' shots and returns where the robot is after them (null: unknown). */
    private Pose walk(List<AutoFile.Step> steps, Pose at) {
        for (AutoFile.Step step : steps) {
            if (step instanceof AutoFile.PathStep) {
                at = endOf((AutoFile.PathStep) step, at);
            } else if (step instanceof AutoFile.CommandStep) {
                String name = ((AutoFile.CommandStep) step).name;
                if (SHOOTING.contains(name)) {
                    ids.add(step.id);
                    poses.add(name.equals("shootContinuous") ? null : at);
                }
            } else if (step instanceof AutoFile.SequenceStep) {
                at = walk(((AutoFile.SequenceStep) step).steps, at);
            } else if (step instanceof AutoFile.ParallelStep) {
                // Only one child drives (they all need the drive), so in order is good enough.
                at = walk(((AutoFile.ParallelStep) step).steps, at);
            } else if (step instanceof AutoFile.BranchStep) {
                Pose afterThen = walk(((AutoFile.BranchStep) step).then, at);
                Pose afterElse = walk(((AutoFile.BranchStep) step).otherwise, at);
                at = afterThen == afterElse ? afterThen : null;
            }
        }
        return at;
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
