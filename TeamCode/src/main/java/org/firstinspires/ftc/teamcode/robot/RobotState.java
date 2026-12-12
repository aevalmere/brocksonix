package org.firstinspires.ftc.teamcode.robot;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Cell;
import org.firstinspires.ftc.teamcode.field.Field;

/**
 * Things that carry from one OpMode to the next (auto into teleop, a teleop
 * restart, or one test OpMode to the next). Static fields live until the robot
 * app restarts, which can be several matches later.
 *
 * There is one saved pose, with a flag for whether it is known to be right.
 * Match OpModes read it with recentPose(), so they only get a trusted pose saved
 * recently (auto just ran, or a quick restart), and the alliance is kept only
 * along with such a pose (otherwise it goes back to DEFAULT_ALLIANCE). Test OpModes read it with lastPose(), at any age and
 * trusted or not, so the pose follows the robot from test to test (TestPose).
 *
 * A pose the robot can't be at is never saved (possible()): the Pinpoint reads (0, 0, 0)
 * after it resets, and that used to be carried into the next OpMode as "the last pose".
 * The last good pose is kept instead.
 *
 * The last Zenith auto that was started leaves its name and start pose here (noteAuto),
 * for the Reset auto, which drives back to that start.
 */
public final class RobotState {
    private RobotState() {}

    /** Long enough to cover the auto-to-teleop gap or a quick restart, too short to reach the next match. */
    public static final double MAX_SAVED_AGE_SEC = 60;

    /** The alliance every OpMode starts with until someone switches it in init (AllianceSelector). */
    public static final Alliance DEFAULT_ALLIANCE = Alliance.BLUE;

    /**
     * DEFAULT_ALLIANCE until switched in init. Carries from auto into teleop. The code still
     * treats null as "no alliance" (nothing fires), but nothing sets it to null any more.
     */
    public static Alliance alliance = DEFAULT_ALLIANCE;
    public static Cell targetCell = Cell.FAR;

    /**
     * The robot's centre is never this close to a wall, inches: side on a wall it is
     * Field.CENTER_TO_SIDE_WALL (5.87) away. The rest is room for Pinpoint drift.
     */
    public static final double MIN_WALL_IN = 2;

    private static Pose savedPose = null;
    private static boolean savedTrusted = false;
    // nanoTime only counts up. currentTimeMillis can jump when the Control Hub syncs its clock.
    private static long savedAtNanos = 0;

    /** Switching alliance drops the saved pose, since it is in the old alliance's frame. Picking the same one keeps it. */
    public static void setAlliance(Alliance picked) {
        if (picked != alliance) savedPose = null;
        alliance = picked;
    }

    /** Saves a pose that is known to be right. */
    public static void savePose(Pose pose) {
        savePose(pose, true);
    }

    /** @param trusted true if this pose is known to be right (fresh from auto, or just relocalized) */
    public static void savePose(Pose pose, boolean trusted) {
        if (!possible(pose)) {
            refusedPoses++;
            return;
        }
        savedPose = pose;
        savedTrusted = trusted;
        savedAtNanos = System.nanoTime();
    }

    /**
     * False for a pose the robot can't be at: null, NaN, or its centre off the field or
     * within MIN_WALL_IN of a wall. (0, 0), what a reset Pinpoint reads, is the field's corner.
     */
    public static boolean possible(Pose pose) {
        if (pose == null) return false;
        if (Double.isNaN(pose.x()) || Double.isNaN(pose.y()) || Double.isNaN(pose.heading())) return false;
        double max = Field.SIZE - MIN_WALL_IN;
        return pose.x() >= MIN_WALL_IN && pose.x() <= max && pose.y() >= MIN_WALL_IN && pose.y() <= max;
    }

    private static int refusedPoses = 0;

    /** How many poses savePose has refused since the app started. */
    public static int refusedPoses() {
        return refusedPoses;
    }

    private static String lastAuto = null;
    private static Pose lastAutoStart = null;

    /** A Zenith auto calls this at Start with its file name ("solo-auto") and its start pose, in field coordinates. */
    public static void noteAuto(String name, Pose fieldStart) {
        lastAuto = name;
        lastAutoStart = fieldStart;
    }

    /** The file name of the last Zenith auto started since the app started, or null. */
    public static String lastAuto() {
        return lastAuto;
    }

    /** Where that auto started, in field coordinates (already flipped for blue), or null. */
    public static Pose lastAutoStart() {
        return lastAutoStart;
    }

    /** The saved pose if it's trusted and recent, otherwise null. */
    public static Pose recentPose() {
        boolean recent = savedPose != null && savedTrusted
                && (System.nanoTime() - savedAtNanos) / 1e9 <= MAX_SAVED_AGE_SEC;
        return recent ? savedPose : null;
    }

    /** The saved pose at any age, trusted or not. Null if there is none. For the test OpModes. */
    public static Pose lastPose() {
        return savedPose;
    }

    /** Seconds since lastPose() was saved. Infinity if there is none. */
    public static double lastPoseAgeSec() {
        return savedPose == null ? Double.POSITIVE_INFINITY : (System.nanoTime() - savedAtNanos) / 1e9;
    }

    /** True if lastPose() is known to be right. */
    public static boolean lastPoseTrusted() {
        return savedPose != null && savedTrusted;
    }

    /** Puts the alliance from an old match back to DEFAULT_ALLIANCE. Right after auto (a recent trusted pose) it is kept. */
    public static void forgetIfStale() {
        if (recentPose() == null) alliance = DEFAULT_ALLIANCE;
    }
}
