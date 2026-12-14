package org.firstinspires.ftc.teamcode.zenith;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.ivy.groups.Groups;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.agateflow.Geofence;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.util.Angles;

/**
 * Auto for a turret that can't be trusted to turn (the locked-turret clones of every auto, opmodes/auto/locked).
 * The turret stays at TurretCooked.lockDeg() and the robot turns instead, so each shot and each look first
 * needs the robot pointed at its aim. The auto file is the same one the normal auto plays: nothing in it
 * changes, TeamZenithRobot wraps the commands that aim (shoot, shootAll, shootAllWithRetry, shootPreload,
 * lookForFarCell, lookForAudienceCell, waitForFarCellUp) with around():
 * - The drive to a look already ends on the look's heading (TeamZenithRobot.lookDrive), so the turn there is small.
 * - turnOnto(): the robot has driven to the stop and settled. It works out the heading that points the
 *   locked turret at the shot from where it stands (Robot.lockedHeadingAt) and turns there on the spot,
 *   a hold on the same x and y with the new heading. A stop flush on a wall, or beside a FLOWER, has no
 *   room to turn, so AimTurn first finds the nearest spot with room (at most MAX_SHIFT_IN away) and moves
 *   there at the same heading, then turns. The turn is before the shooting command starts, so it doesn't
 *   use up that command's time limits; the wheel keeps spinning for the shot all along.
 * - holdAim(): runs beside the shooting command or the look. Its heading is held, and when the aim has
 *   moved off by more than REFINE_DEG (a ball's kick, the pose correcting itself) it holds a new heading.
 *   Robot.aimed() needs the heading within Turret.ON_TARGET_DEG, so this is what keeps a burst going.
 * The robot does not turn back to the file's heading after the shot: the next path starts from the
 * heading the robot has, and the follower turns it as it drives (every path's own heading).
 */
@Configurable
public class LockedTurret {
    /** The outline keeps this many inches from every wall and zone while it moves and turns (Geofence). AgateFlow's WALL_ROOM is 2. */
    // TODO(9): Run a locked auto and watch the turn at a stop beside a wall. Raise it if a corner brushes the wall; lower it if the robot moves off its stop more than it has to.
    public static double MARGIN_IN = 1.5;
    /** The furthest a stop may move to find room to turn, inches. Further than this it turns where it stands. */
    // TODO(9): Raise it if the Aim line says "no room to turn" at a stop; lower it if shots end up too far from their stop.
    public static double MAX_SHIFT_IN = 10;
    /** The move to a spot with room, and the turn, each give up after this many ms and go on. */
    // TODO(9): Time a 180 degree turn at a stop (the Driver Station's Aim line shows how each one ended). Set this a little over the slowest.
    public static double MOVE_TIMEOUT_MS = 1500;
    public static double TURN_TIMEOUT_MS = 2500;
    /** The shot or look holds a new heading when the aim is more than this many degrees off. Under Turret.ON_TARGET_DEG. */
    // TODO(9): Fire a burst from a stop. Lower it if shots drift off; raise it if the robot buzzes on the aim.
    public static double REFINE_DEG = 1.0;
    /** ... and at most this often, ms. */
    public static double REFINE_MS = 200;

    // TODO(9): Watch the Aim line: if turns often run to their time limit, loosen these; if shots start while the robot still swings, tighten them.
    /** A move or turn is done when this close (inches, degrees) and this slow (in/s, degrees/s). */
    public static double DONE_IN = 1.0;
    public static double DONE_DEG = 2.0;
    public static double DONE_SPEED = 3;
    public static double DONE_TURN_DEG_PER_SEC = 10;

    private final Robot robot;
    /** How the last turn went, for the Driver Station. */
    private String status = "no turn yet";

    LockedTurret(Robot robot) {
        this.robot = robot;
    }

    String status() {
        return status;
    }

    /** The aim command preceded by the turn onto the aim, and kept on the aim while it runs. Ends when the command does. */
    Command around(Command aimCommand) {
        return Groups.sequential(turnOnto(robot::lockedHeadingAt), Groups.deadline(aimCommand, holdAim()));
    }

    /**
     * The same around a look. A look only needs the camera on the cell, so it turns from a spot that is too
     * close to shoot from too (Robot.lockedLookHeadingAt). With the shot's heading the look spots, 30.7 in.
     * from their cell, got "no shot from here: not turning", and the robot only began to turn once the look's
     * own clock was running (Dec 13 2026).
     */
    Command aroundLook(Command look) {
        return Groups.sequential(turnOnto(robot::lockedLookHeadingAt), Groups.deadline(look, holdAim()));
    }

    /** Turns the robot (after moving it, when there is no room) so the locked turret points at the shot. Decided when it starts. */
    Command turnOnto(AimTurn.HeadingAt headingAt) {
        return Commands.lazy(() -> {
            Pose now = robot.drive.pose();
            if (!robot.canFire()) {
                status = "skipped: pose not trusted";
                return Commands.instant(() -> {});
            }
            AimTurn.Plan plan = AimTurn.plan(now, headingAt, Geofence.zones(), MARGIN_IN, MAX_SHIFT_IN);
            if (plan == null) {
                status = "no shot from here: not turning";
                return Commands.instant(() -> {});
            }
            ElapsedTime took = new ElapsedTime();
            Command turn = Groups.sequential(
                    Commands.instant(took::reset),
                    plan.moves(now) ? holdAt(plan.stage, MOVE_TIMEOUT_MS) : Commands.instant(() -> {}),
                    holdAt(plan.aim, TURN_TIMEOUT_MS),
                    Commands.instant(() -> status = String.format(java.util.Locale.US, "%s (%s), took %.1f s",
                            plan.note, plan.clear ? "clear" : "TIGHT", took.seconds())));
            return turn;
        }).requiring(robot.drive);
    }

    /** Holds the pose (position and heading) until the robot is on it, slow, or the time is up. */
    private Command holdAt(Pose target, double timeoutMs) {
        Follower follower = robot.drive.follower();
        return Command.build()
                .setStart(() -> follower.hold(target))
                .setDone(() -> isThere(robot.drive.pose(), follower.velocity(), target))
                .raceWith(Commands.waitMs(timeoutMs));
    }

    /**
     * On the pose: within DONE_IN and DONE_DEG of it and slower than DONE_SPEED and DONE_TURN_DEG_PER_SEC. Looser than
     * TeamZenithRobot's settle, since the shot only needs Turret.ON_TARGET_DEG and holdAim() tightens it while it fires.
     */
    static boolean isThere(Pose pose, Velocity velocity, Pose target) {
        return Math.hypot(pose.x() - target.x(), pose.y() - target.y()) <= DONE_IN
                && Math.abs(Math.toDegrees(Angles.wrapRadians(pose.heading() - target.heading()))) <= DONE_DEG
                && Math.hypot(velocity.vx, velocity.vy) <= DONE_SPEED
                && Math.abs(Math.toDegrees(velocity.omega)) <= DONE_TURN_DEG_PER_SEC;
    }

    /** Never ends: holds a new heading whenever the aim has moved off, on the spot where it started. */
    Command holdAim() {
        Follower follower = robot.drive.follower();
        ElapsedTime since = new ElapsedTime();
        Pose[] spot = new Pose[1];
        return Command.build()
                .setStart(() -> {
                    spot[0] = robot.drive.pose();
                    since.reset();
                })
                .setExecute(() -> {
                    double offDeg = robot.aimHeadingErrorDeg();
                    if (Double.isNaN(offDeg) || Math.abs(offDeg) <= REFINE_DEG || since.milliseconds() < REFINE_MS) return;
                    since.reset();
                    follower.hold(new Pose(spot[0].x(), spot[0].y(),
                            Angles.wrapRadians(robot.drive.pose().heading() + Math.toRadians(offDeg))));
                })
                .requiring(robot.drive);
    }
}
