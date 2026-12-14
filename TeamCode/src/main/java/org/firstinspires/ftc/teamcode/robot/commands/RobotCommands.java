package org.firstinspires.ftc.teamcode.robot.commands;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.ivy.groups.Groups;
import com.pedropathing.ivy.pedro.PedroCommands;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.AtomicPath;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.curves.Line;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.agateflow.AgateFlowCommands;
import org.firstinspires.ftc.teamcode.agateflow.DriveRoute;
import org.firstinspires.ftc.teamcode.agateflow.ParkGuard;
import org.firstinspires.ftc.teamcode.agateflow.Route;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.field.Cell;
import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.robot.RobotState;
import org.firstinspires.ftc.teamcode.robot.subsystems.HiveCamera;
import org.firstinspires.ftc.teamcode.util.Angles;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

/**
 * Building blocks for autonomous. Each method returns an Ivy Command that drives,
 * shoots or intakes. Commands never touch motors or servos: they set what Robot
 * should do (the same fields the gamepads set) and wait on what Robot reports,
 * so auto and TeleOp share one copy of the aiming and firing logic.
 *
 * <pre>
 * RobotCommands commands = new RobotCommands(robot);
 * Scheduler.schedule(sequential(commands.driveTo(SHOOT_SPOT, 4000), commands.shootAll()));
 * while (opModeIsActive()) { Scheduler.execute(); robot.update(); }
 * </pre>
 *
 * The OpMode loop must call Scheduler.execute() and then robot.update() every
 * pass. Without robot.update() nothing moves.
 */
@Configurable
public class RobotCommands {
    // TODO(9): Run an auto that shoots its preload right at Start and time from Start to the first ball leaving. Set this about 1 s longer.
    /**
     * A shooting command gives up if the rail hasn't started feeding this long after the command
     * started: the wheel never got to speed, or the turret never got on target. At Start the wheel
     * spins up from rest and the turret takes about 1.5 s to count as on target, so the preload
     * shot needs most of this. Later shots are ready much sooner.
     */
    public static double SHOOT_READY_TIMEOUT_MS = 5000;
    // TODO(9): Time a normal 1-ball shot from the rail starting to feed, then add margin. Long enough that a good shot never times out, short enough that a misfeed doesn't eat the auto.
    /** shoot() gives up this long after the rail started feeding. */
    public static double SHOOT_ONE_TIMEOUT_MS = 1500;
    // TODO(9): Time a full burst the same way.
    /** shootAll() gives up this long after the rail started feeding. */
    public static double SHOOT_ALL_TIMEOUT_MS = 3000;
    // TODO(9): shootAll with 4 balls: watch the last ball. Raise it until the last ball always reaches the wheel before the rail stops; lower it to end bursts sooner.
    /**
     * Mid-burst, shoot stays held this long after storage reads empty: the last ball has
     * left the beams then, but not yet reached the wheel, and letting go stops the rail at once.
     */
    public static double LAST_BALL_MS = 300;
    // TODO(9): Jam a ball on purpose and run shootAllWithRetry. Raise until the retry frees it, but balls must not come out of the intake.
    public static double RETRY_UNJAM_MS = 200;
    // TODO(9): Each retry can cost RETRY_UNJAM_MS + SHOOT_READY_TIMEOUT_MS + SHOOT_ALL_TIMEOUT_MS. Set to 0 if retries never fix anything.
    public static int SHOOT_RETRIES = 1;
    // TODO(9): Time the preload at Start a few times (the Driver Station's Shot line says what it waits on). Lower this once it always fires well inside it.
    /** shootPreload() waits this long for the first ball to feed before giving up, ms. */
    public static double PRELOAD_READY_TIMEOUT_MS = 15000;
    // TODO(9): Run shootAll with one ball sitting where no beam sees it. Lower this until that ball still always gets out.
    /** shootAll() with beams that never saw a ball: feed this long, then stop, ms. */
    public static double SHOOT_ALL_BLIND_FEED_MS = 1000;
    // TODO(9): Time a 4-ball preload burst from the first feed. Set this a little longer.
    /** shootPreload() with beams that never saw a ball: feed this long, then stop, ms. */
    public static double PRELOAD_BLIND_FEED_MS = 2000;
    // TODO(14): Time how long the flower intake takes to come all the way up (film it). Set this a little longer.
    /** flowerUp() waits this long for the flower intake to get up, ms, so a drive after it starts with the intake up. */
    public static double FLOWER_RAISE_MS = 400;

    private final Robot robot;
    /** shoot() counts from here, so it ends on its own ball and not on an earlier one. */
    private int shotsAtStart = 0;
    /** How long storage has read empty, for LAST_BALL_MS. Shared: only one shooting command runs at a time. */
    private final ElapsedTime emptyFor = new ElapsedTime();
    /** A shooting command has started and not ended yet, so afterShooting runs once per command. */
    private boolean shooting = false;
    private Runnable afterShooting = () -> {};
    /** Since the running shooting command started, and since its rail first fed, for the two time limits. */
    private final ElapsedTime sinceShootStart = new ElapsedTime();
    private final ElapsedTime sinceFirstFeed = new ElapsedTime();
    private boolean hasFed = false;

    public RobotCommands(Robot robot) {
        this.robot = robot;
    }

    // ---- Driving ----

    /**
     * Drives a straight line from wherever the robot is when the command starts to
     * the pose (written for red, flipped for blue). The heading turns evenly along
     * the way. Ends when the end of the line is reached, and the follower keeps
     * settling on that pose after that. It has no time limit, so use the other
     * driveTo if the robot could get stuck.
     */
    public Command driveTo(Pose redPose) {
        // Lazy, because the start point is only known when the command starts.
        return Commands.lazy(() -> straightLineTo(redPose)).requiring(robot.drive);
    }

    /** Same as driveTo, but gives up after timeoutMs and holds where it is. */
    public Command driveTo(Pose redPose, double timeoutMs) {
        return driveTo(redPose).raceWith(Commands.waitMs(timeoutMs));
    }

    /**
     * Runs any Pedro path, already in this alliance's field coordinates. Ends when the end of
     * the path is reached. If it is cancelled or timed out before that, the robot holds where it is.
     */
    public Command follow(Path path) {
        Follower follower = robot.drive.follower();
        // Ivy's follow() has no end(), so a cancelled follow would keep driving the path.
        // Only while a path is still being driven: a finished one already holds its end.
        return PedroCommands.follow(follower, path)
                .setEnd(endCondition -> {
                    if (endCondition == EndCondition.INTERRUPTED && follower.following()) follower.hold(follower.pose());
                })
                .requiring(robot.drive);
    }

    /**
     * Runs an AgateFlow drive and moves the flower intake to match its plan: down on
     * the stretches its Route marks with flowerIntakeDown(), up on all the others.
     * AgateFlow plans those stretches with the intake reaching further ahead, so the
     * robot's real shape matches what it planned for. A route that ends with such a
     * stretch leaves the intake down at its last stop, to pick up there; raise it with
     * flowerUp() after. If the drive ends any other way (no plan, out of time,
     * cancelled), the intake goes up, since every other plan has it up.
     *
     * Before the next drive, run flowerUp() (as below): it raises the intake and waits
     * for it. That drive is planned with the intake up from its start. Inside one Route,
     * AgateFlow already plans the stretch after a down stretch with the intake still
     * reaching out for its first AgateFlow.FLOWER_INTAKE_RAISE_RUN inches.
     *
     * <pre>
     * DriveRoute toFlower = agateFlow.driveTo(new Route().to(FLOWER).approach(FLOWER_DEGREES, 12).flowerIntakeDown());
     * sequential(commands.withFlowerIntake(toFlower), commands.waitUntilFull(1500), commands.flowerUp())
     * </pre>
     */
    public Command withFlowerIntake(DriveRoute drive) {
        FlowerIntakeFollower follower = new FlowerIntakeFollower(drive);
        // Never ends by itself: the drive ends the group.
        Command flower = Command.build()
                .setStart(follower::start)
                .setExecute(follower::execute)
                .setEnd(follower::end)
                .requiring(robot.flowerIntake);
        return Groups.deadline(drive, flower);
    }

    /** Keeps the flower intake where the drive's current stretch wants it (see withFlowerIntake). */
    private final class FlowerIntakeFollower {
        private final DriveRoute drive;
        private boolean started = false;
        /** Whether a stretch was seen yet, and whether it had the intake down. */
        private boolean known = false, down = false;

        FlowerIntakeFollower(DriveRoute drive) {
            this.drive = drive;
        }

        void start() {
            started = true;
            known = false;
        }

        void execute() {
            // Until the first plan is ready nobody knows the stretch, so leave the intake as it is.
            if (drive.plan() == null) return;
            boolean wanted = drive.flowerIntakeDown();
            // Moved only when the stretch changes. Full storage doesn't raise it; flowerUp() does.
            if (!known || wanted != down) robot.flowerIntake.setDown(wanted);
            known = true;
            down = wanted;
        }

        /** Safe to call twice, or without start: Ivy groups can end a command both ways. */
        void end(EndCondition endCondition) {
            if (started && drive.status() != DriveRoute.Status.ARRIVED) robot.flowerIntake.setDown(false);
            started = false;
        }
    }

    /**
     * Backs straight up from wherever the robot is when the command starts: inches along the
     * heading (written for red, flipped for blue), away from the intake, turning to that heading
     * on the way. So it works from any spot, like where a drive got stuck. Skipped, or cut
     * short, when storage is full. Gives up after timeoutMs. Holds where it is if cut short.
     */
    public Command backUp(double inches, double redHeadingDeg, double timeoutMs) {
        return Commands.lazy(() -> backUpFromHere(inches, redHeadingDeg))
                .raceWith(Commands.waitMs(timeoutMs), Commands.waitUntil(robot.storage::isFull))
                .requiring(robot.drive);
    }

    private Command backUpFromHere(double inches, double redHeadingDeg) {
        if (RobotState.alliance == null) {
            throw new IllegalStateException("No alliance picked, so backUp can't flip the heading.");
        }
        Follower follower = robot.drive.follower();
        Pose from = follower.pose();
        double heading = RobotState.alliance.fromRed(new Pose(0, 0, Math.toRadians(redHeadingDeg))).heading();
        Pose to = new Pose(from.x() - inches * Math.cos(heading), from.y() - inches * Math.sin(heading), heading);
        // The heading takes the short way round and is there by the middle of the line.
        double start = heading + Angles.wrapRadians(from.heading() - heading);
        Path line = new AtomicPath(new Line(new Pose(from.x(), from.y()), new Pose(to.x(), to.y()))).linear(start, heading, 0.5);
        return PedroCommands.follow(follower, line).setEnd(endCondition -> {
            if (endCondition == EndCondition.INTERRUPTED) follower.hold(follower.pose());
        });
    }

    private Command straightLineTo(Pose redPose) {
        if (RobotState.alliance == null) {
            throw new IllegalStateException("No alliance picked, so driveTo can't flip the pose.");
        }
        Follower follower = robot.drive.follower();
        Pose from = follower.pose();
        Pose to = RobotState.alliance.fromRed(redPose);

        // Pedro refuses a zero-length line. Already at the spot: just hold the target pose.
        if (Math.hypot(to.x() - from.x(), to.y() - from.y()) < 0.01) {
            return PedroCommands.hold(follower, to);
        }
        Path line = new AtomicPath(new Line(from, to)).linear(from, to);
        return PedroCommands.follow(follower, line).setEnd(endCondition -> {
            // Timed out or cancelled: stop chasing the target and hold still.
            if (endCondition == EndCondition.INTERRUPTED) follower.hold(follower.pose());
        });
    }

    // ---- Shooting ----
    // Shooting commands require the shooter, so only one of them runs at a time.

    /**
     * Runs each time a shooting command ends, however it ends. TeamZenithRobot uses it to set
     * Robot.aimFrom for the next shot stop, or Robot.wheelOff after the last shot.
     */
    public void afterShooting(Runnable action) {
        afterShooting = action;
    }

    /**
     * Every shooting command starts with this. A shot is always aimed from where the robot
     * really is, with the wheel on, whatever was preset for the drive here.
     */
    private void startShooting() {
        shooting = true;
        hasFed = false;
        sinceShootStart.reset();
        robot.aimFrom = null;
        robot.wheelOff = false;
        robot.quiet = false;
        robot.singleBallBursts = true;
    }

    /**
     * Fires one ball. Ends after the shot, right away if storage is empty, or when it is out
     * of time (SHOOT_READY_TIMEOUT_MS to start feeding, then SHOOT_ONE_TIMEOUT_MS). FireControl stops the rail the moment the shot is counted
     * (stopAfterOneShot), so the next ball isn't fed. That needs FireControl.SHOT_DIP_RPM
     * tuned: a shot that isn't counted keeps the rail feeding until the timeout.
     */
    /**
     * The running shooting command is out of time: SHOOT_READY_TIMEOUT_MS with the rail never
     * feeding, or feedTimeoutMs since it first fed. Two limits, because waiting for the wheel
     * (long from rest, at Start) and a burst that jams are different problems. One limit over
     * both ran out at Start before the wheel was up, and the preload was never fired.
     */
    private boolean outOfTime(double feedTimeoutMs) {
        if (!hasFed && robot.isFeeding()) {
            hasFed = true;
            sinceFirstFeed.reset();
        }
        if (hasFed) return sinceFirstFeed.milliseconds() > feedTimeoutMs;
        return sinceShootStart.milliseconds() > SHOOT_READY_TIMEOUT_MS;
    }

    public Command shoot() {
        Command fire = Command.build()
                .setStart(() -> {
                    startShooting();
                    robot.stopAfterOneShot = true;
                    shotsAtStart = robot.shotsFired();
                })
                // Held until our ball is counted. Not let go when storage reads empty: the ball has
                // left the beams then, but is still on its way to the wheel.
                .setExecute(() -> robot.shootHeld = robot.shotsFired() == shotsAtStart)
                .setDone(() -> (!robot.isFiring() && (robot.shotsFired() > shotsAtStart || robot.storage.isEmpty()))
                        || outOfTime(SHOOT_ONE_TIMEOUT_MS))
                .setEnd(endCondition -> stopShooting())
                .requiring(robot.shooter);
        return fire;
    }

    /**
     * Fires until the balls are out. It holds shoot from the start and fires as if loaded
     * (Robot.assumeLoaded): the beams sit at slots 1, 3 and 4, so a ball they miss used to end
     * this at once, with nothing fired.
     * - It gives up if the rail hasn't fed after SHOOT_READY_TIMEOUT_MS (wheel or turret not ready).
     * - Once feeding, it ends LAST_BALL_MS after storage reads empty; if the beams never saw a
     *   ball, after SHOOT_ALL_BLIND_FEED_MS; and at most SHOOT_ALL_TIMEOUT_MS after the first feed.
     */
    public Command shootAll() {
        return fireUntilOut(() -> SHOOT_READY_TIMEOUT_MS, () -> SHOOT_ALL_BLIND_FEED_MS);
    }

    /**
     * The preload, right at Start: shootAll with more patience.
     * - It waits up to PRELOAD_READY_TIMEOUT_MS for the wheel and turret to be ready (from
     *   rest the wheel is slow), not SHOOT_READY_TIMEOUT_MS.
     * - With beams that never saw a ball it feeds PRELOAD_BLIND_FEED_MS.
     */
    public Command shootPreload() {
        return fireUntilOut(() -> PRELOAD_READY_TIMEOUT_MS, () -> PRELOAD_BLIND_FEED_MS);
    }

    /** shootAll and shootPreload: hold shoot until the balls are out. The limits are read live (Panels). */
    private Command fireUntilOut(DoubleSupplier readyTimeoutMs, DoubleSupplier blindFeedMs) {
        final ElapsedTime emptyTime = new ElapsedTime();
        final ElapsedTime fedTime = new ElapsedTime();
        final boolean[] fed = {false}, sawBalls = {false};
        return Command.build()
                .setStart(() -> {
                    startShooting();
                    robot.assumeLoaded = true;
                    fed[0] = false;
                    sawBalls[0] = false;
                    emptyTime.reset();
                })
                .setExecute(() -> {
                    robot.shootHeld = true;
                    if (!robot.storage.isEmpty()) {
                        sawBalls[0] = true;
                        emptyTime.reset();
                    }
                    if (!fed[0] && robot.isFeeding()) {
                        fed[0] = true;
                        fedTime.reset();
                    }
                })
                .setDone(() -> {
                    if (!fed[0]) return sinceShootStart.milliseconds() > readyTimeoutMs.getAsDouble();
                    if (fedTime.milliseconds() > SHOOT_ALL_TIMEOUT_MS) return true;
                    if (sawBalls[0]) return robot.storage.isEmpty() && emptyTime.milliseconds() > LAST_BALL_MS;
                    return fedTime.milliseconds() > blindFeedMs.getAsDouble();
                })
                .setEnd(endCondition -> stopShooting())
                .requiring(robot.shooter);
    }

    /**
     * shootAll. If balls are still stored after it (a jam made it time out), runs the
     * rail backwards for RETRY_UNJAM_MS and tries shootAll again, up to SHOOT_RETRIES times.
     */
    public Command shootAllWithRetry() {
        return new Retry(
                shootAll(),
                Groups.sequential(unjam(RETRY_UNJAM_MS), shootAll()),
                robot.storage::isEmpty,
                SHOOT_RETRIES);
    }

    /**
     * Shoots whenever a ball is stored and never ends by itself, so run it alongside
     * a drive command (see sweepAndShoot). Shoot is let go once storage is empty
     * (LAST_BALL_MS after it reads empty), so the rail can collect between bursts.
     */
    public Command shootContinuous() {
        return Commands.infinite(this::holdShootWhileBallsLeft)
                .setStart(this::startShooting)
                .setEnd(endCondition -> stopShooting())
                .requiring(robot.shooter);
    }

    /** Runs the drive command with shootContinuous alongside, and ends when the drive ends. */
    public Command sweepAndShoot(Command drive) {
        return Groups.deadline(drive, shootContinuous());
    }

    /**
     * Holds shoot while a ball is stored, and for LAST_BALL_MS after storage reads empty
     * during a burst. Letting go stops the rail at once (FireControl), so letting go the
     * moment storage reads empty could leave the last ball at slot 1.
     */
    private void holdShootWhileBallsLeft() {
        boolean empty = robot.storage.isEmpty();
        if (!empty) emptyFor.reset();
        robot.shootHeld = !empty || (robot.isFiring() && emptyFor.milliseconds() < LAST_BALL_MS);
    }

    /** Safe to call twice, or on a command that never started: Ivy groups can end a command both ways. */
    private void stopShooting() {
        robot.shootHeld = false;
        robot.singleBallBursts = false;
        robot.stopAfterOneShot = false;
        robot.assumeLoaded = false;
        if (shooting) {
            shooting = false;
            afterShooting.run();
        }
    }

    // ---- Parking ----

    /**
     * Makes sure auto ends parked, whatever is running then (see agateflow/ParkGuard).
     * It stops every command here (each requires one of these subsystems) and holds
     * the flower intake up for the whole park drive: AgateFlow sizes the robot with
     * it up, and at the park drive's priority nothing else can lower it.
     *
     * @param agateFlow   made with robot.drive as its drive requirement
     * @param secondsLeft seconds left in auto, like {@code () -> 30 - matchTime.seconds()}
     */
    public ParkGuard parkGuard(AgateFlowCommands agateFlow, Route parkRoute, DoubleSupplier secondsLeft) {
        Runnable up = () -> robot.flowerIntake.setDown(false);
        Command holdFlowerUp = Commands.infinite(up).setStart(up).requiring(robot.flowerIntake);
        return new ParkGuard(agateFlow, parkRoute, secondsLeft, robot.shooter, robot.intake, robot.transfer, robot.flowerIntake)
                .whileParking(holdFlowerUp)
                .flowerIntakeDown(robot.flowerIntake::isDown);
    }

    // ---- Intake and rail ----

    public Command flowerDown() {
        return Commands.instant(() -> robot.flowerIntake.setDown(true)).requiring(robot.flowerIntake);
    }

    /**
     * Raises the flower intake and waits FLOWER_RAISE_MS for it to get up, so a drive
     * started after this has the intake up, as AgateFlow plans it.
     */
    public Command flowerUp() {
        return Groups.sequential(
                Commands.instant(() -> robot.flowerIntake.setDown(false)).requiring(robot.flowerIntake),
                Commands.waitMs(FLOWER_RAISE_MS));
    }

    /** Waits until storage is full or timeoutMs passes. The rail collects on its own while this waits. */
    public Command waitUntilFull(double timeoutMs) {
        return Commands.waitUntil(robot.storage::isFull).raceWith(Commands.waitMs(timeoutMs));
    }

    /**
     * Waits until the hive camera sees the HIVE tip (the up cell changes) after this starts, or
     * timeoutMs passes. With no Limelight, or the HIVE out of the camera's view, it runs to the timeout.
     */
    public Command waitForTip(double timeoutMs) {
        int[] tipsAtStart = new int[1];
        return Groups.sequential(
                Commands.instant(() -> tipsAtStart[0] = robot.hiveCamera.tips()),
                Commands.waitUntil(() -> robot.hiveCamera.tips() > tipsAtStart[0]).raceWith(Commands.waitMs(timeoutMs)));
    }

    /**
     * Waits, stopped, until the hive camera sees the cell up (its tags in view and held for
     * HiveCamera.CONFIRM_MS), or timeoutMs passes. Unlike lookForCell it never gives up early:
     * not seeing the cell for LOOK_MS ends a look, but here it only means keep waiting, so the
     * whole timeout is spent while it isn't seen. It clears aimFrom and wheelOff so the turret
     * aims live at the cell on the robot's half, where the camera can see it. With no Limelight,
     * or the cell out of the camera's view, it runs to the timeout. The cell is field-true, not
     * written for red.
     */
    public Command waitForCellUp(Cell cell, double timeoutMs) {
        return waitForCellUp(cell, timeoutMs, () -> false);
    }

    /** As above, and it also ends the moment giveUp is true (say, when it is the last time to go elsewhere). */
    public Command waitForCellUp(Cell cell, double timeoutMs, BooleanSupplier giveUp) {
        return Groups.sequential(
                Commands.instant(() -> {
                    robot.aimFrom = null;
                    robot.wheelOff = false;
                }),
                Commands.waitUntil(() -> robot.hiveCamera.upCell() == cell && robot.hiveCamera.sees(cell) || giveUp.getAsBoolean())
                        .raceWith(Commands.waitMs(timeoutMs)));
    }

    /**
     * Run with the robot stopped on the cell's side, at a stop from which the camera sees it. The
     * camera rides on the turret (tilted up 32 degrees), so it only looks at a cell while the
     * turret aims there: this clears aimFrom and wheelOff so the turret aims live at the cell on
     * the robot's half, and the "not seen" clock only runs while that cell is this one and the
     * turret points at it (Robot.pointsAtAim: with a locked turret, the robot has turned onto it). Auto presets the turret at the cell on the drive there (ShotStops
     * counts a look as an aim stop), so it is normally on target at once. Ends when the camera
     * sees the cell up (not before watchMs: right after our own shots, the HIVE may still tip),
     * or after HiveCamera.LOOK_MS of aimed, fresh frames without it, when it calls the cell down
     * (the other one up). At timeoutMs with neither (no Limelight, wrong half, turret never on
     * target) the up cell is left as it was. It ends at once, deciding nothing, at a stop where
     * the camera can't see the cell (lookSpot). HiveCamera won't infer before it has read any
     * HIVE tag. A look that can see the cell starts by forgetting the camera's last answer, so a
     * stale one can't pass for this look's. The cell is field-true, not written for red.
     */
    public Command lookForCell(Cell cell, double timeoutMs, double watchMs) {
        ElapsedTime watching = new ElapsedTime();
        return Groups.sequential(
                Commands.instant(() -> {
                    robot.aimFrom = null;
                    robot.wheelOff = false;
                    // From a stop that can see the cell, only what the camera sees now counts, not an
                    // earlier sighting (otherwise a look that decides nothing leaves a stale "up").
                    // From one that can't, the look decides nothing and the old answer stays.
                    if (lookSpot(cell)) robot.hiveCamera.forgetAnswer();
                    robot.hiveCamera.lookingAt(cell);
                    watching.reset();
                }),
                Commands.waitUntil(() -> {
                    if (!lookSpot(cell)) return true;
                    boolean aimedThere = robot.shootingZoneCell() == cell && robot.pointsAtAim();
                    if (!aimedThere) robot.hiveCamera.lookingAt(cell);
                    boolean seenUp = robot.hiveCamera.upCell() == cell && robot.hiveCamera.sees(cell);
                    return seenUp && watching.milliseconds() >= watchMs
                            || robot.hiveCamera.unseenForMs(cell) >= HiveCamera.LOOK_MS;
                }).raceWith(Commands.waitMs(timeoutMs)),
                Commands.instant(() -> {
                    if (!robot.hiveCamera.sees(cell)) robot.hiveCamera.inferDown(cell);
                }));
    }

    /**
     * Can the camera see this cell's tags from where the robot is? Behind the first tile line
     * from the wall behind the cell (HiveCamera.LOOK_LINE_IN; closer in, the tags are too steep
     * above the tilted camera) and within HiveCamera.MAX_LOOK_DISTANCE_IN of it. The audience
     * wall is y 0 for both alliances, so this needs no flip. False with a NaN pose or no alliance.
     */
    private boolean lookSpot(Cell cell) {
        if (RobotState.alliance == null) return false;
        Pose pose = robot.drive.pose();
        boolean behindLine = cell == Cell.AUDIENCE
                ? pose.y() <= HiveCamera.LOOK_LINE_IN
                : pose.y() >= Field.SIZE - HiveCamera.LOOK_LINE_IN;
        Pose target = Field.cellTarget(RobotState.alliance, cell);
        double distance = Math.hypot(target.x() - pose.x(), target.y() - pose.y());
        return behindLine && distance <= HiveCamera.MAX_LOOK_DISTANCE_IN; // NaN compares false
    }

    /** Runs the rail and intake backwards for ms, then lets go, even if the command is cancelled. */
    public Command unjam(double ms) {
        // This never finishes by itself. The race ends it when the wait is over.
        Command hold = Command.build()
                .setStart(() -> robot.unjamHeld = true)
                .setEnd(endCondition -> robot.unjamHeld = false);
        return hold.raceWith(Commands.waitMs(ms)).requiring(robot.intake, robot.transfer);
    }
}
