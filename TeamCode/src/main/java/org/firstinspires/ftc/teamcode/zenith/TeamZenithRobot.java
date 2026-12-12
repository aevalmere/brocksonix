package org.firstinspires.ftc.teamcode.zenith;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.pedropathing.ivy.groups.Groups;
import com.pedropathing.ivy.pedro.PedroCommands;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.AtomicPath;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.curves.Line;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.agateflow.AgateFlowCommands;
import org.firstinspires.ftc.teamcode.agateflow.ParkGuard;
import org.firstinspires.ftc.teamcode.agateflow.Route;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Cell;
import org.firstinspires.ftc.teamcode.opmodes.teleop.MainTeleOp;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.RobotState;
import org.firstinspires.ftc.teamcode.robot.subsystems.HiveCamera;
import org.firstinspires.ftc.teamcode.robot.commands.RobotCommands;
import org.horizon36596.zenith.AutoFile;
import org.horizon36596.zenith.ivy.AutoFromFile;
import org.horizon36596.zenith.ivy.NamedCommands;
import org.horizon36596.zenith.ivy.RobotTimeout;
import org.horizon36596.zenith.ivy.ZenithRobot;

import org.firstinspires.ftc.teamcode.robot.commands.StallRecovery;
import org.firstinspires.ftc.teamcode.util.Angles;

import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.function.BooleanSupplier;

/**
 * Our robot as Zenith's runtime sees it (zenith.json, deploy.robotClass). An auto file
 * drives paths through Pedro and calls our RobotCommands by name; Robot does the rest,
 * exactly as in AutoTemplate.
 *
 * - Loop: Zenith runs periodic(), Scheduler.execute(), then afterLoop(). periodic() does
 *   nothing and afterLoop() calls robot.update(), so the order is ours (commands, then
 *   robot.update()) and the follower is updated once per loop, inside Robot.update().
 * - Init writes no motor, and one servo position: the flower intake goes up (R103 allows a
 *   servo set to a still position in INIT), so it is up before the first drive. Not in a
 *   Path Only auto, which sends no servo signal at all.
 * - "pushTo" drives a straight line to a field spot that may be past a wall, so the robot stays
 *   pressed on the wall (the GARDEN sweep); it ends on full storage, a stall or its time limit.
 * - "settle" waits until the robot is on the end of the path it just drove (before a shot or a
 *   FLOWER), and "backUp" backs straight up from wherever the robot is (the GARDEN bounce).
 * - A path step can end on "stalled" or "fullOrStalled": the robot stopped moving on the path
 *   (the flower intake against a FLOWER, the front against a wall), so it doesn't push to its timeout.
 * - Alliance: Zenith flips a pose for blue through mirror(), once (see ZenithAuto.alliance).
 *   So the start pose goes to Robot.setPose, not Robot.setStartPose, which would flip it again.
 *   It is trusted, so Robot.update() saves it to RobotState every loop for Main TeleOp.
 * - Command names in a file are the RobotCommands method names (registerCommands).
 * - Every path ends: Zenith's FollowPath holds the robot when it is cut off, and a path step
 *   without its own timeoutS gets PATH_TIMEOUT_SECONDS (step()).
 * - A path step named in COAST_STOP_STEPS coasts down to its end instead of braking from full
 *   speed (coastStop): a hard stop after a long fast drive tipped the robot.
 * - A path's speedFraction becomes a Foresight maxPathSpeed limit on that path (atSpeed).
 *   robot.stop() at the end puts it back, as in AutoTemplate.
 * - Parking: with a park pose (the waypoint "park-" + auto name, see ZenithAuto), a
 *   ParkGuard watches the clock from Start. When the time left gets down to its park
 *   estimate plus ParkGuard.MARGIN_SECONDS (or ParkGuard.MIN_PARK_LEAD_SECONDS), it
 *   interrupts the routine and drives there (a QuickPath curve, see ParkGuard.QUICK_PARK), trying again until parked.
 *   A routine that finishes early just waits; the guard still parks at that time.
 * - Battery: the file says where every shot is taken (ShotStops), so while the robot drives
 *   to a shot stop the turret already points for it and the wheel already runs at its RPM
 *   (Robot.aimFrom), instead of both following the HIVE the whole way. The shooting command
 *   itself aims live, from where the robot really stopped. After the last shooting command
 *   the wheel is off (Robot.wheelOff), so a sweep or a park doesn't spin it for nothing.
 *   PRESET_AIM and WHEEL_OFF_AFTER_LAST_SHOT turn each off.
 */
@Configurable
public class TeamZenithRobot implements ZenithRobot {
    // TODO(9): Time the longest path in your autos at full speed, then add margin. Too short cuts real paths; too long lets a stuck robot push.
    /**
     * A path step with no timeoutS of its own gives up after this many seconds at full speed,
     * longer when slower (divided by its speedFraction), and holds where it is. Read when the
     * routine is built, at init.
     */
    public static double PATH_TIMEOUT_SECONDS = 6;
    /** Log the pose every LOG_MS to the match log (logPose). */
    public static boolean LOG_POSES = true;
    public static double LOG_MS = 100;
    private final ElapsedTime sinceLog = new ElapsedTime();
    private ElapsedTime logStart = null;
    private boolean logBroken = false;
    /** Path steps whose id starts with STALL_RECOVERY_PREFIX get unstuck when a ball wedges them against a wall (StallRecovery). */
    public static boolean STALL_RECOVERY = true;
    public static String STALL_RECOVERY_PREFIX = "sweep";

    // TODO(9): Run Solo Auto and watch the stop before the far-wall FLOWER. Still tips: lower COAST_DOWN_TO_SPEED. Too slow: raise it, or raise COAST_DECEL_SCALE.
    /**
     * Path steps with these ids (comma separated) coast down to their end: Foresight lets the
     * robot roll down to COAST_DOWN_TO_SPEED (in/s) by the end of the path, slowing no harder than
     * COAST_DECEL_SCALE x the robot's own coasting deceleration (the tune's natural deceleration,
     * 1 = power off), and only then brakes. The last brake and the hold on the end pose are the
     * usual ones, so the stop is as exact as any other. Empty: every path brakes from full speed.
     * Read when each path step starts.
     */
    public static String COAST_STOP_STEPS = "gardenToShootStop,audienceToFarStop,allianceFlowerToFarStop";
    public static double COAST_DECEL_SCALE = 1.0;
    public static double COAST_DOWN_TO_SPEED = 15;

    /**
     * While driving to a shot stop, hold the turret and wheel at that stop's aim. Off: aim at
     * the HIVE live the whole auto, as TeleOp does. Read at Start and each time a shooting command ends.
     */
    public static boolean PRESET_AIM = true;
    /** Turn the wheel off once the file has no shooting command left. Read at the same times. */
    public static boolean WHEEL_OFF_AFTER_LAST_SHOT = true;

    // TODO(9): Drive into a FLOWER with the flower intake down. Lower these until the drive-in ends within about half a second of touching, but never while it is still speeding up.
    /** For the "stalled" end condition: on a path, slower than this (in/s) counts as stopped. */
    public static double STALLED_SPEED = 2;
    /** Stopped this long (ms) on a path is stalled. Also how long a path gets to start moving. */
    public static double STALLED_MS = 400;
    /** Since the robot last moved faster than STALLED_SPEED, or was not on a path. */
    private final ElapsedTime sinceMoving = new ElapsedTime();
    /** The last path ended because the robot stalled (the "lastPathStalled" condition). The next path clears it. */
    private boolean lastPathStalled = false;
    /** The path the follower drove last, and where it ends: what "settle" waits to reach. */
    private Path lastPath;
    private Pose lastPathEnd;

    // TODO(9): Watch the Settle line on the Driver Station after a run. Tighten these until shots and FLOWER drive-ins are repeatable; loosen them if settle always runs out of time.
    /** "settle" is done once the robot is this close to the end of the path it just drove (in., deg) and this slow (in/s). */
    public static double SETTLE_IN = 0.75;
    public static double SETTLE_DEG = 1.5;
    public static double SETTLE_SPEED = 2;
    /** What the last settle ended on, for the Driver Station. */
    private String settleResult = "";

    /** AUTO is 30 s (BIOBUZZ manual). The ParkGuard counts down from Start with this. */
    public static final double AUTO_SECONDS = 30;

    private AutoFromFile opMode;
    private Robot robot;
    private RobotCommands commands;
    /** The alliance the routine is built for. Null while none is picked: ZenithAuto won't start then. */
    private Alliance builtFor;
    /** The start pose, already on our field and on this alliance's side. */
    private Pose startPose;
    /** Every step in the file by its id, so step() can find each path step's timeout and speed. */
    private final Map<String, AutoFile.Step> steps = new HashMap<>();
    private ElapsedTime sinceTelemetry;
    /** Where this auto parks, on our field, written for red. Null: no ParkGuard. */
    private Pose parkPose;
    /** Telemetry line while there is no ParkGuard. */
    private String parkProblem = "";
    private ParkGuard park;

    /** The ParkGuard, or null (no park pose, or before Start). */
    protected ParkGuard parkGuard() {
        return park;
    }
    private ElapsedTime sinceStart;
    /** Where the file's shots are taken from (file frame). */
    private ShotStops shotStops;
    /** The shooting or look step that started last. Null until the first one starts. */
    private String shotStep;

    /** zenith deploy's OpModes build it with no arguments. */
    public TeamZenithRobot() {}

    @Override
    public void init(AutoFromFile opMode) {
        if (!(opMode instanceof ZenithAuto)) {
            throw new IllegalStateException(opMode.getClass().getSimpleName() + " must extend ZenithAuto"
                    + " (zenith.json deploy.opModeBase): it moves Zenith's poses onto our field and picks the alliance.");
        }
        this.opMode = opMode;
        robot = ((ZenithAuto) opMode).sharedRobot();
        commands = new RobotCommands(robot);
        builtFor = RobotState.alliance;
        sinceTelemetry = new ElapsedTime();
        steps.clear();
        addSteps(opMode.spec().steps);
        // A file with no commands (Path Only) tests the drive: only the drivetrain gets power, and the flower intake is held up.
        robot.driveOnly = true;
        for (AutoFile.Step step : steps.values()) {
            if (step instanceof AutoFile.CommandStep) robot.driveOnly = false;
        }
        // The flower intake goes up now, in INIT, in a Path Only auto too. It starts up (not down), so this sends UP_POSITION once.
        robot.flowerIntake.update();
        shotStops = ShotStops.of(opMode.spec().startPose, opMode.spec().steps);
        shotStep = null;
        commands.afterShooting(this::presetNextShot);

        ZenithAuto zenithAuto = (ZenithAuto) opMode;
        if (!zenithAuto.parkGuardOn()) {
            parkPose = null;
            parkProblem = "Park: off";
        } else {
            parkPose = zenithAuto.loadParkPose();
            parkProblem = zenithAuto.parkPoseProblem;
            // Built here, at init, while the follower is idle. Built once: init runs again for the other alliance.
            if (parkPose != null) zenithAuto.agateFlow();
        }
    }

    private void addSteps(List<AutoFile.Step> list) {
        for (AutoFile.Step step : list) {
            steps.put(step.id, step);
            if (step instanceof AutoFile.SequenceStep) addSteps(((AutoFile.SequenceStep) step).steps);
            if (step instanceof AutoFile.ParallelStep) addSteps(((AutoFile.ParallelStep) step).steps);
            if (step instanceof AutoFile.BranchStep) {
                addSteps(((AutoFile.BranchStep) step).then);
                addSteps(((AutoFile.BranchStep) step).otherwise);
            }
        }
    }

    /**
     * The names an auto file can use. Each is the RobotCommands method it calls, so a file
     * reads like AutoTemplate's routine. A file can only pass numbers, so the methods that
     * take a pose, a path or another command (driveTo, follow, sweepAndShoot, ...) are not
     * here: driving is the file's own path steps.
     */
    @Override
    public void registerCommands(AutoFromFile opMode) {
        NamedCommands.register("shoot", (args, ctx) -> commands.shoot());
        NamedCommands.register("shootAll", (args, ctx) -> commands.shootAll());
        NamedCommands.register("shootPreload", (args, ctx) -> commands.shootPreload());
        NamedCommands.register("shootAllWithRetry", (args, ctx) -> commands.shootAllWithRetry());
        // Never ends by itself: put it in a parallel step whose deadline is a path.
        NamedCommands.register("shootContinuous", (args, ctx) -> commands.shootContinuous());
        NamedCommands.register("flowerDown", (args, ctx) -> commands.flowerDown());
        NamedCommands.register("flowerUp", (args, ctx) -> commands.flowerUp());
        NamedCommands.register("waitUntilFull", (args, ctx) ->
                commands.waitUntilFull(NamedCommands.argDouble(args, "waitUntilFull", "timeoutMs")));
        NamedCommands.register("waitForTip", (args, ctx) ->
                commands.waitForTip(NamedCommands.argDouble(args, "waitForTip", "timeoutMs")));
        // Look at one cell from a stop under it: seen means up, not seen for LOOK_MS means down. Written for red.
        // A look is an aim stop (ShotStops): when it ends, the turret is preset for the next shot or look.
        NamedCommands.register("lookForFarCell", (args, ctx) -> Groups.sequential(
                commands.lookForCell(fieldCell(Cell.FAR), NamedCommands.argDouble(args, "lookForFarCell", "timeoutMs"),
                        NamedCommands.argDouble(args, "lookForFarCell", "watchMs")),
                Commands.instant(this::presetNextShot)));
        NamedCommands.register("lookForAudienceCell", (args, ctx) -> Groups.sequential(
                commands.lookForCell(fieldCell(Cell.AUDIENCE), NamedCommands.argDouble(args, "lookForAudienceCell", "timeoutMs"),
                        NamedCommands.argDouble(args, "lookForAudienceCell", "watchMs")),
                Commands.instant(this::presetNextShot)));
        NamedCommands.registerCondition("farCellUp", () -> cellUp(Cell.FAR));
        NamedCommands.registerCondition("audienceCellUp", () -> cellUp(Cell.AUDIENCE));
        NamedCommands.register("unjam", (args, ctx) ->
                commands.unjam(NamedCommands.argDouble(args, "unjam", "ms")));

        // For branch, "wait until" and a path's endCondition.
        NamedCommands.registerCondition("storageEmpty", () -> robot.storage.isEmpty());
        NamedCommands.registerCondition("storageFull", () -> robot.storage.isFull());
        NamedCommands.registerCondition("canFire", () -> robot.canFire());
        NamedCommands.register("backUp", (args, ctx) -> commands.backUp(NamedCommands.argDouble(args, "backUp", "inches"),
                NamedCommands.argDouble(args, "backUp", "headingDeg"), NamedCommands.argDouble(args, "backUp", "timeoutMs")));
        NamedCommands.register("settle", (args, ctx) -> settle(NamedCommands.argDouble(args, "settle", "timeoutMs")));
        NamedCommands.register("pushTo", (args, ctx) -> pushTo(NamedCommands.argDouble(args, "pushTo", "x"),
                NamedCommands.argDouble(args, "pushTo", "y"), NamedCommands.argDouble(args, "pushTo", "headingDeg"),
                NamedCommands.argDouble(args, "pushTo", "speed"), NamedCommands.argDouble(args, "pushTo", "timeoutMs")));
        NamedCommands.registerCondition("stalled", this::stalled);
        NamedCommands.registerCondition("lastPathStalled", () -> lastPathStalled);
        NamedCommands.registerCondition("fullOrStalled", () -> robot.storage.isFull() || stalled());
    }

    @Override
    public Follower follower() {
        return robot.drive.follower();
    }

    /** What every path step requires: the same object RobotCommands' drives require, so two drives never run at once. */
    @Override
    public Object drive() {
        return robot.drive;
    }

    @Override
    public String runningAlliance() {
        // No alliance yet: build the file as written. ZenithAuto builds it again once one is picked.
        return builtFor != null ? builtFor.name() : opMode.spec().alliance;
    }

    /** Blue's half is red's spun 180° about the center, so Alliance.fromRed flips either way. */
    @Override
    public Pose mirror(Pose pose) {
        return Alliance.BLUE.fromRed(pose);
    }

    @Override
    public void setStartPose(Pose pose) {
        startPose = pose;
        if (builtFor != null) robot.setPose(pose, true);
    }

    /** Set again at start, as AutoTemplate does, so anything the localizer drifted while waiting is dropped. */
    @Override
    public void onStart(AutoFromFile opMode) {
        robot.setPose(startPose, true);
        // For the Reset auto, which drives back to this start.
        RobotState.noteAuto(((ZenithAuto) opMode).fileName(), startPose);
        sinceStart = new ElapsedTime();
        shotStep = null;
        presetNextShot();
        if (parkPose != null) {
            // Route poses are written for red: AgateFlow flips the park pose for blue itself.
            park = commands.parkGuard(((ZenithAuto) opMode).agateFlow(), new Route().to(parkPose),
                    () -> AUTO_SECONDS - sinceStart.seconds());
        }
    }

    /**
     * Sets the robot up for the drive to the next shot or look: its turret angle and RPM held on
     * the way (a look's stop pre-aims the turret, and so the camera, at that cell), or live aiming
     * where the file doesn't say where it is taken, or the wheel off when no shooting command is
     * left. Runs at Start and each time a shooting command or a look ends.
     */
    private void presetNextShot() {
        boolean shotsLeft = shotStops.anyAfter(shotStep);
        Pose filePose = PRESET_AIM ? shotStops.poseAfter(shotStep) : null;
        // alliance() moves the file's pose onto our field and flips it for blue, once.
        robot.aimFrom = filePose != null ? opMode.alliance(filePose) : null;
        robot.wheelOff = WHEEL_OFF_AFTER_LAST_SHOT && !shotsLeft;
    }

    /**
     * Runs before Scheduler.execute(), so a park that starts this loop runs this loop. It
     * doesn't update the follower: robot.update() in afterLoop does, and twice would be wrong.
     */
    @Override
    public void periodic(AutoFromFile opMode) {
        if (park != null) park.update();
    }

    /**
     * The hive camera sees this cell up. The cell is written for red, like the rest of an auto
     * file: blue's field is spun 180 degrees, so for blue "far" is the audience cell. False
     * until the camera has seen the HIVE.
     */
    private boolean cellUp(Cell redCell) {
        Cell up = robot.hiveCamera.upCell();
        return up != null && up == fieldCell(redCell);
    }

    /** A cell written for red, as it is on this alliance's field: blue's far is the audience cell. */
    private static Cell fieldCell(Cell redCell) {
        return RobotState.alliance == Alliance.BLUE ? HiveCamera.other(redCell) : redCell;
    }

    /**
     * On a path but not moving for STALLED_MS: something holds the robot short of the path's end.
     * A path that just started has STALLED_MS to get going, since the timer runs from the last
     * loop it was moving or off a path (afterLoop).
     */
    private boolean stalled() {
        boolean stalled = follower().following() && sinceMoving.milliseconds() >= STALLED_MS;
        if (stalled) lastPathStalled = true;
        return stalled;
    }

    /**
     * Drives a straight line from wherever the robot is to a spot on our field (inches, written
     * for red, flipped for blue), turning to headingDeg over the first fifth and holding it.
     * The spot may be past a wall: a path step can't be (Zenith refuses it, PERIMETER), and a
     * lane that only just touches the wall let the robot drift off it. Aimed past the wall, the
     * follower keeps pushing the robot onto it the whole way (the GARDEN sweep).
     * Ends when storage is full, when the robot stops moving (stalled), or after timeoutMs,
     * and holds where it is.
     */
    private Command pushTo(double redX, double redY, double redHeadingDeg, double speed, double timeoutMs) {
        return Commands.lazy(() -> pushFromHere(redX, redY, redHeadingDeg, speed))
                .raceWith(Commands.waitMs(timeoutMs), Commands.waitUntil(() -> robot.storage.isFull() || stalled()))
                .requiring(robot.drive);
    }

    private Command pushFromHere(double redX, double redY, double redHeadingDeg, double speed) {
        if (RobotState.alliance == null) {
            throw new IllegalStateException("No alliance picked, so pushTo can't flip the pose.");
        }
        Follower follower = follower();
        Pose from = follower.pose();
        Pose to = RobotState.alliance.fromRed(new Pose(redX, redY, Math.toRadians(redHeadingDeg)));
        // Pedro refuses a zero-length line. Already at the spot: just hold it.
        if (Math.hypot(to.x() - from.x(), to.y() - from.y()) < 0.01) return PedroCommands.hold(follower, to);
        // The heading takes the short way round.
        double start = to.heading() + Angles.wrapRadians(from.heading() - to.heading());
        Path line = new AtomicPath(new Line(new Pose(from.x(), from.y()), new Pose(to.x(), to.y())))
                .linear(start, to.heading(), 0.2);
        return PedroCommands.follow(follower, atSpeed(line, speed)).setEnd(endCondition -> {
            if (endCondition == EndCondition.INTERRUPTED) follower.hold(follower.pose());
        });
    }

    /**
     * Waits until the robot really is where the path it just drove ends. A path step is over
     * about 2.5 % before its end (Pedro's parametric end), with the robot still moving; the
     * follower then holds the end pose and pulls the robot onto it. A shot or a drive into a
     * FLOWER started right away would start from wherever the robot was at that moment.
     * Gives up after timeoutMs, so a robot that can't quite get there still goes on.
     */
    private Command settle(double timeoutMs) {
        ElapsedTime waited = new ElapsedTime();
        return Commands.waitUntil(this::settled).raceWith(Commands.waitMs(timeoutMs))
                .setStart(waited::reset)
                .setEnd(endCondition -> settleResult = String.format(java.util.Locale.US, "%s after %.2f s, %s",
                        settled() ? "there" : "NOT there", waited.seconds(), settleError()));
    }

    private boolean settled() {
        return isSettled(robot.drive.pose(), follower().velocity(), lastPathEnd);
    }

    /**
     * "settle"'s test: within SETTLE_IN and SETTLE_DEG of the end and slower than SETTLE_SPEED.
     * No end (no path driven yet): settled. Public so Remote Tune's "run settle" uses the same rule.
     */
    public static boolean isSettled(Pose pose, Velocity velocity, Pose end) {
        if (end == null) return true;
        return Math.hypot(pose.x() - end.x(), pose.y() - end.y()) <= SETTLE_IN
                && Math.abs(Math.toDegrees(Angles.wrapRadians(pose.heading() - end.heading()))) <= SETTLE_DEG
                && Math.hypot(velocity.vx, velocity.vy) <= SETTLE_SPEED;
    }

    /** How far the robot is from the end of the last path, for the Driver Station. */
    private String settleError() {
        if (lastPathEnd == null) return "no path yet";
        Pose pose = robot.drive.pose();
        return String.format(java.util.Locale.US, "%.1f in, %.1f deg off",
                Math.hypot(pose.x() - lastPathEnd.x(), pose.y() - lastPathEnd.y()),
                Math.toDegrees(Angles.wrapRadians(pose.heading() - lastPathEnd.heading())));
    }

    /** Runs right after Scheduler.execute(), so commands set what to do and robot.update() does it this same loop. */
    @Override
    public void afterLoop(AutoFromFile opMode) {
        robot.update();
        Velocity velocity = follower().velocity();
        if (!follower().following() || Math.hypot(velocity.vx, velocity.vy) >= STALLED_SPEED) sinceMoving.reset();
        Path path = follower().currentPath();
        if (follower().following() && path != null && path != lastPath) {
            // A new path: remember where it ends, and it hasn't stalled yet.
            lastPath = path;
            lastPathEnd = path.endPose();
            lastPathStalled = false;
        }
        logPose();
        // MainTeleOp.FULL_TELEMETRY and TELEMETRY_INTERVAL_MS set the auto's telemetry too.
        if (MainTeleOp.FULL_TELEMETRY || sinceTelemetry.milliseconds() >= MainTeleOp.TELEMETRY_INTERVAL_MS) {
            sinceTelemetry.reset();
            robot.addWarnings(opMode.telemetry);
            opMode.telemetry.addLine("Shot: " + robot.shotStatus());
            if (!settleResult.isEmpty()) opMode.telemetry.addLine("Settle: " + settleResult);
            opMode.telemetry.addLine(park != null ? park.describe() : parkProblem);
            if (MainTeleOp.FULL_TELEMETRY) robot.addTelemetry(opMode.telemetry);
            opMode.telemetry.update();
        }
    }

    /**
     * Every LOG_MS, one logcat line (tag ZenithAuto, saved in the match log on the Control Hub,
     * /sdcard/FIRST/matchlogs/): time since Start, where the robot thinks it is, the follower's
     * mode and the park guard's state. After a run, compare it with where the robot really ended.
     * Off in the desktop tests, where Android's log isn't there.
     */
    private void logPose() {
        if (!LOG_POSES || logBroken || sinceLog.milliseconds() < LOG_MS) return;
        sinceLog.reset();
        if (logStart == null) logStart = new ElapsedTime();
        Pose p = robot.drive.pose();
        Follower f = follower();
        String line = String.format(java.util.Locale.US, "t=%.2f pose=(%.2f, %.2f, %.1f) trusted=%s mode=%s remaining=%.1f park=%s",
                logStart.seconds(), p.x(), p.y(), Math.toDegrees(p.heading()), robot.canFire(), f.mode(),
                f.following() ? f.remainingDistance() : 0.0,
                park != null ? park.describe().replace('\n', '|') : parkProblem);
        try {
            com.qualcomm.robotcore.util.RobotLog.ii("ZenithAuto", line);
        } catch (RuntimeException notOnARobot) {
            logBroken = true;
        }
    }

    /** Auto usually ends in the middle of a path. This puts back its speed limit, so it can't slow down the next OpMode. */
    @Override
    public void onStop(AutoFromFile opMode) {
        if (robot != null) robot.stop();
    }

    /**
     * Foresight's maxPathSpeed is a fraction of the robot's top speed, so the file's
     * speedFraction goes straight in, as a Modifier on this one path.
     */
    @Override
    public Path atSpeed(Path path, double speedFraction) {
        Follower follower = follower();
        if (speedFraction >= 1 || !(follower.algorithm() instanceof Foresight)) return path;
        Foresight foresight = (Foresight) follower.algorithm();
        return path.with(foresight.config.maxPathSpeed.at(speedFraction));
    }

    /**
     * Zenith calls this for every step. A shooting command or a look first notes that it is the
     * one running, so presetNextShot knows which shot or look comes next. Path steps get two checks here, at init:
     * - Markers are refused. Zenith's marker runner calls Follower.curveCompletion(), which
     *   our Pedro (3.0.1) doesn't have, so the auto would stop with an error on the field.
     * - A path with no timeoutS of its own gets one, so a robot that is stuck gives up and holds.
     *   It wraps the whole step, so a timeout ends the path and its end condition together.
     */
    @Override
    public Command step(String id, Command body) {
        AutoFile.Step step = steps.get(id);
        if (shotStops.isAimStop(id)) return Groups.sequential(Commands.instant(() -> shotStep = id), body);
        if (!(step instanceof AutoFile.PathStep)) return body;
        AutoFile.PathStep path = (AutoFile.PathStep) step;
        if (!path.markers.isEmpty()) {
            throw new IllegalStateException("Step " + id + " has markers, which can't run on our Pedro version."
                    + " Use a parallel step instead: mode deadline, the path as its deadline, the command beside it.");
        }
        double speed = path.speedFraction != null ? path.speedFraction : opMode.defaultSpeedFraction();
        double timeoutS = path.timeoutS != null ? path.timeoutS : PATH_TIMEOUT_SECONDS / Math.max(speed, 0.1);
        Command drive = path.timeoutS != null ? body : RobotTimeout.of(body, timeoutS, opMode);
        if (STALL_RECOVERY && id.startsWith(STALL_RECOVERY_PREFIX)) {
            drive = new StallRecovery(drive, follower(), condition(path.endCondition), timeoutS);
        }
        // Every path step sets the coast stop on or off as it starts, so one step's setting never leaks into the next.
        return Groups.sequential(Commands.instant(() -> coastStop(coastsToStop(id))), drive);
    }

    /** Is this step's id in COAST_STOP_STEPS? */
    static boolean coastsToStop(String id) {
        for (String name : COAST_STOP_STEPS.split(",")) {
            if (name.trim().equals(id)) return true;
        }
        return false;
    }

    /**
     * Turns Foresight's gentle slow-down on or off for the path about to start. Off is
     * Foresight's own default: no deceleration limit, so it holds full speed and then brakes.
     */
    private void coastStop(boolean on) {
        Follower follower = follower();
        if (!(follower.algorithm() instanceof Foresight)) return;
        ForesightConfig config = ((Foresight) follower.algorithm()).config;
        config.maxDecelerationScale.set(on ? COAST_DECEL_SCALE : ForesightConfig.Constraint.NONE);
        config.coastDownToVelocity.set(on ? COAST_DOWN_TO_SPEED : 0.0);
    }

    /** The named condition a path step ends on, for StallRecovery; null for none or an unknown one. */
    private BooleanSupplier condition(String name) {
        if ("storageFull".equals(name)) return () -> robot.storage.isFull();
        if ("storageEmpty".equals(name)) return () -> robot.storage.isEmpty();
        if ("canFire".equals(name)) return () -> robot.canFire();
        if ("stalled".equals(name)) return this::stalled;
        if ("fullOrStalled".equals(name)) return () -> robot.storage.isFull() || stalled();
        return null;
    }
}
