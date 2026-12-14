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
import org.firstinspires.ftc.teamcode.agateflow.Geofence;
import org.firstinspires.ftc.teamcode.agateflow.ParkGuard;
import org.firstinspires.ftc.teamcode.agateflow.Route;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Cell;
import org.firstinspires.ftc.teamcode.opmodes.teleop.MainTeleOp;
import org.firstinspires.ftc.teamcode.opmodes.teleop.TurretCooked;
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
 * - Locked turret (ZenithAuto.turretLocked, the clones in opmodes/auto/locked): the turret stays at
 *   TurretCooked.lockDeg() and LockedTurret turns the robot onto the aim before each shot and each look.
 * - After the last shooting command, and for the whole park (any auto), the robot is quiet
 *   (Robot.quiet): wheel, transfer and transfer2 off, the intake still collecting, so a ball
 *   passed low on the way is still picked up. QUIET_WHEN_DONE turns it off.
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
    public static String COAST_STOP_STEPS = "laneToFarStopGarden,audienceToFarStop,allianceFlowerToFarStopEnd";
    public static double COAST_DECEL_SCALE = 1.0;
    public static double COAST_DOWN_TO_SPEED = 15;

    /**
     * While driving to a shot stop, hold the turret and wheel at that stop's aim. Off: aim at
     * the HIVE live the whole auto, as TeleOp does. Read at Start and each time a shooting command ends.
     */
    public static boolean PRESET_AIM = true;
    /** Turn the wheel off once the file has no shooting command left. Read at the same times. */
    public static boolean WHEEL_OFF_AFTER_LAST_SHOT = true;
    /**
     * The quiet state (Robot.quiet): once the file has no shooting command left, and for the whole park,
     * the wheel and both transfers are off and only the intake runs. Read at the same times, and every loop while parking.
     */
    public static boolean QUIET_WHEN_DONE = true;
    /**
     * Stop the hive camera's polling once nothing reads it any more: at Start for an auto with no look,
     * wait for the cell or camera condition, after the last of those has run, and while parking.
     * The camera stays on in INIT (it picks the alliance from the HIVE tags). Off: it runs to the end.
     */
    public static boolean CAMERA_OFF_WHEN_DONE = true;
    /** Locked turret: the drive to a look spot ends on the look's heading, not the file's (lookDrive). Off: the file's path, then the turn. */
    public static boolean LOOK_DRIVE_ENDS_AIMED = true;
    /** ... and the turn is done by this fraction of that drive. Lower turns sooner, which swings a corner at a wall the drive starts on. */
    // TODO(9): Run a locked Smart Auto and watch the drive from the GARDEN to the look spot. Lower it if the robot is still turning when the look starts.
    public static double LOOK_TURN_FINISH = 1.0;
    /** ... and the outline, swept along that drive and its turn, keeps this many inches from every wall, FLOWER and the HIVE frame. A drive that can't drives the file's path. */
    // TODO(9): Raise it if a corner comes close to a wall or a FLOWER on a drive to a look; lower it if the "Look drive" line often says "no room to turn".
    public static double LOOK_DRIVE_MARGIN_IN = 3.0;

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
    /** How the last locked drive to a look was driven, for the Driver Station. */
    private String lookDriveNote = "none yet";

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
    /** A second park pose on the audience side (waypoint park-<auto>-audience), or null. */
    private Pose audienceParkPose;
    /** Telemetry line while there is no ParkGuard. */
    private String parkProblem = "";
    private ParkGuard park;
    /** The last step in file order that reads the hive camera, or null when no step does. */
    private String lastCameraStep;
    /** Times a camera condition (farCellUp, audienceCellUp) was read. */
    private int conditionReads;
    /** conditionReads when the last camera step, a branch, started; -1 before. The branch reads it as it starts. */
    private int readsAtLastCheck = -1;

    /** The locked-turret turn and hold around every aiming command, or null for an auto with a turret that turns (ZenithAuto.turretLocked). */
    private LockedTurret locked;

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
        lastCameraStep = lastCameraStep(opMode.spec().steps, null);
        conditionReads = 0;
        readsAtLastCheck = -1;
        // A file with no commands (Path Only) tests the drive: only the drivetrain gets power, and the flower intake is held up.
        robot.driveOnly = true;
        // The locked-turret autos: the turret stays at the lock angle and the robot turns onto each shot and look.
        locked = ((ZenithAuto) opMode).turretLocked() ? new LockedTurret(robot) : null;
        robot.turretLockDeg = locked != null ? TurretCooked.lockDeg() : Double.NaN;
        if (locked != null) robot.turretLockFacesDeg = TurretCooked.TURRET_FACES_DEG; robot.turretLockPowered = TurretCooked.TURRET_POWERED;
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
            audienceParkPose = zenithAuto.loadAudienceParkPose();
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

    /** Commands that read the hive camera. */
    private static final String[] CAMERA_COMMANDS = {"waitForTip", "lookForFarCell", "lookForAudienceCell", "waitForFarCellUp"};

    private static boolean cameraCondition(String name) {
        return "farCellUp".equals(name) || "audienceCellUp".equals(name);
    }

    /** Does this step read the hive camera: one of its commands, or a condition on its up cell? */
    private static boolean readsCamera(AutoFile.Step step) {
        if (step instanceof AutoFile.CommandStep) {
            for (String name : CAMERA_COMMANDS) {
                if (name.equals(((AutoFile.CommandStep) step).name)) return true;
            }
            return false;
        }
        if (step instanceof AutoFile.BranchStep) return cameraCondition(((AutoFile.BranchStep) step).condition);
        if (step instanceof AutoFile.WaitStep) return cameraCondition(((AutoFile.WaitStep) step).until);
        if (step instanceof AutoFile.PathStep) return cameraCondition(((AutoFile.PathStep) step).endCondition);
        return false;
    }

    /**
     * The id of the last step, in file order (a branch's sides after the branch, then before it ends), that
     * reads the hive camera; `last` if none comes later. Null when no step reads it.
     */
    static String lastCameraStep(List<AutoFile.Step> list, String last) {
        for (AutoFile.Step step : list) {
            if (readsCamera(step)) last = step.id;
            if (step instanceof AutoFile.SequenceStep) last = lastCameraStep(((AutoFile.SequenceStep) step).steps, last);
            if (step instanceof AutoFile.ParallelStep) last = lastCameraStep(((AutoFile.ParallelStep) step).steps, last);
            if (step instanceof AutoFile.BranchStep) {
                last = lastCameraStep(((AutoFile.BranchStep) step).then, last);
                last = lastCameraStep(((AutoFile.BranchStep) step).otherwise, last);
            }
        }
        return last;
    }

    private void cameraOff() {
        if (CAMERA_OFF_WHEN_DONE) robot.hiveCamera.stop();
    }

    /**
     * The step that is the file's last camera check: the camera goes off when it is done. A branch
     * reads its condition as it starts, so periodic() turns the camera off once it has been read;
     * any other step ends first. A park or Stop that cuts it off turns the camera off too.
     */
    private Command offAfterLastCameraStep(String id, Command command) {
        if (steps.get(id) instanceof AutoFile.BranchStep) {
            return Groups.sequential(Commands.instant(() -> readsAtLastCheck = conditionReads), command);
        }
        return Groups.sequential(command, Commands.instant(this::cameraOff));
    }

    /**
     * The names an auto file can use. Each is the RobotCommands method it calls, so a file
     * reads like AutoTemplate's routine. A file can only pass numbers, so the methods that
     * take a pose, a path or another command (driveTo, follow, sweepAndShoot, ...) are not
     * here: driving is the file's own path steps.
     */
    @Override
    public void registerCommands(AutoFromFile opMode) {
        NamedCommands.register("shoot", (args, ctx) -> aimed(commands.shoot()));
        NamedCommands.register("shootAll", (args, ctx) -> aimed(commands.shootAll()));
        NamedCommands.register("shootPreload", (args, ctx) -> aimed(commands.shootPreload()));
        NamedCommands.register("shootAllWithRetry", (args, ctx) -> aimed(commands.shootAllWithRetry()));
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
                looking(commands.lookForCell(fieldCell(Cell.FAR), NamedCommands.argDouble(args, "lookForFarCell", "timeoutMs"),
                        NamedCommands.argDouble(args, "lookForFarCell", "watchMs"))),
                Commands.instant(this::presetNextShot)));
        NamedCommands.register("lookForAudienceCell", (args, ctx) -> Groups.sequential(
                looking(commands.lookForCell(fieldCell(Cell.AUDIENCE), NamedCommands.argDouble(args, "lookForAudienceCell", "timeoutMs"),
                        NamedCommands.argDouble(args, "lookForAudienceCell", "watchMs"))),
                Commands.instant(this::presetNextShot)));
        // Waits for the far cell to be seen up, the whole timeout if it isn't (a look gives up after LOOK_MS), and
        // gives up early at the last moment it can still cross, shoot and park. A stop for the turret preset.
        NamedCommands.register("waitForFarCellUp", (args, ctx) -> waitForFarCellUp(
                NamedCommands.argDouble(args, "waitForFarCellUp", "timeoutMs"),
                NamedCommands.argDouble(args, "waitForFarCellUp", "crossSeconds"),
                NamedCommands.argDouble(args, "waitForFarCellUp", "shootSeconds"),
                NamedCommands.argDouble(args, "waitForFarCellUp", "parkSeconds")));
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
        readsAtLastCheck = -1;
        // No step reads the camera (it only picked the alliance in init): off from the first loop.
        if (lastCameraStep == null) cameraOff();
        presetNextShot();
        if (parkPose != null) {
            // Route poses are written for red: AgateFlow flips the park pose for blue itself.
            park = commands.parkGuard(((ZenithAuto) opMode).agateFlow(), new Route().to(parkPose),
                    () -> AUTO_SECONDS - sinceStart.seconds());
            // Two park spots: park from the side the robot is on.
            if (audienceParkPose != null) park.alsoParkAt(new Route().to(audienceParkPose));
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
        // Parking (a shot cut off by the park ends through here too) stays quiet.
        robot.quiet = QUIET_WHEN_DONE && (!shotsLeft || (park != null && park.isParking()));
    }

    /**
     * A path starting while the turret has no preset (the stop was unknown before a branch): preset the
     * stop this path drives toward, if the file says where it is. Never changes an existing preset.
     */
    private void presetForPath(String pathId) {
        if (!PRESET_AIM || robot.aimFrom != null || robot.wheelOff) return;
        Pose filePose = shotStops.poseAfterPath(pathId);
        if (filePose != null) robot.aimFrom = opMode.alliance(filePose);
    }

    /**
     * Runs before Scheduler.execute(), so a park that starts this loop runs this loop. It
     * doesn't update the follower: robot.update() in afterLoop does, and twice would be wrong.
     */
    @Override
    public void periodic(AutoFromFile opMode) {
        if (park != null) {
            park.update();
            if (QUIET_WHEN_DONE && park.isParking()) robot.quiet = true;
            if (park.isParking()) cameraOff();
        }
        if (readsAtLastCheck >= 0 && conditionReads > readsAtLastCheck) cameraOff();
    }

    /**
     * The hive camera sees this cell up. The cell is written for red, like the rest of an auto
     * file: blue's field is spun 180 degrees, so for blue "far" is the audience cell. False
     * until the camera has seen the HIVE.
     */
    private boolean cellUp(Cell redCell) {
        conditionReads++;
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
     * Waits, stopped, for the FAR cell to be seen up, so the preload is shot there. It gives up at the
     * last moment there is still time to cross, shoot and park, and then the branch after it crosses. The
     * three times are written in the auto file, since the look spot, the cross drive and the park are the
     * same every run: crossSeconds (the drive to the other side's shot stop, measured), shootSeconds and
     * parkSeconds (from that stop, with the ParkGuard's margin). timeoutMs is a cap.
     */
    private Command waitForFarCellUp(double timeoutMs, double crossSeconds, double shootSeconds, double parkSeconds) {
        return Groups.sequential(
                looking(commands.waitForCellUp(fieldCell(Cell.FAR), timeoutMs,
                        () -> timeToCross(AUTO_SECONDS - sinceStart.seconds(), crossSeconds, shootSeconds, parkSeconds))),
                Commands.instant(this::presetNextShot));
    }

    /**
     * A command that needs the robot pointed at its aim (a shot, a look, the wait for a cell). With a
     * locked turret (ZenithAuto.turretLocked) the robot first turns onto the aim and stays on it while the
     * command runs (LockedTurret); with a turret that turns, the command as it is. shootContinuous is not
     * wrapped: it runs beside a drive, which can't turn the robot onto an aim at the same time.
     */
    private Command aimed(Command command) {
        return locked != null ? locked.around(command) : command;
    }

    /** The same for a look or the wait for a cell: only the camera has to point there, so no shot in range is needed. */
    private Command looking(Command command) {
        return locked != null ? locked.aroundLook(command) : command;
    }

    /**
     * Locked turret only: the drive to a look spot, ending on the heading that points the locked turret's
     * camera at the cell (Robot.lockedLookHeadingAt) instead of the file's heading, so the look starts with
     * the camera already on the cell and its whole time is spent looking. It replaces the file's path only
     * when that is one straight line from wherever the robot is to the look's stop, with no end condition
     * (every drive to a look in our files); anything else returns null and the file's path runs as written.
     * The robot keeps its heading until there is room to turn, then turns steadily, done by LOOK_TURN_FINISH
     * of the way (AimTurn.turnStart: the whole outline, swept along the drive, keeps LOOK_DRIVE_MARGIN_IN from
     * the walls, the FLOWERS and the HIVE frame). With no clear way to turn on the drive it drives the file's
     * path instead (asFile), and the turn at the look spot does it. The Driver Station's "Look drive" line says which.
     */
    private Command lookDrive(AutoFile.PathStep path, double speed, double timeoutS, Command asFile) {
        if (locked == null || !LOOK_DRIVE_ENDS_AIMED || !shotStops.drivesToLook(path.id)) return null;
        if (path.segments.size() != 1 || path.endCondition != null || !path.startsFromCurrentPose()) return null;
        AutoFile.Segment line = path.segments.get(0);
        Pose stop = shotStops.poseAfterPath(path.id);
        if (!"line".equals(line.kind) || line.to == null || stop == null
                || Math.hypot(line.to.x() - stop.x(), line.to.y() - stop.y()) > 0.01) return null;
        return Commands.lazy(() -> {
            Follower follower = follower();
            Pose from = follower.pose();
            // The stop on our field, flipped once for blue, at the heading the file's path ends on.
            Pose to = opMode.alliance(stop);
            double aim = robot.lockedLookHeadingAt(to);
            if (Double.isNaN(aim) || Double.isNaN(from.x()) || Double.isNaN(from.y()) || Double.isNaN(from.heading())
                    || Math.hypot(to.x() - from.x(), to.y() - from.y()) < 1) {
                lookDriveNote = path.id + ": the file's path (no look heading, a bad pose, or already there)";
                return asFile;
            }
            Pose end = new Pose(to.x(), to.y(), aim);
            double finish = Math.max(0.2, Math.min(1, LOOK_TURN_FINISH));
            double begin = AimTurn.turnStart(from, end, finish, Geofence.zones(), LOOK_DRIVE_MARGIN_IN);
            if (Double.isNaN(begin)) {
                lookDriveNote = path.id + ": the file's path (no room to turn on the drive)";
                return asFile;
            }
            lookDriveNote = String.format(java.util.Locale.US, "%s: turns %.0f deg from %.0f %% to %.0f %% of the drive", path.id,
                    Math.toDegrees(Angles.wrapRadians(aim - from.heading())), begin * 100, finish * 100);
            double startHeading = from.heading();
            Path drive = new AtomicPath(new Line(new Pose(from.x(), from.y()), new Pose(to.x(), to.y())))
                    .heading((curve, t) -> AimTurn.headingAlong(startHeading, aim, begin, finish, curve.pathCompletion(t)));
            return PedroCommands.follow(follower, atSpeed(drive, speed)).setEnd(endCondition -> {
                if (endCondition == EndCondition.INTERRUPTED) follower.hold(follower.pose());
            });
        }).raceWith(Commands.waitMs(timeoutS * 1000)).requiring(robot.drive);
    }

    /**
     * Is it the last moment to cross: the time left is no more than the drive there, the shot and the
     * park from there (with the park margin)? False while any of them is unknown (NaN), so it keeps waiting.
     */
    static boolean timeToCross(double secondsLeft, double driveSeconds, double shootSeconds, double parkSeconds) {
        double needs = driveSeconds + shootSeconds + parkSeconds;
        return !Double.isNaN(needs) && !Double.isNaN(secondsLeft) && secondsLeft <= needs;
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
        // Read every loop, so a Panels edit of the lock angle applies live (as in the turretcooked TeleOp).
        if (locked != null) {
            robot.turretLockDeg = TurretCooked.lockDeg();
            robot.turretLockFacesDeg = TurretCooked.TURRET_FACES_DEG; robot.turretLockPowered = TurretCooked.TURRET_POWERED;
        }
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
            if (locked != null) opMode.telemetry.addLine("Aim turn: " + locked.status());
            if (locked != null) opMode.telemetry.addLine("Look drive: " + lookDriveNote);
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
        Command command = stepCommand(id, body);
        return id.equals(lastCameraStep) ? offAfterLastCameraStep(id, command) : command;
    }

    private Command stepCommand(String id, Command body) {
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
        // Locked turret: the drive to a look ends with the camera already on the cell.
        Command aimedDrive = lookDrive(path, speed, timeoutS, drive);
        if (aimedDrive != null) drive = aimedDrive;
        if (STALL_RECOVERY && id.startsWith(STALL_RECOVERY_PREFIX)) {
            drive = new StallRecovery(drive, follower(), condition(path.endCondition), timeoutS);
        }
        // Every path step sets the coast stop on or off as it starts, so one step's setting never leaks into the next.
        // And with no turret preset (the next stop was unknown before a branch), the first drive of the
        // chosen side presets it now: the turret turns once the side is decided, not before.
        return Groups.sequential(Commands.instant(() -> {
            coastStop(coastsToStop(id));
            presetForPath(id);
        }), drive);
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
