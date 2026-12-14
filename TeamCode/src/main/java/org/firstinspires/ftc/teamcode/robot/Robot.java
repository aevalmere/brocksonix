package org.firstinspires.ftc.teamcode.robot;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.field.Cell;
import org.firstinspires.ftc.teamcode.field.Corner;
import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.field.ShootingZone;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.hardware.BulkReads;
import org.firstinspires.ftc.teamcode.robot.hardware.VoltageCache;
import org.firstinspires.ftc.teamcode.robot.shot.DrivePredictor;
import org.firstinspires.ftc.teamcode.robot.shot.MoveShotLog;
import org.firstinspires.ftc.teamcode.robot.shot.ShotSolution;
import org.firstinspires.ftc.teamcode.robot.shot.ShotSolver;
import org.firstinspires.ftc.teamcode.robot.shot.ShotTables;
import org.firstinspires.ftc.teamcode.robot.shot.TurnPredictor;
import org.firstinspires.ftc.teamcode.robot.subsystems.Drive;
import org.firstinspires.ftc.teamcode.robot.subsystems.FlowerIntake;
import org.firstinspires.ftc.teamcode.robot.subsystems.HiveCamera;
import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.robot.subsystems.Storage;
import org.firstinspires.ftc.teamcode.robot.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.Angles;

import java.util.EnumSet;
import java.util.Set;

/**
 * The whole robot. OpModes set what the drivers want (the public fields and
 * methods), then call update() once per loop, which decides what every
 * mechanism does and writes it to the hardware.
 *
 * Test OpModes skip this class and build only the subsystems they need.
 *
 * Shoot or pass is picked here, not by a button. upCell says which of our HIVE's
 * cells is up; only Remote Tune sets it (Main TeleOp and auto leave it null, and the
 * hive camera's answer is for auto's commands and conditions, not for the aim). Its opening faces out along y, so it only
 * scores from its own half of the field: there firing shoots at it, and from the
 * other half firing passes to the pass target on the robot's own half (with
 * FireControl.PASS_ENABLED off, it does nothing there). With no up cell picked,
 * as in TeleOp and every auto, it shoots at the cell on the robot's own half. The aim is
 * decided every loop, fire held or not, so the wheel already spins at the speed
 * of the shot or pass that comes next.
 *
 * Zone fire (zoneFire, driver 1's Triangle in TeleOp): while any part of the
 * robot overlaps the shooting zone (field/ShootingZone) in front of the up cell,
 * or with none picked the cell on the robot's half, it fires as if RB were held.
 * Unlike RB, nobody lets go of it, and a burst that waits stops the intake. So it
 * starts a burst only once the shot is ready, and lets go when the shot can't come
 * back (out of range, or a watchdog has tripped). A moment off target or a NaN
 * pose only pauses the rail, as with RB. Leaving the zone stops the rail at once,
 * unless RB is held. Parked in the zone the rail keeps feeding, so balls picked up
 * there go straight through: that's on purpose.
 *
 * Auto can save battery two ways (TeamZenithRobot sets both from the auto file). aimFrom: the
 * turret and wheel are set for the next shot stop and held while the robot drives there, instead
 * of tracking the HIVE the whole way. Nothing fires with it set; every shooting command clears it,
 * so the shot itself is aimed from where the robot really stopped. wheelOff: no shots are left, so
 * the wheel coasts and the turret stays where it is. quiet (also auto only): done shooting or
 * parking, so the wheel and both transfers are off and only the intake still runs.
 *
 * Shots are aimed for a moving robot (ShotSolver: the virtual goal, the prediction from the
 * sticks, and the motion gate). While the robot moves too hard for the shot to score, the aim
 * is not steady and nothing is fed: a burst waits or pauses, the same as with the turret off
 * target (moveShotStatus() says so on the Driver Station).
 *
 * The hood is fixed (topspin undershooter): the RPM sets the range, from ShotTables.SHOT_RPM by distance.
 * The turret turns only between Turret.minDeg() and maxDeg(); a target past them is not aimed
 * (the TURRET_LIMIT warning) until the robot turns.
 *
 * turretLockDeg (the turretcooked TeleOp only) keeps the turret at one angle. The aim is solved
 * the same way, but the robot's heading has to do the turning: aimHeadingErrorDeg() says how far,
 * and nothing is aimed until the robot is within Turret.ON_TARGET_DEG of it.
 *
 * With LOG_MOVE_SHOTS on, update() also records one row per loop into a MoveShotLog (pose,
 * velocity, the aim it used, the turret, the wheel, shots, driver 2's marks), and stop() saves
 * it next to the shooter log, for tuning shooting on the move (tools/sotm_tune.py).
 */
@Configurable
public class Robot {
    /**
     * Record every loop for tools/sotm_tune.py (MoveShotLog). Recording only fills memory made
     * at construction; the file is written once, by stop(), on its own thread.
     */
    public static boolean LOG_MOVE_SHOTS = true;

    // TODO(3): Fill storage to 4 and watch the 4th ball: the pulse should press the balls together without pushing one out or into the wheel. Flip the signs if it pulls them the wrong way.
    /**
     * When storage turns full (4 balls, collecting), the intake and both transfer motors run for
     * COMPRESS_MS at the three powers below, to press the 4th ball against the others so the rail is
     * tight when a shot starts. Positive moves balls toward the shooter. Placeholder: -0.2 each, as
     * the user asked (Dec 13 2026); with a ball held by transfer2's backward hold that pulls the
     * stack toward the intake, so check the sign. Off with COMPRESS_ON false.
     */
    public static boolean COMPRESS_ON = true;
    /** How long the pulse lasts, ms. */
    public static double COMPRESS_MS = 150;
    public static double COMPRESS_INTAKE_POWER = 0;
    /** The intake's power while a shot feeds (the transfer keeps the shot's own feed power). */
    public static double FEED_INTAKE_POWER = 1.0;
    public static double COMPRESS_TRANSFER_POWER = -0.2;
    public static double COMPRESS_TRANSFER2_POWER = -0.2;

    // OpModes may call these directly: drive, the flower intake, the aim trims (turret and shooter),
    // and setPose/relocalize/relocalizeHeading. update() decides everything else (the intake and transfer, and the shooter
    // and turret targets) from scratch every loop, so a direct call there is overwritten on the next update().
    // To change those, set shootHeld, zoneFire, upCell, unjamHeld, singleBallBursts, stopAfterOneShot, aimFrom or wheelOff instead
    // (or, in Remote Tune only, wheelOverride).
    public final Drive drive;
    public final Storage storage;
    public final Intake intake;
    public final Transfer transfer;
    public final FlowerIntake flowerIntake;
    public final Shooter shooter;
    public final Turret turret;
    public final HiveCamera hiveCamera;
    /** Battery voltage, used by the shooter. Other code (like AgateFlow) can read it too. */
    public final VoltageCache voltage;

    /** Fire: shoot at the HIVE, or pass from the wrong half (see the class comment). */
    public boolean shootHeld = false;
    /** TeleOp: fire while any part of the robot is in the shooting zone, as if shootHeld were set. Off in every new Robot. */
    public boolean zoneFire = false;
    /**
     * TeleOp: which of our HIVE's cells is up, picked by driver 2. Null (the start, and
     * always in auto): not picked, so the robot shoots at the cell on its own half.
     */
    public Cell upCell = null;
    /** Runs the rail and intake backwards to clear a jam or spit balls out. */
    public boolean unjamHeld = false;
    /**
     * Driver 1's feed button in the turretcooked TeleOp: feeds at once at FORCE_FEED_POWER, with no
     * aim, wheel, turret, heading or ball check and no burst (the user's call, Dec 13 2026). Unjam
     * and the laptop's rail override still win. Off in every new Robot and after stop().
     */
    public boolean forceFeed = false;
    /** The turretcooked TeleOp's Circle: the intake alone runs backward (balls out the front) and the transfer holds. Unjam wins over it. */
    public boolean outtakeHeld = false;
    /** The intake and transfer power while forceFeed is on; transfer2 feeds at Transfer's own power (or its closed loop). */
    public static double FORCE_FEED_POWER = 0.8;
    /**
     * Remote Tune only ("cmd intake off"): the intake and transfer stay stopped instead of
     * collecting. Firing and unjam still run them. Off in every new Robot, so it collects as always.
     */
    public boolean intakePaused = false;
    /**
     * Auto only: lets a burst start with any ball seen, even one not yet at slot 1. TeleOp leaves
     * this off, so a burst needs a ball at slot 1 (Storage.slot1Occupied()).
     */
    public boolean singleBallBursts = false;
    /**
     * Auto only, for the preload (RobotCommands.shootPreload()): fire as if balls were stored even
     * when the beams read empty. The rules have the robot start loaded, so a beam that misses the
     * preload mustn't stop it from shooting.
     */
    public boolean assumeLoaded = false;
    /** Auto only: the burst ends by itself after the first shot is counted (RobotCommands.shoot()). */
    public boolean stopAfterOneShot = false;
    /**
     * Auto only: aim (turret angle and RPM) as if the robot stood still at this pose, in field
     * coordinates for this alliance. Set to the next shot stop while driving to it, so the turret
     * moves once and the wheel goes straight to that shot's RPM. Nothing fires while it is set.
     * Null (always in TeleOp): aim from where the robot is.
     */
    public Pose aimFrom = null;
    /** Auto only: the wheel is off and the turret stays put, since no shots are left. Nothing fires while true. */
    public boolean wheelOff = false;
    /**
     * Auto only: the quiet state, for when it is done shooting or parking. The wheel is off (coasts),
     * the turret stays put, the transfer motors (transfer and transfer2) are off, and only the intake
     * keeps running, so a ball passed low on the way still gets picked up. Nothing fires while true.
     * TeamZenithRobot sets it after the last shot and for the whole park; a shooting command clears it.
     */
    public boolean quiet = false;

    /** Who runs the flywheel: update()'s own logic (NONE), or the laptop in Remote Tune. */
    public enum WheelOverride { NONE, POWER, TARGET }

    /**
     * Remote Tune only ("cmd wheel ..."): the laptop runs the wheel, for tuning the shooter with
     * the whole robot built. POWER: open loop at wheelOverridePower. TARGET: closed loop at exactly
     * wheelOverrideRpm (the RPM trim is taken back out, so the trim doesn't move it; 0 = coast).
     * Nothing fires while it is set (aimed() is false), the turret still aims, and Shooter's
     * watchdog still guards closed loop. Open loop gets Shooter Tune's encoder check instead:
     * power over WHEEL_CHECK_POWER for WHEEL_CHECK_SEC with the RPM under WHEEL_CHECK_RPM turns the
     * wheel off (TARGET at 0, so it coasts) and says why in wheelOverrideProblem. Not back to NONE:
     * update()'s own closed loop on an encoder that reads 0 would push full power. NONE in every new Robot, and stop()
     * puts it back; TeleOp and auto never set it.
     */
    public WheelOverride wheelOverride = WheelOverride.NONE;

    /** Remote Tune's rail seam, like wheelOverride: ON = the laptop sets intake, transfer and transfer2 powers. */
    public enum RailOverride { NONE, ON }

    /**
     * Remote Tune only (TeleOp and auto never set it; NONE in every new Robot and after stop()). ON: update() writes
     * these powers and nothing else to the rail, and nothing fires. transfer2 runs open loop at railTransfer2Power, or
     * closed loop at railTransfer2Rpm when that is a number (railTransferPower is then the transfer's). Sign: toward
     * the shooter positive. transfer2 pushed over 0.5 power but under RAIL_STALL_RPM for RAIL_STALL_SEC (a jammed
     * ball) zeroes all three and says why in railOverrideProblem; the laptop must "rail release" to go on.
     */
    public RailOverride railOverride = RailOverride.NONE;
    public double railIntakePower = 0;
    public double railTransferPower = 0;
    public double railTransfer2Power = 0;
    public double railTransfer2Rpm = Double.NaN;
    /** Set by update() when the stall guard cut the rail override. Remote Tune reads and clears it. */
    public String railOverrideProblem = null;
    /** The stall guard's numbers. */
    public static double RAIL_STALL_RPM = 50;
    public static double RAIL_STALL_SEC = 3;
    private final ElapsedTime railStallTimer = new ElapsedTime();
    private boolean railStalling = false;
    public double wheelOverridePower = 0;
    public double wheelOverrideRpm = 0;
    /** Why the encoder check last ended an open-loop override, or null. Remote Tune shows and clears it. */
    public String wheelOverrideProblem = null;
    /** The open-loop encoder check (wheelOverride POWER), Shooter Tune's numbers. */
    public static double WHEEL_CHECK_POWER = 0.3;
    public static double WHEEL_CHECK_SEC = 1.0;
    public static double WHEEL_CHECK_RPM = 100;
    /**
     * Auto only (a file with no commands, like Solo Auto - Path Only): the drivetrain alone. The intake,
     * both transfer motors and the shooter get 0, the turret servos get no signal, and the flower intake
     * is held up the whole time.
     */
    public boolean driveOnly = false;
    /** Goes in the shooter log's file name when stop() saves it (Shooter.LOG): "teleop" or "auto". */
    public String shooterLogTag = "teleop";
    /** What stop() did with the shooter log, for a last telemetry line. */
    public String shooterLogStatus = "not saved";
    /** What stop() did with the move shot log (LOG_MOVE_SHOTS), for a last telemetry line. Same tag as the shooter log. */
    public String moveShotLogStatus = "not saved";

    private final BulkReads bulkReads;
    private final ShotSolver solver = new ShotSolver();
    private final FireControl fireControl = new FireControl();
    /** TeleOp: predicts the robot's turn from the turn power sent, so the turret turns with it (see update()). */
    private final TurnPredictor turnPredictor = new TurnPredictor();
    /** TeleOp: predicts the robot's motion from the stick powers sent, for the shot solver's PREDICT (see solve()). */
    private final DrivePredictor drivePredictor = new DrivePredictor();
    /** The powers the driver sent this loop, or null with no drive() call (auto). */
    private DrivePowers sticks = null;
    private final ElapsedTime loopTimer = new ElapsedTime();
    /** Since the open-loop override last looked fine (wheel turning, or not pushed hard). */
    private final ElapsedTime wheelSeemsFine = new ElapsedTime();
    private final MoveShotLog moveShotLog = new MoveShotLog();
    /** Filled and handed to moveShotLog every loop, so recording makes nothing new. */
    private final MoveShotLog.Row moveShotRow = new MoveShotLog.Row();
    private final ElapsedTime moveShotClock = new ElapsedTime();
    private final ElapsedTime compressTimer = new ElapsedTime();
    private boolean wasFull = false;
    /** Driver 2's mark (MoveShotLog.MARK_SCORED and the rest), waiting for the next row. */
    private int pendingMark = MoveShotLog.MARK_NONE;
    /** The cell this loop's shot aims at (before the aim shift and lead), or null with no shot aim this loop. */
    private Pose shotGoal = null;

    private ShotSolution aim;
    /**
     * Feed power, flywheel RPM and turret angle from the last good aim. aim can go null
     * in the middle of a burst (NaN pose). The rail pauses then, but a ball already past
     * transfer2 still needs a wheel and turret that stay where they were.
     */
    private double lastFeedPower = 0;
    private double lastRpm = 0;
    private double lastTurretDeg = 0;
    /** Where the turret rests with no aim and no burst, degrees (0 = front). Main TeleOp's back-only arc sets 180. */
    public double idleTurretDeg = 0;
    /**
     * The turretcooked TeleOp, for a turret that can't be trusted to turn: the turret is sent to this
     * angle (degrees, 0 = front, 180 = out the back) and stays there, and the robot's heading does the
     * aiming (aimHeadingErrorDeg()). Nothing fires until the robot has turned onto the aim. The turret
     * trim then moves the heading the shot needs, not the turret. NaN (every new Robot): the turret aims.
     * This angle only places the servos (the turret goes to exactly it, never the same direction a whole
     * turn away); which way the shot then leaves the robot is turretLockFacesDeg.
     */
    public double turretLockDeg = Double.NaN;
    /**
     * With turretLockDeg set: which way the locked turret really points on the robot, degrees from the
     * robot's front, counter-clockwise positive (180 = out the back). The heading aim turns this side
     * at the goal. It is separate from turretLockDeg because the turret's calibration can call the back
     * some other angle: on Dec 13 2026 the back was servo position 0.1, which Turret.angleFor() calls
     * about 10 degrees, and aiming by that number pointed the robot's front at the goal.
     */
    public double turretLockFacesDeg = 180;
    /**
     * With turretLockDeg set: false sends the turret servos no signal at all (the turret is locked
     * mechanically, so the servos would only fight the lock). The shot then doesn't wait for the turret.
     */
    public boolean turretLockPowered = true;
    /** The pose or velocity had a NaN this loop (odometry glitch). Nothing is aimed or saved while true. */
    private boolean poseIsNaN = false;
    /** The shot is ready this loop: aimed, and the wheel at speed. Starts a burst. */
    private boolean ready = false;
    /** False until the pose is known: a recent saved pose, or a relocalize. Nothing fires while false. */
    private boolean poseTrusted = false;
    /**
     * The robot's half of the field, named by the cell on it (Field.cellForSide). It starts
     * from the cell the last OpMode aimed at, and stays put while the pose is NaN.
     */
    private Cell half = RobotState.targetCell;
    /** This loop's aim: SHOOT, PASS, or NONE (wrong half with passing off). Set whether or not fire is held. */
    private FireControl.Mode aimMode = FireControl.Mode.NONE;
    /** Any part of the robot overlaps the shooting zone this loop. Stays put while the pose is NaN, like half. */
    private boolean inZone = false;

    public Robot(HardwareMap hardwareMap) {
        this(hardwareMap, Constants.create(hardwareMap));
    }

    /**
     * Builds the robot around a follower made somewhere else. Only the headless sim
     * (TeamCode/src/test/.../sim) uses this: it has no tuned Constants yet, so it brings its own.
     */
    public Robot(HardwareMap hardwareMap, Follower follower) {
        bulkReads = new BulkReads(hardwareMap);
        voltage = new VoltageCache(hardwareMap);

        if (follower == null) {
            throw new IllegalStateException("Constants.create() returns null. Run the Pedro tuners and fill it in first.");
        }

        drive = new Drive(follower);
        storage = new Storage(hardwareMap);
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap, voltage);
        flowerIntake = new FlowerIntake(hardwareMap);
        shooter = new Shooter(hardwareMap, voltage);
        turret = new Turret(hardwareMap);
        hiveCamera = new HiveCamera(hardwareMap);
    }

    /** @param trusted true if this pose is known to be right (fresh from auto, or just relocalized) */
    public void setPose(Pose pose, boolean trusted) {
        drive.setPose(pose);
        poseTrusted = trusted;
    }

    /**
     * Where the robot sits when auto starts. The pose is written for red and flipped here for blue.
     * Auto calls this once at the start. Since the pose is trusted, it is saved every loop for TeleOp.
     */
    public void setStartPose(Pose redPose) {
        if (RobotState.alliance == null) return;
        setPose(RobotState.alliance.fromRed(redPose), true);
    }

    /**
     * Snap the pose to a corner the robot is pushed into. The pose is trusted from then on.
     * Trims are reset, since they mostly cover pose drift.
     *
     * @return false (and nothing changes) without an alliance
     */
    public boolean relocalize(Corner corner) {
        if (RobotState.alliance == null) return false;
        setPose(Field.cornerPose(RobotState.alliance, corner), true);
        turret.resetTrim();
        shooter.resetTrim();
        return true;
    }

    /**
     * Fix only the heading: the intake is flat against the left (or right) side wall, as the
     * driver sees it from the ALLIANCE AREA. x and y stay, and so does whether the pose is
     * trusted: a heading alone doesn't make a guessed position right, but it does fix
     * field-centric driving. Only the turret trim is reset, since heading drift is what it covers.
     *
     * @return false (and nothing changes) without an alliance or while the pose is NaN
     */
    public boolean relocalizeHeading(boolean leftWall) {
        if (RobotState.alliance == null) return false;
        Pose now = drive.pose();
        if (isBad(now)) return false;
        setPose(new Pose(now.x(), now.y(), Field.sideWallHeading(RobotState.alliance, leftWall)), poseTrusted);
        turret.resetTrim();
        return true;
    }

    public boolean isFiring() {
        return fireControl.isFiring();
    }

    /** The rail is pushing balls into the wheel this loop: a burst is past its wait for the shot to be ready. */
    public boolean isFeeding() {
        return fireControl.feeding();
    }

    /** Shots counted since the Robot was built. It never resets, so compare against an earlier reading. */
    public int shotsFired() {
        return fireControl.totalShots();
    }

    /**
     * Marks how the last volley landed (MoveShotLog.MARK_SCORED, MARK_AHEAD and the rest). The
     * mark goes on the next row update() records; a second mark before that replaces it.
     */
    public void markShot(int mark) {
        pendingMark = mark;
    }

    /**
     * This loop's move shot row as one CSV line (MoveShotLog.HEADER's columns), for the tune link's
     * "m" stream (Remote Tune). Filled by update() only while LOG_MOVE_SHOTS is on.
     */
    public void appendMoveShotRow(StringBuilder line) {
        MoveShotLog.appendRow(line, moveShotRow);
    }

    /** The move shot rows so far (LOG_MOVE_SHOTS). */
    public MoveShotLog moveShotLog() {
        return moveShotLog;
    }

    /** Aiming needs the alliance and a trusted pose. Without them, nothing fires. */
    public boolean canFire() {
        return RobotState.alliance != null && poseTrusted;
    }

    /**
     * One line for the Driver Station: what the next shot is waiting for, in the order it is
     * checked (alliance, pose, aim, turret, wheel). "ready" once nothing is in the way.
     */
    public String shotStatus() {
        if (RobotState.alliance == null) return "no alliance";
        if (!poseTrusted) return "pose not trusted";
        if (quiet) return "quiet (done shooting or parking)";
        if (wheelOff) return "wheel off (no shots left)";
        if (wheelOverride != WheelOverride.NONE) return "wheel run by the laptop (Remote Tune)";
        if (aimFrom != null) return "aim preset for the next stop";
        if (aim == null || !aim.valid) return "no aim (out of range?)";
        if (!aim.steady) return "holding fire: " + solver.holdReason();
        if (!turretThere()) return "turret moving";
        if (!headingOnAim()) return String.format("turn to the aim (%.0f° off)", aimHeadingErrorDeg());
        if (!shooter.atSpeed()) return String.format("wheel %.0f / %.0f RPM", shooter.rpm(), shooter.effectiveTargetRpm());
        return isFeeding() ? "feeding" : "ready";
    }

    /** Any part of the robot overlaps the shooting zone, as of the last update(). False with no alliance; a NaN pose keeps the last answer. */
    public boolean inShootingZone() {
        return inZone;
    }

    /** The cell whose shooting zone counts: the up cell if one is picked, otherwise the cell on the robot's own half. */
    public Cell shootingZoneCell() {
        return upCell != null ? upCell : half;
    }

    /** One line for the drivers: which cell is up, and what firing does from here. */
    public String goalStatus() {
        if (upCell == null) return "own half (" + half + ")";
        String doing;
        if (aimMode == FireControl.Mode.SHOOT) doing = "shooting";
        else if (aimMode == FireControl.Mode.PASS) doing = "wrong half: passing";
        else doing = "wrong half, passing off";
        return upCell + " up | " + doing;
    }

    /**
     * One line for the drivers: shooting on the move. ON, or why it holds fire right now (the
     * robot moves too hard for the shot to score; it fires again by itself once it doesn't).
     */
    public String moveShotStatus() {
        if (aim != null && !aim.steady) return "HOLDING FIRE: " + solver.holdReason();
        if (!ShotSolver.LEAD) return "OFF (ShotSolver.LEAD): stop to shoot";
        return "ON";
    }

    /** One line for the drivers: zone fire off, or on and whether the robot is in the zone. */
    public String zoneFireStatus() {
        if (!zoneFire) return "OFF";
        return inZone ? "ON, in zone" : "ON, out of zone";
    }

    /**
     * Shoot or pass, from the up cell and the robot's half. The up cell's opening faces out
     * along y, so it only scores from its own half: from the other half the robot passes, or
     * does nothing while passing is off. No up cell picked (always in auto): shoot at the cell
     * on the robot's own half. Either way SHOOT always aims at the cell on the robot's half.
     * Static, so the tests can check it without a robot.
     */
    static FireControl.Mode decideAimMode(Cell upCell, Cell robotHalf, boolean passEnabled) {
        if (upCell == null || upCell == robotHalf) return FireControl.Mode.SHOOT;
        return passEnabled ? FireControl.Mode.PASS : FireControl.Mode.NONE;
    }

    /**
     * Call once, right after the OpMode's loop ends. Pedro writes a path's speed limit into
     * the Foresight settings and only puts the old value back when the path is let go.
     * Stopping the follower lets it go, so the limit isn't left behind for later OpModes.
     * The intake, both transfer motors and the shooter go to 0 too (transfer2 otherwise idles
     * backward, and the wheel spins all OpMode), so nothing is powered between auto and TeleOp (G403).
     */
    public void stop() {
        drive.stop();
        intake.stop();
        transfer.off();
        wheelOverride = WheelOverride.NONE;
        railOverride = RailOverride.NONE;
        forceFeed = false;
        outtakeHeld = false;
        shooter.stop();
        hiveCamera.stop();
        // Written on its own thread, so the stop isn't held up. Skipped if the wheel barely ran.
        if (Shooter.LOG) shooterLogStatus = shooter.saveLog(shooterLogTag);
        if (LOG_MOVE_SHOTS) moveShotLogStatus = moveShotLog.saveInBackground(shooterLogTag);
    }

    public void update() {
        double dt = loopTimer.seconds();
        loopTimer.reset();
        // What the driver sent this loop. Read before drive.update(), which forgets it. Null in auto.
        DrivePowers driverPowers = drive.manualPowers();
        turnPredictor.update(driverPowers != null ? driverPowers : DrivePowers.zero(), dt);

        bulkReads.clear();
        drive.update();
        hiveCamera.update(RobotState.alliance);
        if (driveOnly) {
            intake.stop();
            transfer.off();
            shooter.stop();
            // Held up, so it can't sag into a FLOWER or the floor while the paths are tested.
            flowerIntake.setDown(false);
            flowerIntake.update();
            Pose drivePose = drive.pose();
            poseIsNaN = isBad(drivePose) || isBad(drive.velocity());
            if (poseTrusted && !poseIsNaN) RobotState.savePose(drivePose);
            return;
        }
        storage.update();
        // Read at the top, write at the end (the shooter.update() and turret.update() calls below),
        // so every decision this loop uses this loop's readings, not last loop's.
        shooter.readSensors();
        turret.readSensors();

        Pose pose = drive.pose();
        poseIsNaN = isBad(pose) || isBad(drive.velocity());
        // Every loop, aiming or not, so the model is already running when a shot is solved.
        sticks = driverPowers;
        if (!poseIsNaN) drivePredictor.update(driverPowers != null ? driverPowers : DrivePowers.zero(), pose.heading(), dt);
        // The half has the same band in the middle as the cell switch, so shoot and pass
        // don't flicker on the center line. A NaN pose keeps the last half.
        if (!poseIsNaN) half = Field.cellForSide(pose.y(), half);
        // Decided once, every loop, so aiming and FireControl can't disagree, and the wheel
        // spins for the shot or the pass before fire is pressed.
        aimMode = decideAimMode(upCell, half, FireControl.PASS_ENABLED);
        // A NaN pose keeps last loop's answer too, so a one-loop glitch pauses a zone-fire burst
        // (as it does one with RB held) instead of ending it.
        if (RobotState.alliance == null) inZone = false;
        else if (!poseIsNaN) inZone = ShootingZone.overlaps(RobotState.alliance, shootingZoneCell(), pose);
        // Auto's battery savers (see the class comment): no aim at all, or the next shot stop's aim.
        shotGoal = null;
        if (wheelOff || quiet) aim = null;
        else if (aimFrom != null) aim = solveFrom(aimFrom);
        else aim = solve(pose, aimMode);

        if (aim != null) {
            lastFeedPower = aim.feedPower;
            lastRpm = aim.rpm;
            lastTurretDeg = aim.turretDeg;
        } else if (!isFiring() && !wheelOff && !quiet) {
            // No aim and no burst: the turret goes to idleTurretDeg (0, the front; Main TeleOp sets 180 with its back-only arc). The wheel keeps lastRpm (see below).
            // With wheelOff the turret stays where it is: moving it would only use the battery.
            lastTurretDeg = idleTurretDeg;
        }
        // No aim in the middle of a burst (NaN pose) keeps the last good aim. The rail pauses then
        // (not aimed), but moving the wheel would send a ball already past transfer2 into the wrong speed.
        // TeleOp, with an aim: the turret leads the turn the driver just asked for (TurnPredictor),
        // like Continuous Test. In auto, or at the turret's idle 0, it just goes to the angle.
        // ShotSolver.PREDICT already aims from a predicted heading, so then the turn is not led again.
        // A pass is never predicted (ShotSolver.solvePass), so it keeps the stick's lead.
        // A locked turret (turretcooked) ignores all of that: it goes to the lock angle and stays. The
        // trim is taken back out here, since with a lock it moves the heading instead (aimHeadingErrorDeg()).
        if (turretLocked()) {
            turret.setLockDeg(turretLockDeg);
            turret.setPowered(turretLockPowered);
            turret.setTargetDeg(turretLockDeg - turret.trimDeg());
        } else if (aim != null && driverPowers != null) turnPredictor.aim(turret, lastTurretDeg, !ShotSolver.PREDICT || shotGoal == null);
        else turret.setTargetDeg(lastTurretDeg);
        // The wheel is heavy and slow to spin up, so it spins from the first loop to the end of the
        // OpMode, empty storage or not: the aim's RPM, else the last aim's, else IDLE_RPM before the
        // first aim. Only the watchdog stops it (Shooter.update()), Robot.stop() at the end, and
        // wheelOff (auto, no shots left): target 0 is power 0, so the wheel coasts.
        if (wheelOff || quiet) shooter.setTargetRpm(0);
        else shooter.setTargetRpm(lastRpm > 0 ? lastRpm : ShotTables.IDLE_RPM);
        applyWheelOverride();

        boolean aimed = aimed();
        ready = aimed && shooter.atSpeed();
        // Nobody lets go of zone fire, and a burst that waits stops the intake. So zone fire starts
        // a burst only once the shot is ready, and keeps one only while the shot can come back.
        boolean zoneShot = zoneFire && inZone && (isFiring() ? shotCanComeBack() : ready);
        FireControl.Mode wanted = (!quiet && railOverride == RailOverride.NONE && (shootHeld || zoneShot)) ? aimMode : FireControl.Mode.NONE;
        // TeleOp: a ball at slot 1. The beams (slots 1, 3, 4) can't tell 1 stacked ball from 2,
        // so waiting for 2 would mean waiting for 3. Auto (singleBallBursts): any ball seen.
        boolean enoughBalls = assumeLoaded || (singleBallBursts ? !storage.isEmpty() : storage.slot1Occupied());
        fireControl.update(wanted, enoughBalls, stopAfterOneShot,
                ready, aimed, shooter.rpm(), shooter.effectiveTargetRpm());

        // Storage turning full starts the compression pulse (used in the collect branch below).
        boolean fullNow = storage.isFull();
        if (fullNow && !wasFull) compressTimer.reset();
        wasFull = fullNow;

        // Intake and transfer priority: unjam always wins, so a jam can be cleared at any time. Then feed
        // (transfer2 forward into the shooter). Then stopped while a burst waits or pauses, so balls stay
        // put for the shot. Collect is the default. Every branch but feed runs transfer2 backward (see Transfer).
        if (railOverride == RailOverride.ON) {
            applyRailOverride();
        } else if (unjamHeld) {
            intake.reverse();
            transfer.reverse();
        } else if (outtakeHeld) {
            intake.reverse();
            transfer.stop();
        } else if (forceFeed) {
            intake.feed(FEED_INTAKE_POWER);
            transfer.feed(FORCE_FEED_POWER);
        } else if (quiet) {
            // Done shooting or parking: transfer and transfer2 off, the intake still collects.
            intake.collect(storage.slot1Occupied(), storage.isFull());
            transfer.off();
        } else if (fireControl.feeding()) {
            intake.feed(FEED_INTAKE_POWER);
            transfer.feed(lastFeedPower);
        } else if (isFiring() || intakePaused) {
            intake.stop();
            transfer.stop();
        } else if (COMPRESS_ON && fullNow && compressTimer.milliseconds() < COMPRESS_MS) {
            // Just filled: a short push on the whole rail to press the 4th ball in.
            intake.run(COMPRESS_INTAKE_POWER);
            transfer.compress(COMPRESS_TRANSFER_POWER, COMPRESS_TRANSFER2_POWER);
        } else {
            intake.collect(storage.slot1Occupied(), storage.isFull());
            transfer.collect(storage.slot1Occupied());
        }

        flowerIntake.update();
        shooter.setFeeding(fireControl.feeding() || (forceFeed && !unjamHeld && railOverride == RailOverride.NONE));
        shooter.update();
        turret.update();
        if (LOG_MOVE_SHOTS) recordMoveShot(pose, driverPowers);

        // A guessed pose must not be saved, or a quick restart would restore it as trusted.
        // A NaN pose must not be saved either, or TeleOp would restore it as trusted.
        if (poseTrusted && !poseIsNaN) RobotState.savePose(pose);
    }

    /**
     * The aim is good: an alliance and a trusted pose, a target in range, the turret on it, and
     * the robot not moving too hard for the shot (ShotSolution.steady, the motion gate).
     * Never with aimFrom set: that aim is for the next shot stop, not for where the robot is.
     * The wheel's speed is left out on purpose: mid-burst it sags with every ball, and
     * FireControl checks it against BURST_RPM_FLOOR, and a target that has moved against
     * BURST_TARGET_MOVE_RPM, instead.
     */
    private boolean aimed() {
        return aim != null && aimFrom == null && wheelOverride == WheelOverride.NONE
                && aim.valid && aim.steady && canFire() && turretThere() && headingOnAim();
    }

    /** The turret is on its target. A locked turret with no servo power is held mechanically, so it always is. */
    private boolean turretThere() {
        return (turretLocked() && !turretLockPowered) || turret.onTarget();
    }

    /** The turret is locked at turretLockDeg and the heading aims (the turretcooked TeleOp). */
    public boolean turretLocked() {
        return !Double.isNaN(turretLockDeg);
    }

    /**
     * With the turret locked: how far the robot still has to turn for the turret to point at the
     * aim, degrees, counter-clockwise positive, the short way round. It is the angle from the robot's
     * front to the aim (plus the turret trim) minus the side the locked turret points out of
     * (turretLockFacesDeg, 180 = the back). NaN with no lock or no aim from where the robot is.
     */
    public double aimHeadingErrorDeg() {
        if (!turretLocked() || aim == null || aimFrom != null) return Double.NaN;
        return Angles.wrapDegrees(aim.turretDeg + turret.trimDeg() - turretLockFacesDeg);
    }

    /**
     * With the turret locked: the heading the robot must have at (x, y) for the turret, out the side it
     * faces (turretLockFacesDeg), to point at the shot from there (the shot standing still, the cell on that spot's half,
     * the turret trim in). Radians, wrapped; auto uses it to turn the robot onto each shot and each
     * look before it starts. NaN with no lock, no alliance, a bad pose, or a spot too close to the cell
     * or too far from it to shoot from.
     */
    public double lockedHeadingAt(Pose at) {
        return lockedHeadingAt(at, true);
    }

    /**
     * The same heading for a look with the turret's camera: the camera only has to point at the cell, so a
     * spot too close to shoot from still gets one (the look spots are 30.7 in. from their cell, under
     * SHOT_MIN_DISTANCE). NaN with no lock, no alliance or a bad pose.
     */
    public double lockedLookHeadingAt(Pose at) {
        return lockedHeadingAt(at, false);
    }

    private double lockedHeadingAt(Pose at, boolean needsShot) {
        if (!turretLocked() || RobotState.alliance == null || isBad(at)) return Double.NaN;
        ShotSolution shot = solveFrom(at);
        if (shot == null || (needsShot && !shot.valid)) return Double.NaN;
        double turnDeg = Angles.wrapDegrees(shot.turretDeg + turret.trimDeg() - turretLockFacesDeg);
        return Angles.wrapRadians(at.heading() + Math.toRadians(turnDeg));
    }

    /**
     * The turret, and so the camera on it, points at the aim from where the robot is, in range or not: the
     * turret is on its target and, with a locked turret, the robot has turned onto the aim. The hive camera's
     * looks count "not seen" time only while this is true, so a look that starts before the robot has turned
     * can't call a cell down.
     */
    public boolean pointsAtAim() {
        return aim != null && aimFrom == null && turretThere() && headingOnAim();
    }

    /** With the turret locked, the robot has turned onto the aim (within Turret.ON_TARGET_DEG). Always true with no lock. */
    private boolean headingOnAim() {
        return !turretLocked() || Math.abs(aimHeadingErrorDeg()) < Turret.ON_TARGET_DEG;
    }

    /** The shot is aimed, as of the last update() (see aimed()). Never while the laptop runs the wheel. */
    public boolean isAimed() {
        return aimed();
    }

    /** The wheel is at the aim's speed. Never while the laptop runs the wheel (wheelOverride). */
    public boolean wheelReady() {
        return wheelOverride == WheelOverride.NONE && shooter.atSpeed();
    }

    /** Inches to the aim point the RPM comes from (the led one with LEAD), or NaN with no aim. */
    public double aimDistance() {
        return aim != null ? aim.distance : Double.NaN;
    }

    /**
     * Remote Tune's wheel (wheelOverride), after update() has set its own target. The encoder
     * check runs first, on this loop's reading, and hands the wheel back to update() if it trips.
     */
    /** Remote Tune's rail (railOverride ON): the laptop's powers, with a guard against a jammed ball. */
    private void applyRailOverride() {
        double rpm = transfer.rpm2();
        boolean stalled = transfer.power2() > 0.5 && Math.abs(rpm) < RAIL_STALL_RPM;
        if (stalled && !railStalling) railStallTimer.reset();
        railStalling = stalled;
        if (stalled && railStallTimer.seconds() > RAIL_STALL_SEC) {
            railOverrideProblem = String.format(java.util.Locale.US,
                    "transfer2 stalled: power %.2f but %.0f RPM for %.0f s (a jammed ball?): rail off, 'rail release' to go on",
                    transfer.power2(), rpm, RAIL_STALL_SEC);
            railIntakePower = 0;
            railTransferPower = 0;
            railTransfer2Power = 0;
            railTransfer2Rpm = Double.NaN;
            railStalling = false;
        }
        intake.run(railIntakePower);
        if (Double.isNaN(railTransfer2Rpm)) transfer.setTestPowers(railTransferPower, railTransfer2Power);
        else transfer.setTestRpm(railTransferPower, railTransfer2Rpm);
    }

    private void applyWheelOverride() {
        boolean looksDead = wheelOverride == WheelOverride.POWER
                && pushedNotTurning(wheelOverridePower, shooter.rpm(), WHEEL_CHECK_POWER, WHEEL_CHECK_RPM);
        if (!looksDead) {
            wheelSeemsFine.reset();
        } else if (wheelSeemsFine.seconds() > WHEEL_CHECK_SEC) {
            wheelOverrideProblem = String.format(java.util.Locale.US,
                    "encoder check: power %.2f for %.1f s but the RPM read %.0f (check the encoder cable, "
                            + "Shooter.ENCODER_REVERSED and REVERSED): the wheel is off",
                    wheelOverridePower, WHEEL_CHECK_SEC, shooter.rpm());
            wheelOverride = WheelOverride.TARGET;
            wheelOverrideRpm = 0;
        }
        if (wheelOverride == WheelOverride.POWER) shooter.setTestPower(wheelOverridePower);
        else if (wheelOverride == WheelOverride.TARGET) shooter.setTargetRpm(overrideTarget(wheelOverrideRpm, shooter.trimRpm()));
    }

    /** Open loop pushed harder than checkPower while the wheel reads under checkRpm: a dead, loose or backward encoder. */
    static boolean pushedNotTurning(double power, double rpm, double checkPower, double checkRpm) {
        return power > checkPower && rpm < checkRpm;
    }

    /**
     * What to give Shooter.setTargetRpm so the wheel's real target (target plus trim) is exactly
     * rpm. 0 stays 0 (coast), and it never goes below 0.
     */
    static double overrideTarget(double rpm, double trimRpm) {
        if (rpm <= 0) return 0;
        return Math.max(0, rpm - trimRpm);
    }

    /**
     * Zone fire, during a burst: true while the shot is only off for a moment, which
     * FireControl rides out by pausing the rail (the turret settling, the wheel sagging,
     * a NaN pose, the turret at its limit while the robot turns). False when it can't come
     * back from here: no trusted pose, out of range (the OUT_OF_RANGE warning), or the
     * shooter's watchdog has turned it off.
     */
    private boolean shotCanComeBack() {
        if (!canFire() || shooter.watchdogTripped()) return false;
        // No aim to check while the pose is NaN. The last good aim holds and the rail pauses.
        if (poseIsNaN) return true;
        return aim != null && aim.valid;
    }

    /** A NaN or an infinite number in it: both count as a NaN pose. */
    private static boolean isBad(Pose pose) {
        return !Double.isFinite(pose.x()) || !Double.isFinite(pose.y()) || !Double.isFinite(pose.heading());
    }

    private static boolean isBad(Velocity velocity) {
        return !Double.isFinite(velocity.vx) || !Double.isFinite(velocity.vy) || !Double.isFinite(velocity.omega);
    }

    private ShotSolution solve(Pose pose, FireControl.Mode mode) {
        if (RobotState.alliance == null) return null;
        // A NaN would send the flywheel to the top RPM and the turret to a NaN angle, so don't aim at all.
        if (poseIsNaN) return null;
        // Wrong half with passing off: nothing to aim at.
        if (mode == FireControl.Mode.NONE) return null;
        if (mode == FireControl.Mode.PASS) {
            return solver.solvePass(pose, Field.passTarget(RobotState.alliance, half));
        }
        // SHOOT only happens on the up cell's own half, or with no up cell picked,
        // so the cell to aim at is always the one on the robot's half.
        RobotState.targetCell = half;
        Pose cell = Field.cellTarget(RobotState.alliance, half);
        shotGoal = cell;
        // TeleOp: the prediction comes from the sticks. Auto: from the measured acceleration.
        return solver.solveShot(pose, drive.velocity(), cell, sticks != null ? drivePredictor : null);
    }

    /**
     * One row for the move shot log: what this update() used. A loop with no shot aimed from
     * where the robot is (a pass, none, auto's preset) has aim_valid 0 and NaN aim numbers.
     */
    private void recordMoveShot(Pose pose, DrivePowers driverPowers) {
        if (moveShotLog.isEmpty()) {
            // The numbers the run started with. The log's clock starts here too.
            moveShotClock.reset();
            moveShotLog.setSetting("LEAD", ShotSolver.LEAD);
            moveShotLog.setSetting("PREDICT", ShotSolver.PREDICT);
            moveShotLog.setSetting("TURRET_LATENCY_SEC", ShotSolver.TURRET_LATENCY_SEC);
            moveShotLog.setSetting("RELEASE_LATENCY_SEC", ShotSolver.RELEASE_LATENCY_SEC);
            moveShotLog.setSetting("VELOCITY_LATENCY_SEC", ShotSolver.VELOCITY_LATENCY_SEC);
            moveShotLog.setSetting("USE_ACCEL", ShotSolver.USE_ACCEL);
            moveShotLog.setSetting("ACCEL_FILTER", ShotSolver.ACCEL_FILTER);
            moveShotLog.setSetting("MAX_ACCEL", ShotSolver.MAX_ACCEL);
            moveShotLog.setSetting("MAX_ANGULAR_ACCEL", ShotSolver.MAX_ANGULAR_ACCEL);
            moveShotLog.setSetting("LEAD_ITERATIONS", ShotSolver.LEAD_ITERATIONS);
            moveShotLog.setSetting("FLIGHT_TIME_SCALE", ShotSolver.FLIGHT_TIME_SCALE);
            moveShotLog.setSetting("STILL_SPEED", ShotSolver.STILL_SPEED);
            moveShotLog.setSetting("STILL_TURN_DEG_PER_SEC", ShotSolver.STILL_TURN_DEG_PER_SEC);
            moveShotLog.setSetting("TURN_RATE_FILTER", ShotSolver.TURN_RATE_FILTER);
            moveShotLog.setSetting("MOTION_GATE", ShotSolver.MOTION_GATE);
            moveShotLog.setSetting("FLIGHT_TIME_ERROR", ShotSolver.FLIGHT_TIME_ERROR);
            moveShotLog.setSetting("TIMING_ERROR_SEC", ShotSolver.TIMING_ERROR_SEC);
            moveShotLog.setSetting("MAX_MOTION_MISS_IN", ShotSolver.MAX_MOTION_MISS_IN);
            moveShotLog.setSetting("WHEEL_LAG_SEC", ShotSolver.WHEEL_LAG_SEC);
            moveShotLog.setSetting("WHEEL_BEHIND_RPM", ShotSolver.WHEEL_BEHIND_RPM);
            moveShotLog.setSetting("DP_ENABLED", DrivePredictor.ENABLED);
            moveShotLog.setSetting("DP_MAX_FORWARD_SPEED", DrivePredictor.MAX_FORWARD_SPEED);
            moveShotLog.setSetting("DP_MAX_STRAFE_SPEED", DrivePredictor.MAX_STRAFE_SPEED);
            moveShotLog.setSetting("DP_TIME_CONSTANT_SEC", DrivePredictor.TIME_CONSTANT_SEC);
            moveShotLog.setSetting("TP_ENABLED", TurnPredictor.ENABLED);
            moveShotLog.setSetting("TP_LEAD_SEC", TurnPredictor.LEAD_SEC);
            moveShotLog.setSetting("TP_MAX_TURN_RATE_DEG_PER_SEC", TurnPredictor.MAX_TURN_RATE_DEG_PER_SEC);
            moveShotLog.setSetting("TP_TURN_TIME_CONSTANT_SEC", TurnPredictor.TURN_TIME_CONSTANT_SEC);
            moveShotLog.setSetting("TURRET_DEG_PER_SEC", Turret.TURRET_DEG_PER_SEC);
            moveShotLog.setSetting("AIM_SHIFT_IN", ShotTables.AIM_SHIFT_IN);
            moveShotLog.setSetting("SHOT_RPM", ShotTables.SHOT_RPM);
            moveShotLog.setSetting("SHOT_FLIGHT_TIME", ShotTables.SHOT_FLIGHT_TIME);
            moveShotLog.setSetting("RPM_TOLERANCE", Shooter.RPM_TOLERANCE);
            moveShotLog.setSetting("alliance", String.valueOf(RobotState.alliance));
        }
        MoveShotLog.Row row = moveShotRow;
        row.tSec = moveShotClock.seconds();
        row.x = pose.x();
        row.y = pose.y();
        row.heading = pose.heading();
        Velocity velocity = drive.velocity();
        row.vx = velocity.vx;
        row.vy = velocity.vy;
        row.omega = velocity.omega;
        // Robot-centric, counter-clockwise positive (Pedro's sign). NaN without a drive() call (auto).
        row.turnPower = driverPowers != null ? driverPowers.turn() : Double.NaN;
        row.forwardPower = driverPowers != null ? driverPowers.forward() : Double.NaN;
        row.strafePower = driverPowers != null ? driverPowers.strafe() : Double.NaN;
        // A shot solved from where the robot is this loop. Not a pass, not auto's preset (aimFrom).
        boolean shotAim = shotGoal != null && aim != null && aimFrom == null;
        row.aimValid = shotAim;
        row.goalX = shotAim ? shotGoal.x() : Double.NaN;
        row.goalY = shotAim ? shotGoal.y() : Double.NaN;
        row.distance = shotAim ? aim.distance : Double.NaN;
        row.targetDistance = shotAim ? aim.targetDistance : Double.NaN;
        Velocity launch = solver.lastLaunchVelocity();
        row.launchVx = shotAim ? launch.vx : Double.NaN;
        row.launchVy = shotAim ? launch.vy : Double.NaN;
        row.motionMissIn = shotAim ? aim.motionMissIn : Double.NaN;
        row.fireHeld = shotAim && !aim.steady;
        row.turretCmdDeg = Angles.wrapDegrees(turret.commandDeg());
        row.turretEstDeg = Angles.wrapDegrees(turret.angleDeg());
        row.rpmTarget = shooter.effectiveTargetRpm();
        row.rpm = shooter.rpm();
        row.feeding = fireControl.feeding();
        row.shots = fireControl.totalShots();
        row.mark = pendingMark;
        // A mark made once the log is full is lost, like the rows.
        moveShotLog.add(row);
        pendingMark = MoveShotLog.MARK_NONE;
    }

    /**
     * Auto's preset: the shot from a pose the robot is driving to, standing still there, at the
     * cell on that pose's half of the field.
     */
    private ShotSolution solveFrom(Pose from) {
        if (RobotState.alliance == null) return null;
        Cell cell = Field.cellForSide(from.y(), half);
        return solver.solveStill(from, Field.cellTarget(RobotState.alliance, cell));
    }

    /** The problems active as of the last update(). It is a new set each call, so the caller may keep it. */
    public Set<Warning> warnings() {
        Set<Warning> active = EnumSet.noneOf(Warning.class);
        if (RobotState.alliance == null) active.add(Warning.NO_ALLIANCE);
        else if (!poseTrusted) active.add(Warning.POSE_UNKNOWN);
        if (poseIsNaN) active.add(Warning.POSE_NAN);
        if (aim != null && !aim.valid) active.add(Warning.OUT_OF_RANGE);
        if (aim != null && !turret.canReach()) active.add(Warning.TURRET_LIMIT);
        if (Turret.servosOffProblem() != null) active.add(Warning.TURRET_SERVO_OFF);
        if (shooter.watchdogTripped()) active.add(Warning.SHOOTER_OFF);
        if (ShotTables.orderProblem() != null) active.add(Warning.SHOT_TABLE_ORDER);
        return active;
    }

    /** Problems the drivers must see. Shown even when the rest of telemetry is off. */
    public void addWarnings(Telemetry telemetry) {
        for (Warning warning : warnings()) telemetry.addLine(warning.text);
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Alliance / cell", "%s / %s", RobotState.alliance, RobotState.targetCell);
        telemetry.addData("Fire", "%s%s", fireControl.status(), ready ? " (ready)" : "");
        if (quiet) telemetry.addData("Aim", "quiet: wheel and transfers off, intake on (auto, done shooting or parking)");
        else if (wheelOff) telemetry.addData("Aim", "wheel off (auto, no shots left)");
        else if (aimFrom != null) telemetry.addLine("Aim is preset for the next shot stop (auto)");
        if (aim != null) {
            // The real distance first. RPM and range use the led distance, which only differs while LEAD is moving the aim point.
            if (Math.round(aim.distance) != Math.round(aim.targetDistance)) {
                telemetry.addData("Aim", "%.0f in (with lead %.0f in), %.0f rpm", aim.targetDistance, aim.distance, aim.rpm);
            } else {
                telemetry.addData("Aim", "%.0f in, %.0f rpm", aim.distance, aim.rpm);
            }
        }
        if (shotGoal != null) solver.addTelemetry(telemetry, drive.velocity());
        if (turretLocked()) telemetry.addData("Turret lock", "servo angle %.0f°, shoots %.0f° from the front, heading %.1f° off the aim", turretLockDeg, turretLockFacesDeg, aimHeadingErrorDeg());
        telemetry.addData("Turn prediction", TurnPredictor.ENABLED
                ? String.format("on, lead %.1f deg", turnPredictor.headingAheadDeg())
                : "off");
        drive.addTelemetry(telemetry);
        storage.addTelemetry(telemetry);
        intake.addTelemetry(telemetry);
        transfer.addTelemetry(telemetry);
        flowerIntake.addTelemetry(telemetry);
        shooter.addTelemetry(telemetry);
        turret.addTelemetry(telemetry);
        hiveCamera.addTelemetry(telemetry);
    }
}
