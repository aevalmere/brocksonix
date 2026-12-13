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
 * the wheel coasts and the turret stays where it is.
 *
 * The hood is fixed (topspin undershooter): the RPM sets the range, from ShotTables.SHOT_RPM by distance.
 * The turret turns only between Turret.minDeg() and maxDeg(); a target past them is not aimed
 * (the TURRET_LIMIT warning) until the robot turns.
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
    private final ElapsedTime loopTimer = new ElapsedTime();
    /** Since the open-loop override last looked fine (wheel turning, or not pushed hard). */
    private final ElapsedTime wheelSeemsFine = new ElapsedTime();
    private final MoveShotLog moveShotLog = new MoveShotLog();
    /** Filled and handed to moveShotLog every loop, so recording makes nothing new. */
    private final MoveShotLog.Row moveShotRow = new MoveShotLog.Row();
    private final ElapsedTime moveShotClock = new ElapsedTime();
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
        transfer = new Transfer(hardwareMap);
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
        if (wheelOff) return "wheel off (no shots left)";
        if (wheelOverride != WheelOverride.NONE) return "wheel run by the laptop (Remote Tune)";
        if (aimFrom != null) return "aim preset for the next stop";
        if (aim == null || !aim.valid) return "no aim (out of range?)";
        if (!turret.onTarget()) return "turret moving";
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
        if (wheelOff) aim = null;
        else if (aimFrom != null) aim = solveFrom(aimFrom);
        else aim = solve(pose, aimMode);

        if (aim != null) {
            lastFeedPower = aim.feedPower;
            lastRpm = aim.rpm;
            lastTurretDeg = aim.turretDeg;
        } else if (!isFiring() && !wheelOff) {
            // No aim and no burst: the turret goes to 0. The wheel keeps lastRpm (see below).
            // With wheelOff the turret stays where it is: moving it would only use the battery.
            lastTurretDeg = 0;
        }
        // No aim in the middle of a burst (NaN pose) keeps the last good aim. The rail pauses then
        // (not aimed), but moving the wheel would send a ball already past transfer2 into the wrong speed.
        // TeleOp, with an aim: the turret leads the turn the driver just asked for (TurnPredictor),
        // like Continuous Test. In auto, or at the turret's idle 0, it just goes to the angle.
        // ShotSolver.PREDICT already aims from a predicted heading, so then the turn is not led again.
        if (aim != null && driverPowers != null) turnPredictor.aim(turret, lastTurretDeg, !ShotSolver.PREDICT);
        else turret.setTargetDeg(lastTurretDeg);
        // The wheel is heavy and slow to spin up, so it spins from the first loop to the end of the
        // OpMode, empty storage or not: the aim's RPM, else the last aim's, else IDLE_RPM before the
        // first aim. Only the watchdog stops it (Shooter.update()), Robot.stop() at the end, and
        // wheelOff (auto, no shots left): target 0 is power 0, so the wheel coasts.
        if (wheelOff) shooter.setTargetRpm(0);
        else shooter.setTargetRpm(lastRpm > 0 ? lastRpm : ShotTables.IDLE_RPM);
        applyWheelOverride();

        boolean aimed = aimed();
        ready = aimed && shooter.atSpeed();
        // Nobody lets go of zone fire, and a burst that waits stops the intake. So zone fire starts
        // a burst only once the shot is ready, and keeps one only while the shot can come back.
        boolean zoneShot = zoneFire && inZone && (isFiring() ? shotCanComeBack() : ready);
        FireControl.Mode wanted = (shootHeld || zoneShot) ? aimMode : FireControl.Mode.NONE;
        // TeleOp: a ball at slot 1. The beams (slots 1, 3, 4) can't tell 1 stacked ball from 2,
        // so waiting for 2 would mean waiting for 3. Auto (singleBallBursts): any ball seen.
        boolean enoughBalls = assumeLoaded || (singleBallBursts ? !storage.isEmpty() : storage.slot1Occupied());
        fireControl.update(wanted, enoughBalls, stopAfterOneShot,
                ready, aimed, shooter.rpm(), shooter.effectiveTargetRpm());

        // Intake and transfer priority: unjam always wins, so a jam can be cleared at any time. Then feed
        // (transfer2 forward into the shooter). Then stopped while a burst waits or pauses, so balls stay
        // put for the shot. Collect is the default. Every branch but feed runs transfer2 backward (see Transfer).
        if (unjamHeld) {
            intake.reverse();
            transfer.reverse();
        } else if (fireControl.feeding()) {
            intake.feed(lastFeedPower);
            transfer.feed(lastFeedPower);
        } else if (isFiring() || intakePaused) {
            intake.stop();
            transfer.stop();
        } else {
            intake.collect(storage.slot1Occupied(), storage.isFull());
            transfer.collect(storage.slot1Occupied());
        }

        flowerIntake.update();
        shooter.setFeeding(fireControl.feeding());
        shooter.update();
        turret.update();
        if (LOG_MOVE_SHOTS) recordMoveShot(pose, driverPowers);

        // A guessed pose must not be saved, or a quick restart would restore it as trusted.
        // A NaN pose must not be saved either, or TeleOp would restore it as trusted.
        if (poseTrusted && !poseIsNaN) RobotState.savePose(pose);
    }

    /**
     * The aim is good: an alliance and a trusted pose, a target in range, and the turret on it.
     * Never with aimFrom set: that aim is for the next shot stop, not for where the robot is.
     * The wheel's speed is left out on purpose: mid-burst it sags with every ball, and
     * FireControl checks it against BURST_RPM_FLOOR, and a target that has moved against
     * BURST_TARGET_MOVE_RPM, instead.
     */
    private boolean aimed() {
        return aim != null && aimFrom == null && wheelOverride == WheelOverride.NONE
                && aim.valid && canFire() && turret.onTarget();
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

    private static boolean isBad(Pose pose) {
        return Double.isNaN(pose.x()) || Double.isNaN(pose.y()) || Double.isNaN(pose.heading());
    }

    private static boolean isBad(Velocity velocity) {
        return Double.isNaN(velocity.vx) || Double.isNaN(velocity.vy) || Double.isNaN(velocity.omega);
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
        return solver.solveShot(pose, drive.velocity(), cell);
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
        return solver.solveShot(from, new Velocity(0, 0, 0), Field.cellTarget(RobotState.alliance, cell));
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
        if (wheelOff) telemetry.addData("Aim", "wheel off (auto, no shots left)");
        else if (aimFrom != null) telemetry.addLine("Aim is preset for the next shot stop (auto)");
        if (aim != null) {
            // The real distance first. RPM and range use the led distance, which only differs while LEAD is moving the aim point.
            if (Math.round(aim.distance) != Math.round(aim.targetDistance)) {
                telemetry.addData("Aim", "%.0f in (with lead %.0f in), %.0f rpm", aim.targetDistance, aim.distance, aim.rpm);
            } else {
                telemetry.addData("Aim", "%.0f in, %.0f rpm", aim.distance, aim.rpm);
            }
        }
        if (ShotSolver.LEAD || ShotSolver.PREDICT) solver.addTelemetry(telemetry, drive.velocity());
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
