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
import org.firstinspires.ftc.teamcode.robot.shot.ShotSolution;
import org.firstinspires.ftc.teamcode.robot.shot.ShotSolver;
import org.firstinspires.ftc.teamcode.robot.shot.ShotTables;
import org.firstinspires.ftc.teamcode.robot.shot.TurnPredictor;
import org.firstinspires.ftc.teamcode.robot.subsystems.CoaxHood;
import org.firstinspires.ftc.teamcode.robot.subsystems.Door;
import org.firstinspires.ftc.teamcode.robot.subsystems.Drive;
import org.firstinspires.ftc.teamcode.robot.subsystems.FlowerIntake;
import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.robot.subsystems.Storage;
import org.firstinspires.ftc.teamcode.robot.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;

import java.util.EnumSet;
import java.util.Set;

/**
 * The whole robot. OpModes set what the drivers want (the public fields and
 * methods), then call update() once per loop, which decides what every
 * mechanism does and writes it to the hardware.
 *
 * Test OpModes skip this class and build only the subsystems they need.
 *
 * Shoot or pass is picked here, not by a button. In TeleOp, driver 2 picks which
 * of our HIVE's cells is up (upCell). Its opening faces out along y, so it only
 * scores from its own half of the field: there firing shoots at it, and from the
 * other half firing passes to the pass target on the robot's own half (with
 * FireControl.PASS_ENABLED off, it does nothing there). With no up cell picked,
 * as in every auto, it shoots at the cell on the robot's own half. The aim is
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
 * Two hoods are supported, and HOOD picks which one is used, live in Panels:
 * STATIC (fixed launch angle, RPM from ShotTables' shot spots by angle, then distance) or COAX (the coax hood:
 * COAX_RPM for the wheel, and HoodSolver picks the angle from the wheel's real
 * speed). The coax hood servo is optional in the robot configuration. With it on
 * the robot and STATIC picked, the hood holds the static hood's angle, so the
 * static tables still fit and the two can be swapped at any time.
 */
@Configurable
public class Robot {
    // The robot has the coax hood. Without it in the configuration, COAX falls back to STATIC (HOOD_MISSING).
    /** Which hood shoots. Takes effect between bursts, never in the middle of one. */
    public static HoodType HOOD = HoodType.COAX;
    // TODO(16): Main TeleOp, hold RB with 4 balls: raise for faster bursts while the hood makes up for the dip; lower if balls fired during recovery miss.
    /**
     * Coax hood only: the wheel must be within this many RPM of its target to fire. Wider than
     * Shooter.RPM_TOLERANCE on purpose: the hood angle is solved for the real RPM.
     */
    public static double COAX_RPM_TOLERANCE = 300;

    // OpModes may call these directly: drive, the flower intake, the aim trims (turret, shooter and coax hood),
    // and setPose/relocalize/relocalizeHeading. update() decides everything else (the intake and transfer, the door, and the shooter,
    // turret and coax hood targets) from scratch every loop, so a direct call there is overwritten on the next update().
    // To change those, set shootHeld, zoneFire, upCell, unjamHeld, singleBallBursts or stopAfterOneShot instead.
    public final Drive drive;
    public final Storage storage;
    public final Intake intake;
    public final Transfer transfer;
    public final Door door;
    public final FlowerIntake flowerIntake;
    public final Shooter shooter;
    public final Turret turret;
    /** The coax turret's hood, or null when the configuration has no coax servo or hood encoder (CoaxHood.isConfigured). */
    public final CoaxHood coaxHood;
    /** Battery voltage, shared by the shooter and turret. Other code (like AgateFlow) can read it too. */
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
     * Auto only: lets a burst start with any ball seen, even one not yet at the door. TeleOp leaves
     * this off, so a burst needs a ball at the door (Storage.slot1Occupied()).
     */
    public boolean singleBallBursts = false;
    /** Auto only: the burst ends by itself after the first shot is counted (RobotCommands.shoot()). */
    public boolean stopAfterOneShot = false;

    private final BulkReads bulkReads;
    private final ShotSolver solver = new ShotSolver();
    private final FireControl fireControl = new FireControl();
    /** TeleOp: predicts the robot's turn from the turn power sent, so the turret turns with it (see update()). */
    private final TurnPredictor turnPredictor = new TurnPredictor();
    private final ElapsedTime loopTimer = new ElapsedTime();

    private ShotSolution aim;
    /**
     * Feed power, flywheel RPM and turret angle from the last good aim. aim can go null
     * in the middle of a burst (NaN pose). The rail pauses then, but a ball already past
     * the door still needs a wheel and turret that stay where they were.
     */
    private double lastFeedPower = 0;
    private double lastRpm = 0;
    private double lastTurretDeg = 0;
    /** The pose or velocity had a NaN this loop (odometry glitch). Nothing is aimed or saved while true. */
    private boolean poseIsNaN = false;
    /** The shot is ready this loop: aimed, and the wheel at speed. Starts a burst. */
    private boolean ready = false;
    /** The coax hood shoots this loop (HOOD is COAX and the hood servo is configured). */
    private boolean coax = false;
    /** Coax hood: the wheel is near its target but no hood angle scores from here (too close or too far for the hood). */
    private boolean hoodOutOfReach = false;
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
        door = new Door(hardwareMap);
        flowerIntake = new FlowerIntake(hardwareMap);
        shooter = new Shooter(hardwareMap, voltage);
        turret = new Turret(hardwareMap, voltage);
        // Optional: a robot with the static hood has no coax servo or hood encoder in its configuration.
        coaxHood = CoaxHood.isConfigured(hardwareMap) ? new CoaxHood(hardwareMap) : null;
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
        if (coaxHood != null) coaxHood.resetTrim();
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

    /**
     * Driver 2: runs the door into its open stop and back, to re-zero it (Door's class comment).
     * Only with the CR door (Door.USE_CR); the positional door has nothing to re-zero.
     * Refused during a burst. The rail stops and the transfer backs off while it runs.
     *
     * @return whether it started
     */
    public boolean rezeroDoor() {
        if (isFiring() || !door.canRezero()) return false;
        door.rezero();
        return true;
    }

    public boolean isFiring() {
        return fireControl.isFiring();
    }

    /** Shots counted since the Robot was built. It never resets, so compare against an earlier reading. */
    public int shotsFired() {
        return fireControl.totalShots();
    }

    /** Aiming needs the alliance and a trusted pose. Without them, nothing fires. */
    public boolean canFire() {
        return RobotState.alliance != null && poseTrusted;
    }

    /** True when the coax hood shoots: HOOD is COAX and its servo is configured. Changes only between bursts. */
    public boolean usingCoaxHood() {
        return coax;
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
        if (upCell == null) return "not picked (D2 LB/RB) | own half (" + half + ")";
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
     */
    public void stop() {
        drive.stop();
    }

    public void update() {
        double dt = loopTimer.seconds();
        loopTimer.reset();
        // What the driver sent this loop. Read before drive.update(), which forgets it. Null in auto.
        DrivePowers driverPowers = drive.manualPowers();
        turnPredictor.update(driverPowers != null ? driverPowers : DrivePowers.zero(), dt);

        bulkReads.clear();
        drive.update();
        storage.update();
        // Read at the top, write at the end (the shooter.update() and turret.update() calls below),
        // so every decision this loop uses this loop's readings, not last loop's.
        shooter.readSensors();
        turret.readSensors();
        if (coaxHood != null) coaxHood.readSensors(turret.angleDeg());

        // A Panels switch takes effect between bursts only: mid-burst it would change the RPM
        // and the hood under a ball that is already being fed.
        if (!isFiring()) {
            boolean nowCoax = HOOD == HoodType.COAX && coaxHood != null;
            if (nowCoax != coax) {
                // Each trim was set for the other hood (in COAX, driver 2 trims the hood, not the RPM).
                shooter.resetTrim();
                if (coaxHood != null) coaxHood.resetTrim();
            }
            coax = nowCoax;
        }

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
        aim = solve(pose, aimMode);

        if (aim != null) {
            lastFeedPower = aim.feedPower;
            lastRpm = aim.rpm;
            lastTurretDeg = aim.turretDeg;
        } else if (!isFiring()) {
            // No aim and no burst: the turret goes to 0 and the wheel stops.
            lastRpm = 0;
            lastTurretDeg = 0;
        }
        // No aim in the middle of a burst (NaN pose) keeps the last good aim. The rail pauses then
        // (not aimed), but cutting the wheel would send a ball already past the door into a slowing wheel.
        // TeleOp, with an aim: the turret leads the turn the driver just asked for (TurnPredictor),
        // like Continuous Test. In auto, or at the turret's idle 0, it just goes to the angle.
        // ShotSolver.PREDICT already aims from a predicted heading, so then only the rate is added.
        if (aim != null && driverPowers != null) turnPredictor.aim(turret, lastTurretDeg, !ShotSolver.PREDICT);
        else turret.setTargetDeg(lastTurretDeg);
        // Written here, not at the end with the others: the coax hood has to follow this loop's
        // turret power, or the hood moves whenever the turret turns.
        turret.update();
        // Spin up whenever a ball is stored, so the wheel is already at speed when shoot is pressed.
        // It stays up for the whole burst too, so the wheel isn't cut while the last ball is still going through.
        shooter.setTargetRpm((isFiring() || !storage.isEmpty()) ? lastRpm : 0);
        if (coaxHood != null) {
            aimHood();
            // Right after the turret, so the coax follows its power (CoaxHood's class comment),
            // and before atTarget() below, so that counts this loop's move.
            coaxHood.update(turret.power());
        }

        boolean aimed = aimed();
        ready = aimed && wheelReady();
        hoodOutOfReach = coax && aim != null && aim.valid && !aim.hoodCanScore() && wheelNearTarget();
        // Nobody lets go of zone fire, and a burst that waits stops the intake. So zone fire starts
        // a burst only once the shot is ready, and keeps one only while the shot can come back.
        boolean zoneShot = zoneFire && inZone && (isFiring() ? shotCanComeBack() : ready);
        FireControl.Mode wanted = (shootHeld || zoneShot) ? aimMode : FireControl.Mode.NONE;
        // TeleOp: a ball at the door. The beams (slots 1, 3, 4) can't tell 1 stacked ball from 2,
        // so waiting for 2 would mean waiting for 3. Auto (singleBallBursts): any ball seen.
        boolean enoughBalls = singleBallBursts ? !storage.isEmpty() : storage.slot1Occupied();
        fireControl.update(wanted, enoughBalls, stopAfterOneShot,
                ready, aimed, shooter.rpm(), shooter.effectiveTargetRpm(), door.isFullyOpen());
        shooter.setBoost(isFiring());

        // Open for the whole burst: the rail feeds without stopping, and the door never closes on a ball (see FireControl).
        if (fireControl.doorOpen()) door.open();
        else door.close();

        // Intake and transfer priority: unjam always wins, so a jam can be cleared at any time. Then a door re-zero (the transfer backs off). Then feed.
        // Then stopped: while a burst waits, pauses or closes, the door is open, so the rail has to hold the balls back.
        // Collect is the default.
        if (unjamHeld) {
            intake.reverse();
            transfer.reverse();
        } else if (door.isRezeroing()) {
            // The door opens for a moment: back the ball at the door away from the wheel.
            intake.stop();
            transfer.reverse();
        } else if (fireControl.feeding()) {
            intake.feed(lastFeedPower);
            transfer.feed(lastFeedPower);
        } else if (isFiring() || !door.isFullyClosed()) {
            // After a burst, stay stopped until the door is closed, or the next ball reaches it half open.
            intake.stop();
            transfer.stop();
        } else {
            intake.collect(storage.isFull());
            transfer.collect(storage.slot1Occupied());
        }

        door.update();
        flowerIntake.update();
        shooter.update();

        // A guessed pose must not be saved, or a quick restart would restore it as trusted.
        // A NaN pose must not be saved either, or TeleOp would restore it as trusted.
        if (poseTrusted && !poseIsNaN) RobotState.savePose(pose);
    }

    /**
     * Where the coax hood goes. With STATIC picked it holds the static hood's angle. Otherwise
     * it follows the angle solved for the wheel's real RPM, for shots and passes alike. No angle
     * at this RPM (the wheel is still spinning up) or no aim in the middle of a burst (NaN pose):
     * it stays where it is, like the turret.
     */
    private void aimHood() {
        if (!coax) coaxHood.setTargetDeg(CoaxHood.STATIC_LAUNCH_DEG);
        else if (aim != null && aim.hoodCanScore()) coaxHood.setTargetDeg(aim.launchDeg);
        else if (aim == null && !isFiring()) coaxHood.setTargetDeg(CoaxHood.IDLE_LAUNCH_DEG);
    }

    /**
     * The aim is good: an alliance and a trusted pose, a target in range, and the turret on it.
     * Static hood: a coax hood on the robot must have reached the static angle. Coax hood, shots
     * and passes alike: the hood must have an angle that scores at the wheel's real RPM, and be
     * there. The wheel's speed is left out on purpose: mid-burst it sags with every ball, and
     * FireControl checks it against BURST_RPM_FLOOR instead.
     */
    private boolean aimed() {
        if (aim == null || !aim.valid || !canFire() || !turret.onTarget()) return false;
        if (!coax) return coaxHood == null || coaxHood.atTarget();
        return aim.hoodCanScore() && coaxHood.atTarget();
    }

    /**
     * Static hood: the wheel must be at speed (Shooter.RPM_TOLERANCE). Coax hood: it only needs
     * to be within COAX_RPM_TOLERANCE, since the hood angle is solved for its real RPM. That is
     * what lets a coax burst start sooner. GNCE Ditto went further and ignored the RPM entirely
     * once an angle existed (readyToShoot in
     * https://github.com/GNCE/DECODEv2-Ditto/blob/c78b5268930d55c6d5a59c23922d9a8baf9f96e6/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/subsystems/Shooter.java).
     */
    private boolean wheelReady() {
        // The mapped hood table doesn't make up for RPM, so then the wheel must be at speed too.
        return coax && !ShotTables.COAX_USE_HOOD_TABLE ? wheelNearTarget() : shooter.atSpeed();
    }

    /**
     * Zone fire, during a burst: true while the shot is only off for a moment, which
     * FireControl rides out by pausing the rail (the turret settling, the wheel sagging,
     * a NaN pose). False when it can't come back from here: no trusted pose, out of range
     * (the OUT_OF_RANGE warning, the coax hood's included), or a watchdog has turned the
     * shooter or turret off. The coax hood uses hoodOutOfReach, not hoodCanScore(): while
     * the wheel sags no angle may score for a moment, and that must only pause the rail.
     */
    private boolean shotCanComeBack() {
        if (!canFire() || shooter.watchdogTripped() || turret.watchdogTripped()) return false;
        // No aim to check while the pose is NaN. The last good aim holds and the rail pauses.
        if (poseIsNaN) return true;
        return aim != null && aim.valid && !hoodOutOfReach;
    }

    private boolean wheelNearTarget() {
        double target = shooter.effectiveTargetRpm();
        return target > 0 && Math.abs(shooter.rpm() - target) < COAX_RPM_TOLERANCE;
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
        // The coax hood solves with the averaged RPM: steadier, so the hood servo doesn't shake.
        if (mode == FireControl.Mode.PASS) {
            Pose passTarget = Field.passTarget(RobotState.alliance, half);
            return coax ? solver.solveCoaxPass(pose, passTarget, shooter.averageRpm())
                    : solver.solvePass(pose, passTarget);
        }
        // SHOOT only happens on the up cell's own half, or with no up cell picked,
        // so the cell to aim at is always the one on the robot's half.
        RobotState.targetCell = half;
        Pose cell = Field.cellTarget(RobotState.alliance, half);
        return coax ? solver.solveCoaxShot(pose, drive.velocity(), cell, shooter.averageRpm())
                : solver.solveShot(pose, drive.velocity(), cell);
    }

    /** The problems active as of the last update(). It is a new set each call, so the caller may keep it. */
    public Set<Warning> warnings() {
        Set<Warning> active = EnumSet.noneOf(Warning.class);
        if (RobotState.alliance == null) active.add(Warning.NO_ALLIANCE);
        else if (!poseTrusted) active.add(Warning.POSE_UNKNOWN);
        if (poseIsNaN) active.add(Warning.POSE_NAN);
        if ((aim != null && !aim.valid) || hoodOutOfReach) active.add(Warning.OUT_OF_RANGE);
        if (shooter.watchdogTripped()) active.add(Warning.SHOOTER_OFF);
        if (turret.watchdogTripped()) active.add(Warning.TURRET_OFF);
        if (ShotTables.orderProblem() != null) active.add(Warning.SHOT_TABLE_ORDER);
        if (HOOD == HoodType.COAX && coaxHood == null) active.add(Warning.HOOD_MISSING);
        return active;
    }

    /** Problems the drivers must see. Shown even when the rest of telemetry is off. */
    public void addWarnings(Telemetry telemetry) {
        for (Warning warning : warnings()) telemetry.addLine(warning.text);
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Alliance / cell", "%s / %s", RobotState.alliance, RobotState.targetCell);
        telemetry.addData("Fire", "%s%s", fireControl.status(), ready ? " (ready)" : "");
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
                ? String.format("on, lead %.1f deg, feedforward %.0f deg/s",
                        turnPredictor.headingAheadDeg(), turnPredictor.feedforwardRateDegPerSec())
                : "off");
        if (!coax) {
            telemetry.addData("Hood", coaxHood == null ? "static" : "static (coax hood holding the static angle)");
        } else if (aim != null && aim.hoodCanScore()) {
            telemetry.addData("Hood", "coax, %.1f deg at %.0f rpm", aim.launchDeg, shooter.averageRpm());
        } else {
            telemetry.addData("Hood", "coax, no angle scores at %.0f rpm", shooter.averageRpm());
        }
        drive.addTelemetry(telemetry);
        storage.addTelemetry(telemetry);
        intake.addTelemetry(telemetry);
        transfer.addTelemetry(telemetry);
        door.addTelemetry(telemetry);
        flowerIntake.addTelemetry(telemetry);
        shooter.addTelemetry(telemetry);
        turret.addTelemetry(telemetry);
        if (coaxHood != null) coaxHood.addTelemetry(telemetry);
    }
}
