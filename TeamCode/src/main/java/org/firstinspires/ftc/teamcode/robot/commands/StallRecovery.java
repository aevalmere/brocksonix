package org.firstinspires.ftc.teamcode.robot.commands;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.AtomicPath;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.curves.Line;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.util.Angles;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

/**
 * Gets a sweep drive unstuck. A sweep pushes balls along a wall, and one can wedge between
 * the intake and the wall: the wheels drive, the robot doesn't move, and the path would sit
 * there until its timeout.
 *
 * It runs the drive and watches it. Stuck means the follower is on the path, more than
 * STALL_END_IN from its end, moving slower than STALL_SPEED and turning slower than
 * STALL_TURN_DEG_PER_SEC, for STALL_MS (not in the first START_GRACE_MS, while it speeds up).
 * Then:
 * 1. Back off: away from the nearest wall (or straight back along the path, away from any
 *    wall) until the robot's center is BACKOFF_TO_IN from that wall, so it can spin clear.
 * 2. Spin SPIN_DEG (a full turn by default), which knocks the ball loose.
 * 3. Carry on: a straight line from where it is to the stuck path's end, at its speed limit.
 * At most MAX_TRIES times per drive; after that the drive just ends (the auto moves on).
 * The drive's own end condition (storage full) still ends it at any point. Every phase has
 * a time limit, and the whole thing gives up after the drive's own timeout plus RECOVERY_SECONDS.
 * Interrupted (the ParkGuard, a timeout): the robot holds where it is.
 */
@Configurable
public class StallRecovery extends CommandBuilder {
    // TODO(14): Run a sweep with a ball wedged against the wall. Lower these until a stuck robot is caught within about half a second, but a slow sweep never counts as stuck.
    /** Slower than this (in/s) counts as not moving. */
    public static double STALL_SPEED = 3;
    /** Turning faster than this (deg/s) is moving, even standing still (a turn in place). */
    public static double STALL_TURN_DEG_PER_SEC = 30;
    /** Not moving this long (ms) is stuck. */
    public static double STALL_MS = 600;
    /** No stuck check this long after the drive starts (ms), while it speeds up. */
    public static double START_GRACE_MS = 500;
    /** Closer than this to the path's end (in.) is arriving, not stuck. */
    public static double STALL_END_IN = 4;
    // TODO(14): Watch a recovery: the robot must clear the wall before it spins, and the spin must free the ball without throwing balls out.
    /** Back off until the robot's center is this far from the wall (in.); its corners are 9.9 in. out. */
    public static double BACKOFF_TO_IN = 12;
    /** Away from every wall, back off this far along the path (in.). */
    public static double BACKOFF_IN = 6;
    public static double BACKOFF_POWER = 0.5;
    public static double BACKOFF_MS = 1200;
    /** How far to spin, degrees. */
    public static double SPIN_DEG = 360;
    public static double SPIN_POWER = 0.6;
    public static double SPIN_MS = 2000;
    /** Recoveries per drive. */
    public static int MAX_TRIES = 2;
    /** Extra time the recoveries may add on top of the drive's own timeout, seconds. */
    public static double RECOVERY_SECONDS = 4;
    /** A wall closer than this (center distance, in.) is the one to back off from. */
    public static double NEAR_WALL_IN = 18;

    /** The clock, seconds. Swapped in the desktop tests. */
    public static DoubleSupplier NOW = new DoubleSupplier() {
        private final ElapsedTime clock = new ElapsedTime();
        @Override
        public double getAsDouble() {
            return clock.seconds();
        }
    };

    private enum Phase { DRIVE, BACKOFF, SPIN, RESUME, DONE }

    private final Command drive;
    private final Follower follower;
    private final BooleanSupplier endEarly;
    private final double driveTimeoutS;

    private Phase phase = Phase.DONE;
    private boolean driveRunning = false;
    private int tries = 0;
    private double started, phaseStarted, slowSince;
    private Path stuckPath;
    private Pose phaseStart;
    private double awayX, awayY, wallCoord, wallSign;
    private boolean fromWall;
    private double spun, lastHeading;

    /**
     * @param drive         the path step (it ends itself: path done, end condition or timeout)
     * @param follower      the follower driving it
     * @param endEarly      the drive's end condition, checked while recovering; null for none
     * @param driveTimeoutS the drive's own timeout, for the overall limit
     */
    public StallRecovery(Command drive, Follower follower, BooleanSupplier endEarly, double driveTimeoutS) {
        this.drive = drive;
        this.follower = follower;
        this.endEarly = endEarly;
        this.driveTimeoutS = driveTimeoutS;
        requiring(drive.requirements());
        setPriority(drive.priority());
        setStart(this::begin);
        setExecute(this::step);
        setDone(() -> phase == Phase.DONE);
        setEnd(this::stop);
    }

    private void begin() {
        tries = 0;
        started = NOW.getAsDouble();
        slowSince = Double.NaN;
        phase = Phase.DRIVE;
        drive.start();
        driveRunning = true;
    }

    private void step() {
        double now = NOW.getAsDouble();
        if (phase != Phase.DRIVE && (now - started > driveTimeoutS + RECOVERY_SECONDS
                || (endEarly != null && endEarly.getAsBoolean()))) {
            follower.hold(follower.pose());
            phase = Phase.DONE;
            return;
        }
        switch (phase) {
            case DRIVE:
                if (drive.done()) {
                    endDrive(EndCondition.NATURALLY);
                    phase = Phase.DONE;
                    return;
                }
                drive.execute();
                if (stuck(now) && tries < MAX_TRIES) {
                    tries++;
                    stuckPath = follower.currentPath();
                    endDrive(EndCondition.INTERRUPTED);
                    startBackoff(now);
                }
                return;
            case BACKOFF:
                if (backedOff() || now - phaseStarted > BACKOFF_MS / 1000) {
                    phase = Phase.SPIN;
                    phaseStarted = now;
                    spun = 0;
                    lastHeading = follower.pose().heading();
                }
                follower.manual(phase == Phase.BACKOFF ? fieldPowers(awayX * BACKOFF_POWER, awayY * BACKOFF_POWER, 0)
                        : DrivePowers.zero());
                return;
            case SPIN:
                double h = follower.pose().heading();
                spun += Math.abs(Angles.wrapRadians(h - lastHeading));
                lastHeading = h;
                if (spun >= Math.toRadians(SPIN_DEG) || now - phaseStarted > SPIN_MS / 1000) {
                    resume(now);
                    return;
                }
                follower.manual(new DrivePowers(0, 0, SPIN_POWER));
                return;
            case RESUME:
                if (!follower.following()) {
                    phase = Phase.DONE;
                    return;
                }
                if (stuck(now) && tries < MAX_TRIES) {
                    tries++;
                    startBackoff(now);
                }
                return;
            default:
        }
    }

    /** Stuck on the path: see the class comment. Keeps its own timer. */
    private boolean stuck(double now) {
        if (now - started < START_GRACE_MS / 1000 || !follower.following() || follower.remainingDistance() < STALL_END_IN) {
            slowSince = Double.NaN;
            return false;
        }
        Velocity v = follower.velocity();
        boolean slow = Math.hypot(v.vx, v.vy) < STALL_SPEED && Math.abs(Math.toDegrees(v.omega)) < STALL_TURN_DEG_PER_SEC;
        if (!slow) {
            slowSince = Double.NaN;
            return false;
        }
        if (Double.isNaN(slowSince)) slowSince = now;
        if (now - slowSince >= STALL_MS / 1000) {
            slowSince = Double.NaN;
            return true;
        }
        return false;
    }

    /** Picks the way out: off the nearest wall, or straight back along the path. */
    private void startBackoff(double now) {
        Pose p = follower.pose();
        double[] dist = {p.x(), Field.SIZE - p.x(), p.y(), Field.SIZE - p.y()};
        int nearest = 0;
        for (int i = 1; i < 4; i++) if (dist[i] < dist[nearest]) nearest = i;
        fromWall = dist[nearest] < NEAR_WALL_IN;
        if (fromWall) {
            awayX = nearest == 0 ? 1 : nearest == 1 ? -1 : 0;
            awayY = nearest == 2 ? 1 : nearest == 3 ? -1 : 0;
            wallCoord = nearest < 2 ? (nearest == 0 ? 0 : Field.SIZE) : (nearest == 2 ? 0 : Field.SIZE);
            wallSign = nearest < 2 ? 0 : 1;
        } else {
            Vector2D t = follower.closestTangent();
            double len = Math.hypot(t.x(), t.y());
            awayX = len > 1e-6 ? -t.x() / len : -Math.cos(p.heading());
            awayY = len > 1e-6 ? -t.y() / len : -Math.sin(p.heading());
        }
        phaseStart = p;
        phaseStarted = now;
        phase = Phase.BACKOFF;
    }

    private boolean backedOff() {
        Pose p = follower.pose();
        if (fromWall) {
            double coord = wallSign == 0 ? p.x() : p.y();
            return Math.abs(coord - wallCoord) >= BACKOFF_TO_IN;
        }
        return Math.hypot(p.x() - phaseStart.x(), p.y() - phaseStart.y()) >= BACKOFF_IN;
    }

    /** A straight line from here to where the stuck path was going, at its speed limit. */
    private void resume(double now) {
        phaseStarted = now;
        slowSince = Double.NaN;
        if (stuckPath == null) {
            follower.hold(follower.pose());
            phase = Phase.DONE;
            return;
        }
        Pose here = follower.pose();
        Pose end = stuckPath.endPose();
        if (Math.hypot(end.x() - here.x(), end.y() - here.y()) < 1) {
            follower.hold(end);
            phase = Phase.DONE;
            return;
        }
        Path line = new AtomicPath(new Line(new Pose(here.x(), here.y()), new Pose(end.x(), end.y())))
                .linear(here.heading(), end.heading(), 0.5)
                .with(stuckPath.modifiers);
        follower.follow(line);
        phase = Phase.RESUME;
    }

    /** Field-frame powers (x toward blue, y away from the audience) to the robot's own frame. */
    private DrivePowers fieldPowers(double x, double y, double turn) {
        double h = follower.pose().heading();
        double forward = x * Math.cos(h) + y * Math.sin(h);
        double left = -x * Math.sin(h) + y * Math.cos(h);
        return new DrivePowers(forward, left, turn);
    }

    private void endDrive(EndCondition how) {
        if (!driveRunning) return;
        driveRunning = false;
        drive.end(how);
    }

    /** Ended from outside (the ParkGuard, a timeout): end the drive if it is running, and hold. */
    private void stop(EndCondition how) {
        if (driveRunning) {
            endDrive(how);
        } else if (phase != Phase.DONE || follower.manual() || follower.following()) {
            follower.hold(follower.pose());
        }
        phase = Phase.DONE;
    }

    /** How many times it has had to get unstuck in the drive running now, for telemetry and tests. */
    public int recoveries() {
        return tries;
    }
}
