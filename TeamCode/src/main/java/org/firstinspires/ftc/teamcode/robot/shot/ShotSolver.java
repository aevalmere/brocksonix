package org.firstinspires.ftc.teamcode.robot.shot;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.util.Angles;
import org.firstinspires.ftc.teamcode.util.LookupTable;
import org.firstinspires.ftc.teamcode.util.PIDF;

/**
 * Turns "robot is here, moving like this, target is there" into a turret
 * angle and an RPM. Built in layers, each with its own switch so it can be
 * turned off on the field (LEAD, PREDICT and MOTION_GATE start on):
 *
 * 1. Static: aim at the target, RPM from the distance (ShotTables.SHOT_RPM).
 *    Always on. A robot that stands still (slower than STILL_SPEED and
 *    STILL_TURN_DEG_PER_SEC) gets exactly this, so sensor noise can't move the aim.
 * 2. LEAD, the virtual goal: a ball keeps the robot's velocity, so it drifts
 *    velocity * flightTime while it flies. Aim at the spot that far back from the
 *    target instead: target - velocity * flightTime. That spot is the virtual goal,
 *    and the turret, the distance and the RPM all go by it. Repeated a few times,
 *    because moving the goal changes the distance, which changes the flight time.
 * 3. PREDICT: solve from where the robot will be, not where it is now.
 *    - Two moments, each solved whole (its own pose, velocity and virtual goal).
 *      The aim keeps updating every loop while a ball is fed, so the last aim before
 *      it leaves is about one loop old (RELEASE_LATENCY_SEC): the distance and RPM
 *      are solved for then. The turret needs TURRET_LATENCY_SEC to get to a new
 *      angle, so its angle is solved for then, and it is there when the ball leaves.
 *    - Who predicts. TeleOp: DrivePredictor, from the sticks, so a brake or a turn
 *      is known the loop the driver asks for it. Auto (no sticks): MotionPredictor,
 *      from the measured acceleration, which sees it a few loops later.
 *    - Pedro's velocity is a smoothed difference, so it is VELOCITY_LATENCY_SEC
 *      old. MotionPredictor moves it forward that much using the acceleration (USE_ACCEL).
 *    - A braking robot stops and stays stopped: the prediction never runs on
 *      backward. So a robot that brakes and fires gets no lead the wrong way.
 *    The acceleration estimate updates on every shot solve (every loop while
 *    aiming at the HIVE), also with PREDICT off, so it is ready the moment
 *    PREDICT is turned on.
 * 4. MOTION_GATE: how far the shot may miss because the robot moves, in inches across
 *    the cell's opening (ShotSolution.motionMissIn). Two parts, added:
 *    - the lead may be wrong: the speed across the shot line x the flight time x
 *      FLIGHT_TIME_ERROR (with LEAD off the whole lead is missing, so all of it counts);
 *    - the timing may be wrong: how far the turret's angle moves in TIMING_ERROR_SEC
 *      x the distance. Driving past, turning, braking and speeding up all show up here.
 *    Over MAX_MOTION_MISS_IN the solution is not steady, and Robot holds fire until it
 *    is. It also holds fire while the RPM the shot needs changes faster than the wheel
 *    can follow (more than WHEEL_BEHIND_RPM in WHEEL_LAG_SEC), which only happens driving
 *    toward or away from the HIVE where SHOT_RPM is steep. Standing still both are 0, so a standing shot is
 *    never held.
 *
 * PREDICT follows GNCE's DECODE (2025-26) robot Ditto, https://github.com/GNCE/DECODEv2-Ditto:
 * ShotPlanner's plan, predictWithStop and compensateVel in
 * https://github.com/GNCE/DECODEv2-Ditto/blob/c78b5268930d55c6d5a59c23922d9a8baf9f96e6/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/core/util/ShotPlanner.java
 *
 * Passes use layer 1 only: they land on the floor and don't need to be exact.
 */
@Configurable
public class ShotSolver {
    // TODO(11): On since Dec 13 2026, not yet checked on the robot. Drive steadily past the HIVE and fire. Lands ahead of the cell = flight times too short (raise FLIGHT_TIME_SCALE); behind = too long (lower it). Set false to go back to shots that only score standing still.
    public static boolean LEAD = true;
    // TODO(11): On since Dec 13 2026, not yet checked on the robot. Tune the latencies below with it on; set false if the turret twitches or leads the wrong way.
    public static boolean PREDICT = true;
    // TODO(11): With PREDICT on: if the turret lags while driving, raise it; if it aims ahead, lower it.
    /** Seconds the turret takes to get to a new angle. It aims from where the robot will be then. */
    public static double TURRET_LATENCY_SEC = 0.08;
    // TODO(11): About one loop (Loop ms in telemetry, 0.02 to 0.04 s). Not the feed time: the aim keeps updating while the ball is fed.
    /** How old the last aim is when the ball leaves. Distance, RPM and LEAD use where the robot will be then. */
    public static double RELEASE_LATENCY_SEC = 0.03;
    // TODO(11): With LEAD and PREDICT on, drive past the HIVE, brake hard and fire as it stops. Lands behind the cell (along the way it drove) = raise it; ahead = lower it.
    /** How old Pedro's velocity is (it's smoothed). PREDICT moves it forward this much using the acceleration. */
    // Measured Dec 10 2026 (3 Remote Tune lag drills, tools/sotm_tune.py): Pedro's velocity is 0 ms behind the pose.
    public static double VELOCITY_LATENCY_SEC = 0.0;
    // TODO(11): Only if the aim twitches while driving at a steady speed: raise ACCEL_FILTER toward 0.9, or set this false.
    /** PREDICT uses the acceleration. Off: constant velocity, and VELOCITY_LATENCY_SEC does nothing. */
    public static boolean USE_ACCEL = true;
    /** Smoothing for the acceleration: 0 = none, closer to 1 = smoother but slower to see a brake. */
    public static double ACCEL_FILTER = 0.8;
    // TODO(11): Only if hard brakes still land behind the cell after VELOCITY_LATENCY_SEC: raise it toward DriveModel.TRACTION_ACCEL.
    /** Biggest believable acceleration, in/s². A bigger change from one loop to the next is cut down to this. */
    public static double MAX_ACCEL = 560;
    // TODO(11): Only if PREDICT's turret aim lags when the robot starts or stops spinning hard: raise it. If the aim twitches while turning steadily, lower it.
    /** The same for turning, rad/s². */
    public static double MAX_ANGULAR_ACCEL = 20;
    public static int LEAD_ITERATIONS = 3;

    // TODO(11): The quick fix for every moving shot at once. Drive past the HIVE at a steady speed and fire: balls land ahead of the cell (the way the robot drives) = raise it, behind = lower it. Once it is right, tools/sotm_tune.py gives the SHOT_FLIGHT_TIME rows and this goes back to 1.
    /** Every flight time is multiplied by this before LEAD uses it. 1 = the table as it is. */
    public static double FLIGHT_TIME_SCALE = 1.0;

    // TODO(11): Main TeleOp, robot standing still: watch the "Move shot velocity" line's measured numbers. Set STILL_SPEED and STILL_TURN_DEG_PER_SEC just above what a standing robot reads.
    /** Slower than this, in/s, the robot counts as standing: no lead from its (noisy) velocity. */
    // Dec 10 2026 logs: a standing robot read 0.7 to 0.9 in/s, at most 1.5.
    public static double STILL_SPEED = 2.5;
    /** Turning slower than this, deg/s, the robot counts as not turning. */
    // Dec 10 2026 logs: a standing robot's turn rate read up to 40 deg/s for one loop, 10 to 16 deg/s typical; smoothed (TURN_RATE_FILTER) it stays under this.
    public static double STILL_TURN_DEG_PER_SEC = 15;
    /** Smoothing for the turn rate PREDICT uses (Pedro's jumps from loop to loop): 0 = none, closer to 1 = smoother but later. */
    public static double TURN_RATE_FILTER = 0.5;

    // TODO(11): Set false only to see what the gate was holding back: every moving shot then fires, good or not.
    /** Hold fire while the robot's motion would make the shot miss (layer 4 in the class comment). */
    public static boolean MOTION_GATE = true;
    // TODO(11): Lower toward 0.05 once SHOT_FLIGHT_TIME is tuned from marked shots (tools/sotm_tune.py), so faster passes may fire.
    /** How wrong the flight times may be, as a fraction (0.15 = 15 %). They come from a model, not from video. */
    public static double FLIGHT_TIME_ERROR = 0.15;
    // TODO(11): Lower toward 0.015 once TURRET_LATENCY_SEC and RELEASE_LATENCY_SEC are tuned, so shots fire through harder turns and brakes.
    /** How wrong the latencies above may be, seconds. */
    public static double TIMING_ERROR_SEC = 0.03;
    // TODO(11): Main TeleOp, "Move shot" line: raise it if good-looking moving shots are held back, lower it if moving shots that fire miss sideways.
    /**
     * Inches of expected miss across the opening that still fires. The opening is 10 in. to each
     * side and the ball's centre has 8.6 of them; the turret's own tolerance uses about 2.6 at 50 in.
     */
    public static double MAX_MOTION_MISS_IN = 4;
    // TODO(11): Shooter log: how long the wheel takes to close most of a 100 RPM change of target. Lower it if shots driving straight at the HIVE are held back for no reason.
    /** How far behind a moving RPM target the wheel runs, seconds. */
    public static double WHEEL_LAG_SEC = 0.15;
    // TODO(11): Shooter Test at one spot: trim the RPM down, then up, until shots stop scoring. Set this to about half the smaller of the two.
    /**
     * How many RPM the wheel may be behind that moving target and the ball still scores. Fire is
     * held while the RPM the shot needs changes by more than this in WHEEL_LAG_SEC. Not measured:
     * the flight model behind SHOT_RPM says a row scores 225 to 350 RPM either side of its number.
     */
    public static double WHEEL_BEHIND_RPM = 150;

    /** Once held, the miss must come down to this share of the limit before it fires again, so the rail doesn't chatter. */
    private static final double RELEASE_FRACTION = 0.8;

    /** Why the last shot solve was not steady, for telemetry. */
    public enum Hold { NONE, MOVING, WHEEL }

    private final MotionPredictor motion = new MotionPredictor();
    private final ElapsedTime clock = new ElapsedTime();
    /** The sticks' predictor for this solve, or null (auto, or DrivePredictor off). */
    private DrivePredictor sticks = null;
    /** The smoothed turn rate, rad/s. */
    private double turnRate = 0;
    private boolean haveTurnRate = false;
    /** This solve the robot stands (its speed counts as 0) and doesn't turn (its turn rate counts as 0): see steadied(). */
    private boolean standing = false;
    private boolean notTurning = false;
    /** When the last shot was solved, to notice a gap (a pass, auto's preset, a NaN pose). */
    private double lastSolveSec = Double.NaN;
    /** A longer gap than this, seconds, and the turn rate and the hold start again. */
    private static final double MAX_SOLVE_GAP_SEC = 0.25;
    /** The velocity LEAD used in the last shot solve, for telemetry. */
    private Velocity lastLaunchVelocity = new Velocity(0, 0, 0);
    private double lastFlightTime = 0;
    private double lastMissIn = 0;
    private double lastRpmChange = 0;
    private Hold hold = Hold.NONE;

    /** One moment's shot: where the robot is then, how it moves, and the virtual goal from there. */
    private static class Aim {
        Pose from;
        Velocity velocity;
        /** The real goal: the cell, shifted across its opening (ShotTables.shiftedAim). */
        Pose goal;
        /** The virtual goal: what the turret points at and the RPM is picked for. The real goal with LEAD off. */
        double aimX, aimY;
        double distance;
        double flightTime;
        double turretDeg;
    }

    /** A shot from a robot nobody is driving (auto, the tests): PREDICT works from the measured acceleration. */
    public ShotSolution solveShot(Pose robot, Velocity velocity, Pose target) {
        return solve(robot, velocity, target, null, clock.seconds());
    }

    /**
     * TeleOp's shot: sticks is the DrivePredictor that saw this loop's stick powers, so PREDICT
     * knows what the driver just asked for. Null is the same as solveShot(robot, velocity, target).
     */
    public ShotSolution solveShot(Pose robot, Velocity velocity, Pose target, DrivePredictor sticks) {
        return solve(robot, velocity, target, sticks, clock.seconds());
    }

    /**
     * The shot from a pose, standing still there: layer 1 alone. For a pose the robot is not at
     * (auto's preset for the next shot stop), so the motion estimates are left alone.
     */
    public ShotSolution solveStill(Pose from, Pose target) {
        Pose goal = ShotTables.shiftedAim(from.x(), from.y(), target);
        double distance = Math.hypot(goal.x() - from.x(), goal.y() - from.y());
        return new ShotSolution(
                turretAngle(from, goal.x(), goal.y()),
                distance,
                distance,
                ShotTables.shotRpm(distance),
                LookupTable.at(ShotTables.SHOT_FEED_POWER, distance),
                inShotRange(distance));
    }

    /** nowSeconds is the time, for the acceleration estimate. Not private, so the tests can pass their own. */
    ShotSolution solve(Pose robot, Velocity velocity, Pose target, double nowSeconds) {
        return solve(robot, velocity, target, null, nowSeconds);
    }

    ShotSolution solve(Pose robot, Velocity measured, Pose target, DrivePredictor sticks, double nowSeconds) {
        // Also with PREDICT off, so the estimate is ready the moment PREDICT is turned on.
        motion.update(measured, nowSeconds);
        // After a gap the smoothed turn rate and the hold are from another moment: start again.
        if (!(nowSeconds - lastSolveSec <= MAX_SOLVE_GAP_SEC)) {
            haveTurnRate = false;
            hold = Hold.NONE;
        }
        lastSolveSec = nowSeconds;
        this.sticks = sticks != null && DrivePredictor.ENABLED ? sticks : null;
        Velocity velocity = steadied(measured);

        // The ball leaves at one moment and the turret's command lands at another. Each is
        // solved whole. Without PREDICT both are the robot right now.
        Aim release = aimAt(robot, velocity, target, PREDICT ? RELEASE_LATENCY_SEC : 0);
        Aim turret = aimAt(robot, velocity, target, PREDICT ? TURRET_LATENCY_SEC : 0);
        lastLaunchVelocity = release.velocity;
        lastFlightTime = release.flightTime;

        // RPM, feed power and range all go by the distance to the virtual goal.
        double rpm = ShotTables.shotRpm(release.distance);
        // The real distance to the (shifted) goal, so telemetry can show it next to the led one.
        double targetDistance = Math.hypot(release.goal.x() - release.from.x(), release.goal.y() - release.from.y());

        lastMissIn = motionMiss(release, turret, robot, velocity, target);
        lastRpmChange = rpmChange(release, robot, velocity, target);
        hold = holdFor(lastMissIn, lastRpmChange);

        return new ShotSolution(
                turret.turretDeg,
                release.distance,
                targetDistance,
                rpm,
                LookupTable.at(ShotTables.SHOT_FEED_POWER, release.distance),
                inShotRange(release.distance),
                lastMissIn,
                hold == Hold.NONE);
    }

    /**
     * The velocity the layers work with: Pedro's, with the turn rate smoothed, and all of it 0
     * for a robot that stands still. A standing robot's readings still jump around (the turn rate
     * by 15 deg/s and more), and at TURRET_LATENCY_SEC that would twitch the turret a degree or two.
     */
    private Velocity steadied(Velocity measured) {
        // A NaN or an infinite reading (Robot doesn't solve on one) must not get into the smoothed turn rate.
        if (!Double.isFinite(measured.vx) || !Double.isFinite(measured.vy) || !Double.isFinite(measured.omega)) return measured;
        turnRate = haveTurnRate ? PIDF.smooth(turnRate, measured.omega, TURN_RATE_FILTER) : measured.omega;
        if (!Double.isFinite(turnRate)) turnRate = measured.omega;
        haveTurnRate = true;

        standing = Math.hypot(measured.vx, measured.vy) < STILL_SPEED;
        notTurning = Math.abs(Math.toDegrees(turnRate)) < STILL_TURN_DEG_PER_SEC;
        return new Velocity(
                standing ? 0 : measured.vx,
                standing ? 0 : measured.vy,
                notTurning ? 0 : turnRate);
    }

    /** The shot solved whole for the moment `seconds` from now. */
    private Aim aimAt(Pose robot, Velocity velocity, Pose target, double seconds) {
        Aim aim = new Aim();
        if (seconds > 0 && sticks != null) {
            MotionPredictor.Prediction then = sticks.predict(robot, velocity, seconds);
            aim.from = then.pose;
            aim.velocity = then.velocity;
        } else if (seconds > 0) {
            // No sticks: the measured acceleration. But not on a part that counts as 0: there the
            // estimate is noise, or the tail of a brake that would carry a stopped robot backward.
            MotionPredictor.Prediction then = motion.predict(robot, velocity, seconds);
            aim.from = new Pose(
                    standing ? robot.x() : then.pose.x(),
                    standing ? robot.y() : then.pose.y(),
                    notTurning ? robot.heading() : then.pose.heading());
            aim.velocity = new Velocity(
                    standing ? 0 : then.velocity.vx,
                    standing ? 0 : then.velocity.vy,
                    notTurning ? 0 : then.velocity.omega);
        } else {
            aim.from = robot;
            aim.velocity = velocity;
        }

        // From the side, aim toward the HIVE wall that faces the robot (ShotTables.AIM_SHIFT_IN).
        // LEAD then moves that point back by how far the ball drifts in flight: the virtual goal.
        aim.goal = ShotTables.shiftedAim(aim.from.x(), aim.from.y(), target);
        aim.aimX = aim.goal.x();
        aim.aimY = aim.goal.y();
        aim.flightTime = flightTime(Math.hypot(aim.aimX - aim.from.x(), aim.aimY - aim.from.y()));
        if (LEAD) {
            for (int i = 0; i < LEAD_ITERATIONS; i++) {
                double distance = Math.hypot(aim.aimX - aim.from.x(), aim.aimY - aim.from.y());
                aim.flightTime = flightTime(distance);
                aim.aimX = aim.goal.x() - aim.velocity.vx * aim.flightTime;
                aim.aimY = aim.goal.y() - aim.velocity.vy * aim.flightTime;
            }
        }
        aim.distance = Math.hypot(aim.aimX - aim.from.x(), aim.aimY - aim.from.y());
        aim.turretDeg = turretAngle(aim.from, aim.aimX, aim.aimY);
        return aim;
    }

    private static double flightTime(double distance) {
        return LookupTable.at(ShotTables.SHOT_FLIGHT_TIME, distance) * FLIGHT_TIME_SCALE;
    }

    /** Inches the shot may miss by across the opening because the robot moves (layer 4). 0 standing still. */
    private double motionMiss(Aim release, Aim turret, Pose robot, Velocity velocity, Pose target) {
        // The lead only matters across the shot line: along it, a wrong lead lands short or long, not wide.
        double toGoalX = release.goal.x() - release.from.x();
        double toGoalY = release.goal.y() - release.from.y();
        double toGoal = Math.hypot(toGoalX, toGoalY);
        double speedAcross = toGoal < 1e-9 ? 0
                : Math.abs(release.velocity.vx * toGoalY - release.velocity.vy * toGoalX) / toGoal;
        double leadMiss = speedAcross * release.flightTime * (LEAD ? Math.abs(FLIGHT_TIME_ERROR) : 1);

        // The same shot a moment later: how far the turret has to move by then is how far a
        // timing mistake of that size throws the ball.
        double later = (PREDICT ? TURRET_LATENCY_SEC : 0) + Math.abs(TIMING_ERROR_SEC);
        double turnDeg = Angles.wrapDegrees(aimAt(robot, velocity, target, later).turretDeg - turret.turretDeg);
        double timingMiss = Math.abs(Math.toRadians(turnDeg)) * turret.distance;

        double miss = leadMiss + timingMiss;
        return Double.isNaN(miss) ? 0 : miss;
    }

    /** How much the RPM the shot needs changes in the time the wheel runs behind (WHEEL_LAG_SEC). */
    private double rpmChange(Aim release, Pose robot, Velocity velocity, Pose target) {
        double later = (PREDICT ? RELEASE_LATENCY_SEC : 0) + Math.abs(WHEEL_LAG_SEC);
        double change = ShotTables.shotRpm(aimAt(robot, velocity, target, later).distance) - ShotTables.shotRpm(release.distance);
        return Double.isNaN(change) ? 0 : change;
    }

    /** Whether to hold fire. Once holding, it lets go a little under the limit (RELEASE_FRACTION). */
    private Hold holdFor(double missIn, double rpmChange) {
        if (!MOTION_GATE) return Hold.NONE;
        double ease = hold == Hold.NONE ? 1 : RELEASE_FRACTION;
        if (missIn > Math.abs(MAX_MOTION_MISS_IN) * ease) return Hold.MOVING;
        if (Math.abs(rpmChange) > Math.abs(WHEEL_BEHIND_RPM) * ease) return Hold.WHEEL;
        return Hold.NONE;
    }

    /** The velocity LEAD used in the last shot solve (the predicted one with PREDICT on), for the move shot log. */
    public Velocity lastLaunchVelocity() {
        return lastLaunchVelocity;
    }

    /** Why the last shot solve was not steady (ShotSolution.steady), or NONE. */
    public Hold hold() {
        return hold;
    }

    /** A few words for the drivers on why the last shot solve holds fire, or null when it doesn't. */
    public String holdReason() {
        if (hold == Hold.MOVING) {
            return String.format("moving too hard to score (miss %.0f in, limit %.0f)", lastMissIn, MAX_MOTION_MISS_IN);
        }
        if (hold == Hold.WHEEL) {
            return String.format("distance changing too fast for the wheel (%.0f RPM)", lastRpmChange);
        }
        return null;
    }

    /**
     * Shoot-on-the-move numbers from the last shot solve. The lead velocity next to the measured
     * one is for tuning the latencies (GNCE Ditto showed the same): braking hard to a stop, the
     * used one should drop to about 0 while the measured one still lags behind.
     */
    public void addTelemetry(Telemetry telemetry, Velocity measured) {
        telemetry.addData("Move shot aim", "%s, lead %.1f in (flight %.2f s), miss %.1f of %.1f in%s",
                sticks != null ? "from the sticks" : "from the acceleration",
                Math.hypot(lastLaunchVelocity.vx, lastLaunchVelocity.vy) * lastFlightTime,
                lastFlightTime, lastMissIn, MAX_MOTION_MISS_IN,
                hold == Hold.NONE ? "" : ", HOLDING FIRE: " + holdReason());
        telemetry.addData("Move shot velocity", "lead %.0f, %.0f in/s (measured %.0f, %.0f, turning %.0f deg/s), accel %.0f, %.0f in/s^2",
                lastLaunchVelocity.vx, lastLaunchVelocity.vy, measured.vx, measured.vy,
                Math.toDegrees(measured.omega), motion.ax(), motion.ay());
    }

    /**
     * Lob to the pass target. Only valid inside the table's distance range:
     * a pass from too far away would need enough speed to clear the wall,
     * and a ball sent out of the field is a MAJOR FOUL (G405).
     */
    public ShotSolution solvePass(Pose robot, Pose target) {
        double distance = Math.hypot(target.x() - robot.x(), target.y() - robot.y());
        return new ShotSolution(
                turretAngle(robot, target.x(), target.y()),
                distance,
                distance, // no lead on a pass, so both distances are the same
                LookupTable.at(ShotTables.PASS_RPM, distance),
                LookupTable.at(ShotTables.PASS_FEED_POWER, distance),
                inRange(ShotTables.PASS_RPM, distance));
    }

    private static double turretAngle(Pose robot, double aimX, double aimY) {
        double fieldAngle = Math.atan2(aimY - robot.y(), aimX - robot.x());
        return Angles.wrapDegrees(Math.toDegrees(fieldAngle - robot.heading()));
    }

    private static boolean inShotRange(double distance) {
        return distance >= ShotTables.SHOT_MIN_DISTANCE && distance <= ShotTables.SHOT_MAX_DISTANCE;
    }

    private static boolean inRange(double[][] table, double distance) {
        return distance >= LookupTable.minX(table) && distance <= LookupTable.maxX(table);
    }
}
