package org.firstinspires.ftc.teamcode.agateflow;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.ivy.groups.Groups;
import com.pedropathing.ivy.pedro.PedroCommands;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.field.FieldZones;
import org.firstinspires.ftc.teamcode.robot.RobotState;

import java.util.Arrays;
import java.util.HashSet;
import java.util.List;
import java.util.Set;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

/**
 * Makes sure auto ends parked. It keeps an up-to-date estimate (in the
 * background, every REFRESH_MS) of how long parking takes from wherever the
 * robot is right now. When the time left gets down to that estimate plus
 * MARGIN_SECONDS (but never later than MIN_PARK_LEAD_SECONDS before the end),
 * it stops whatever is running and drives the park route.
 * If the park drive ends without getting there (no plan, out of time,
 * interrupted, or blocked from starting), it starts it again while there is
 * time left.
 *
 * "Stops whatever is running": the park command requires the drive and every
 * subsystem passed in, at a high priority, so Ivy interrupts every command
 * using any of them (their end() runs, so shoot buttons and the like are let
 * go). Pass every subsystem your auto commands require.
 *
 * The estimates share AgateFlow's one planning thread with the drives, so none
 * is asked for while a drive's own plan is being made: that one goes first.
 *
 * For this robot, make it with RobotCommands.parkGuard, which passes every
 * subsystem and keeps the flower intake up while parking:
 * <pre>
 * ElapsedTime matchTime = new ElapsedTime();   // reset when auto starts
 * ParkGuard park = commands.parkGuard(agateFlow, PARK_ROUTE, () -> 30 - matchTime.seconds());
 * while (opModeIsActive()) {
 *     park.update();         // before Scheduler.execute(), so parking starts this loop
 *     Scheduler.execute();
 *     robot.update();
 * }
 * </pre>
 * Every Zenith auto with a park pose runs one (TeamZenithRobot).
 */
@Configurable
public final class ParkGuard {
    // TODO(15): Run an auto that runs long and check it ends parked with a little time to spare. Raise if it's late, lower if it parks too early.
    /** Start parking this much earlier than the estimate says it's needed, seconds. */
    public static double MARGIN_SECONDS = 2.0;
    // TODO(15): Run an auto that runs long from far away and check it parks in time. Raise if it's late even with a good estimate, lower if parking cuts off scoring it had time for.
    /** Park no later than this many seconds before the end, whatever the estimate says. */
    public static double MIN_PARK_LEAD_SECONDS = 4;
    // TODO(15): Run an auto that replans a lot. Raise this if replans come back late (they share the planning thread with park estimates), lower it if parking starts much earlier than needed.
    /** How often the park estimate is redone from the robot's current pose, ms. */
    public static double REFRESH_MS = 250;
    // TODO(15): Block the park route with a vision zone in a test auto and check the robot still parks in time once it is clear.
    /** Used only if no park estimate has worked yet (say the park route is blocked): park this many seconds before the end. */
    public static double FALLBACK_SECONDS = 5;
    /** Priority of the park command, above anything else the auto schedules. */
    public static int PRIORITY = 1000;
    /**
     * Park with QuickPath: one Bezier from wherever the robot is, checked against the
     * walls and zones, timed on the spot every loop, and always driven (the closest
     * one if none clears). False: plan and drive the park route with AgateFlow, which
     * can refuse a park it can't prove safe.
     */
    public static boolean QUICK_PARK = true;
    /** Make quick estimates on the loop's own thread instead of AgateFlow's (the headless sim, which allows no other threads). */
    public static boolean QUICK_SAME_THREAD = false;
    // TODO(15): Watch a quick park: raise if a park that ran out of time stopped short, lower if a stuck one waits too long.
    /** A quick park gives up this many times its estimate, plus a second, then tries again from where it is. */
    public static double QUICK_TIMEOUT_SCALE = 1.5;
    /** Within this of the park spot (inches) counts as parked. */
    public static double PARKED_INCHES = 2;

    /** With two park spots: the other must be this much closer than the one in use before the guard switches, inches. */
    public static double SWITCH_MARGIN_IN = 10;

    public enum State { WATCHING, PARKING }

    private final AgateFlowCommands agateFlow;
    private final Route parkRoute;
    /** A second park spot (alsoParkAt), and the one in use: the nearer of the two until parking starts. */
    private Route alternate;
    private Route chosen;
    private final DoubleSupplier secondsLeft;
    private final Object[] stopAlso;
    private Command alongside;
    private BooleanSupplier flowerIntakeDown = () -> false;

    private State state = State.WATCHING;
    /** Newest estimate asked for, and the newest one that came back with a plan. */
    private Estimate asked, latest;
    private DriveRoute drive;
    private Command parking;
    /** QUICK_PARK: walls and field zones, the latest quick estimate and when it was made, and the curve being driven. */
    private final FieldMap quickMap = new FieldMap();
    private QuickPath.Result quick, driving;
    /** The park route the newest quick estimate was asked for. */
    private Route quickFor;
    private long quickNanos;
    /** A quick estimate being made on AgateFlow's planning thread, so the loop never waits for one. */
    private java.util.concurrent.Future<QuickPath.Result> quickPending;

    /**
     * @param secondsLeft seconds left in auto, like {@code () -> 30 - matchTime.seconds()}
     * @param stopAlso    every subsystem the auto's commands require (the drive is added on its own)
     */
    public ParkGuard(AgateFlowCommands agateFlow, Route parkRoute, DoubleSupplier secondsLeft, Object... stopAlso) {
        this.agateFlow = agateFlow;
        this.parkRoute = parkRoute;
        this.chosen = parkRoute;
        this.secondsLeft = secondsLeft;
        this.stopAlso = stopAlso;
    }

    /**
     * A second park spot. Until parking starts, the guard watches the nearer of the two spots
     * (the side the robot is on), switching only when the other is more than SWITCH_MARGIN_IN
     * closer, and once parking starts it keeps that one.
     */
    public ParkGuard alsoParkAt(Route other) {
        this.alternate = other;
        return this;
    }

    /** A command to run alongside the park drive. It is ended when the drive ends (so it may run forever, like holding a mechanism in place). */
    public ParkGuard whileParking(Command command) {
        alongside = command;
        return this;
    }

    /**
     * Where to read whether the flower intake is down (like robot.flowerIntake::isDown).
     * Parking from a FLOWER with it down, the park drive first backs out with the
     * intake still reaching ahead while it comes up, like after a
     * Route.flowerIntakeDown stop. Without this it plans with the intake up.
     */
    public ParkGuard flowerIntakeDown(BooleanSupplier isDown) {
        flowerIntakeDown = isDown;
        return this;
    }

    public State state() {
        return state;
    }

    /** Seconds parking takes from here (calibrated, without the margin), or NaN before the first estimate. */
    public double parkSeconds() {
        if (QUICK_PARK) return quick == null ? Double.NaN : quick.seconds;
        return latest == null ? Double.NaN : latest.seconds();
    }

    /** The quick park's curve being driven, or the latest estimate's. Null before the first. For telemetry and tests. */
    public QuickPath.Result quickPath() {
        return driving != null ? driving : quick;
    }

    /** The park drive, null before parking starts. For the tests. */
    DriveRoute parkDrive() {
        return drive;
    }

    /** Call every loop, before Scheduler.execute(). */
    public void update() {
        chooseSpot();
        if (QUICK_PARK) {
            updateQuick();
            return;
        }
        if (state == State.PARKING) {
            // The park drive ended without getting there (no plan, out of time, interrupted), or was never
            // let start (Ivy drops a command blocked by a higher priority one): try again while there's time.
            boolean gaveUp = !Scheduler.isScheduled(parking) && drive.status() != DriveRoute.Status.ARRIVED;
            if (gaveUp && secondsLeft.getAsDouble() > 0.5) startParking(null);
            return;
        }

        if (asked != null && asked.ready()) {
            if (asked.plan() != null && asked.plan().ok()) latest = asked;
            if (asked.age() * 1000 >= REFRESH_MS) asked = null;
        }
        // A drive's own plan goes first on the planning thread: estimate again once it is made.
        if (asked == null && !agateFlow.drivePlanPending()) asked = agateFlow.estimate(parkRouteNow());

        if (secondsLeft.getAsDouble() <= needed()) startParking(fresh(latest));
    }

    /** Seconds before the end that parking must start: the estimate's need, but never less than MIN_PARK_LEAD_SECONDS. */
    private double needed() {
        return Math.max(estimateNeeds(), MIN_PARK_LEAD_SECONDS);
    }

    /**
     * Estimated park time, plus the margin and the time a fresh plan takes if the
     * robot has moved. If the newer estimates keep failing (moving fast right next to
     * something, say), the last good one gets older, and counts as that much slower.
     */
    private double estimateNeeds() {
        if (latest == null) return FALLBACK_SECONDS;
        Plan plan = latest.plan();
        if (atParkSpot(plan)) return Double.NEGATIVE_INFINITY;
        double stale = Math.max(0, latest.age() - REFRESH_MS / 1000);
        return latest.seconds() + plan.planMillis / 1000 + MARGIN_SECONDS + stale;
    }

    /** The estimate, if the robot is still where it was made (so the drive can start with it at once). */
    private static Estimate fresh(Estimate estimate) {
        return estimate != null && estimate.age() * 1000 < REFRESH_MS * 2 ? estimate : null;
    }

    private boolean atParkSpot(Plan plan) {
        Pose end = plan.legs.get(plan.legs.size() - 1).end;
        Pose pose = agateFlow.follower.pose();
        return Geometry.length(pose.x() - end.x(), pose.y() - end.y()) < 2;
    }

    /** The park route, starting with the flower intake as it is right now. */
    private Route parkRouteNow() {
        return chosen.startingFlowerDown(flowerIntakeDown.getAsBoolean());
    }

    private void startParking(Estimate estimate) {
        Route route = parkRouteNow();
        // An estimate made with the flower intake the other way planned the start wrong: plan again.
        boolean fits = estimate != null && estimate.route.startFlowerDown == route.startFlowerDown;
        drive = fits ? agateFlow.driveTo(estimate) : agateFlow.driveTo(route);
        CommandBuilder command = alongside == null ? drive : Groups.deadline(drive, alongside);
        Set<Object> everything = new HashSet<>(Arrays.asList(stopAlso));
        everything.add(agateFlow.drive);
        if (alongside != null) everything.addAll(alongside.requirements());
        command.requiring(everything);
        command.setPriority(PRIORITY);
        parking = command;
        Scheduler.schedule(parking);
        state = State.PARKING;
    }

    /** Parking has started (the park drive is running, or over): the auto should go quiet. */
    public boolean isParking() {
        return state == State.PARKING;
    }

    /** Parking has started, the park drive is over, and the robot is at the park spot. */
    public boolean done() {
        if (state != State.PARKING || Scheduler.isScheduled(parking)) return false;
        if (!QUICK_PARK) return drive != null && drive.status() == DriveRoute.Status.ARRIVED;
        Pose spot = parkSpot();
        return spot != null && parked(spot);
    }

    // ---- QUICK_PARK ----

    /** The park spot on the field (the park route's last waypoint, for this alliance), or null. */
    private Pose parkSpot() {
        return spotOf(chosen);
    }

    /** Switches to the nearer park spot while still watching (not once parking has started). */
    private void chooseSpot() {
        if (alternate == null || state == State.PARKING) return;
        Pose here = agateFlow.follower.pose();
        Route other = chosen == parkRoute ? alternate : parkRoute;
        double toChosen = distanceTo(spotOf(chosen), here), toOther = distanceTo(spotOf(other), here);
        if (Double.isNaN(toChosen) || Double.isNaN(toOther) || toOther > toChosen - SWITCH_MARGIN_IN) return;
        chosen = other;
        // An estimate for the other spot is of no use now.
        quick = null;
        quickNanos = 0;
        asked = null;
        latest = null;
    }

    private static double distanceTo(Pose spot, Pose here) {
        return spot == null ? Double.NaN : Geometry.length(here.x() - spot.x(), here.y() - spot.y());
    }

    /** The park route in use (for the tests and telemetry). */
    Route chosenRoute() {
        return chosen;
    }

    private Pose spotOf(Route route) {
        List<Waypoint> waypoints = route.waypoints();
        if (waypoints.isEmpty() || RobotState.alliance == null) return null;
        Waypoint.Resolved spot = waypoints.get(waypoints.size() - 1).resolve(RobotState.alliance);
        if (spot == null) return null;
        Pose here = agateFlow.follower.pose();
        return new Pose(spot.x, spot.y, Double.isNaN(spot.heading) ? here.heading() : spot.heading);
    }

    /**
     * A quick path from where the robot is now, made on AgateFlow's planning thread (null if
     * the pose is NaN). Read the pose and velocity here, on the main thread.
     */
    private java.util.concurrent.Future<QuickPath.Result> quickLater(final Pose spot) {
        Follower follower = agateFlow.follower;
        final Pose here = follower.pose();
        quickFor = chosen;
        if (Double.isNaN(here.x()) || Double.isNaN(here.y()) || Double.isNaN(here.heading())) return null;
        final double vx = follower.velocity().vx, vy = follower.velocity().vy;
        if (quickNanos == 0) quickMap.setZones("field", FieldZones.zones());
        final List<Zone> zones = quickMap.snapshot().zones;
        java.util.concurrent.Callable<QuickPath.Result> job = () -> QuickPath.plan(here, vx, vy, spot, zones);
        if (!QUICK_SAME_THREAD) return AgateFlowCommands.WORKER.submit(job);
        java.util.concurrent.FutureTask<QuickPath.Result> now = new java.util.concurrent.FutureTask<>(job);
        now.run();
        return now;
    }

    /** The newest estimate if it was made from about here (within an inch), so the drive can use its curve. */
    private QuickPath.Result freshQuick() {
        if (quick == null || (System.nanoTime() - quickNanos) / 1e6 > 2 * REFRESH_MS) return null;
        Pose here = agateFlow.follower.pose();
        return Geometry.length(here.x() - quick.start.x(), here.y() - quick.start.y()) < 1 ? quick : null;
    }

    private void updateQuick() {
        Pose spot = parkSpot();
        if (spot == null) return;
        long now = System.nanoTime();
        if (quickPending != null && quickPending.isDone()) {
            try {
                QuickPath.Result got = quickPending.get();
                if (got != null && quickFor == chosen) quick = got;
            } catch (Exception e) {
                // A failed estimate: keep the last one and ask again.
            }
            quickPending = null;
        }
        if (state == State.PARKING) {
            // The park drive ended (got there, timed out, interrupted, or never let start): drive again if not parked.
            if (!Scheduler.isScheduled(parking) && !parked(spot) && secondsLeft.getAsDouble() > 0.5) startQuickParking(spot);
            return;
        }
        // A new estimate every REFRESH_MS, on the planning thread. A drive's own plan goes first there.
        if (quickPending == null && (quickNanos == 0 || (now - quickNanos) / 1e6 >= REFRESH_MS) && !agateFlow.drivePlanPending()) {
            quickPending = quickLater(spot);
            quickNanos = now;
        }
        double needs = quick == null ? FALLBACK_SECONDS : parked(spot) ? Double.NEGATIVE_INFINITY : quick.seconds + MARGIN_SECONDS;
        if (secondsLeft.getAsDouble() <= Math.max(needs, MIN_PARK_LEAD_SECONDS)) startQuickParking(spot);
    }

    private boolean parked(Pose spot) {
        Pose here = agateFlow.follower.pose();
        return Geometry.length(here.x() - spot.x(), here.y() - spot.y()) < PARKED_INCHES;
    }

    /**
     * Drives the newest estimate's curve if it was made from about here; otherwise makes
     * one now, on this thread (once per park try: one slow loop beats waiting a loop).
     */
    private void startQuickParking(Pose spot) {
        state = State.PARKING;
        QuickPath.Result path = freshQuick();
        if (path == null) {
            Follower follower = agateFlow.follower;
            Pose here = follower.pose();
            if (Double.isNaN(here.x()) || Double.isNaN(here.y()) || Double.isNaN(here.heading())) return;
            if (quickNanos == 0) quickMap.setZones("field", FieldZones.zones());
            path = QuickPath.plan(here, follower.velocity().vx, follower.velocity().vy, spot, quickMap.snapshot().zones);
        }
        driving = path;
        final Follower follower = agateFlow.follower;
        Command go = path.path == null ? PedroCommands.hold(follower, spot) : PedroCommands.follow(follower, path.path);
        double timeoutMs = (path.seconds * QUICK_TIMEOUT_SCALE + 1) * 1000;
        CommandBuilder drive = go.raceWith(Commands.waitMs(timeoutMs)).setEnd(how -> {
            // However the drive ends, hold: on the park spot once there, else where it is (update() then drives again).
            follower.hold(parked(spot) ? spot : follower.pose());
        });
        CommandBuilder command = alongside == null ? drive : Groups.deadline(drive, alongside);
        Set<Object> everything = new HashSet<>(Arrays.asList(stopAlso));
        everything.add(agateFlow.drive);
        if (alongside != null) everything.addAll(alongside.requirements());
        command.requiring(everything);
        command.setPriority(PRIORITY);
        parking = command;
        Scheduler.schedule(parking);
    }

    /** One line for telemetry. */
    public String describe() {
        if (QUICK_PARK) {
            QuickPath.Result shown = quickPath();
            if (shown == null) return state == State.PARKING ? "Parking: no pose" : "Park: estimating";
            String note = shown.note.isEmpty() ? "" : " (" + shown.note + ")";
            if (state == State.PARKING) return String.format("Parking: %.1f s quick path%s", shown.seconds, note);
            return String.format("Park starts in %.1f s (takes %.1f s)%s", secondsLeft.getAsDouble()
                    - Math.max(shown.seconds + MARGIN_SECONDS, MIN_PARK_LEAD_SECONDS), shown.seconds, note);
        }
        if (state == State.PARKING) return "Parking: " + drive.describe();
        double left = secondsLeft.getAsDouble();
        return latest == null ? "Park: estimating"
                : String.format("Park starts in %.1f s (takes %.1f s)", left - needed(), parkSeconds());
    }
}
