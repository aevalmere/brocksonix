package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.robot.hardware.CachedServo;
import org.firstinspires.ftc.teamcode.robot.hardware.HardwareNames;
import org.firstinspires.ftc.teamcode.util.Angles;

/**
 * Turret on two positional servos (turret, turret2) that turn it together, the same
 * direction, so both always get the same position (plus TURRET2_OFFSET, to line them up).
 * A turret2 mounted the other way round gets the mirrored position (TURRET2_REVERSED).
 * It does not spin forever: it turns between minDeg() and maxDeg(), the angles where both
 * servos stay inside MIN_SERVO_POSITION..MAX_SERVO_POSITION (an Axon past 0.98 misbehaves)
 * and turret stays inside FREE_MIN_POSITION..FREE_MAX_POSITION (where the turret turns freely).
 * They are worked out from the numbers below every time, so a Panels edit moves them at once.
 * With the numbers below that is about -19.4 to +435.5 degrees, more than a full turn (since
 * Dec 12 2026 the front is near the low end of it, see CENTER_POSITION).
 *
 * Angles are in degrees, relative to the robot: 0 = shooter points out the robot's front,
 * counter-clockwise positive. The servo position is CENTER_POSITION at 0 degrees, and moves
 * 1 / DEG_PER_POSITION for every degree.
 *
 * The aim (target plus trim) is wrapped to -180..180. Every angle inside the limits that points
 * the same way (the aim plus or minus whole turns) is a candidate, and it picks the one nearest to
 * where it is now, so it never swings the long way round. With more than a turn of travel every
 * aim has a candidate. With less, an aim in the gap sends the turret to the nearest limit, and
 * canReach() is false: the robot has to turn.
 *
 * There is no sensor on the turret (the absolute encoder came off in Dec 2026), so angleDeg()
 * is an estimate: it follows the angle last sent to the servos at TURRET_DEG_PER_SEC, the way
 * the servos turn it. onTarget() uses the estimate, so a turret still on its way doesn't count
 * as aimed. Until the first command has had time to cross the whole travel, nothing is on
 * target, since where the turret sat at Start is unknown. A turret blocked or slower than
 * TURRET_DEG_PER_SEC still counts as aimed when the estimate gets there: nothing can tell.
 *
 * Call readSensors() at the start of each loop (it moves the estimate) and update() at the
 * end, like the shooter.
 */
@Configurable
public class Turret {
    // Measured in Turret Test, raw mode (Dec 11 2026, new shooter), turret's position for each angle:
    //   -180 deg (back) 0.09, -90 (right) 0.27, 0 (front) 0.47, 90 (left) 0.65, 180 (back) 0.83.
    // The steps aren't quite even (0.18, 0.20, 0.18, 0.18), so DEG_PER_POSITION is the best straight
    // line through the five, and CENTER_POSITION was 0.462 on that line (each point within 0.008,
    // about 4 degrees).
    // CENTER_POSITION was changed after that, to 0.43 and then 0.08 (both Dec 12 2026), with no
    // five-point measurement recorded. 0.08 is where the table above has the back: half a turn
    // round. So the front is now at the low end of the travel instead of the middle, and the travel
    // limits are 19 degrees right of the front and 75 degrees left of it, where the robot shoots,
    // instead of behind it. An aim that passes a limit swings the turret a full turn the other way
    // round (roomAroundFrontDeg()).
    // To measure again: note the position at each of the five, check they still step evenly, then
    // CENTER_POSITION = the 0 deg position and DEG_PER_POSITION = 90 / the step.
    // TODO(5): Turret Test, raw mode: measure the five positions again. The front moved from 0.462 to 0.08 on Dec 12 2026 (half a turn) and the five were not measured again. The front belongs near raw 0.5, the middle of the travel, so the limits are behind the robot: if it is not there, mesh the servo gears again with the shooter facing forward at raw 0.5.
    /** Servo position at 0 degrees (shooter out the front). */
    public static double CENTER_POSITION = 0.08;
    /** Turret degrees per 1.0 of servo position: 90 degrees for every 0.186 (about 483.9). */
    public static double DEG_PER_POSITION = 90 / 0.186;
    /** False: a higher position turns the turret counter-clockwise (seen from above), as measured. */
    public static boolean REVERSED = false;
    /** True mirrors turret2's position (1 - position): turret2 is mounted facing the other way. */
    public static boolean TURRET2_REVERSED = true;
    // Measured with TURRET2_REVERSED true: turret only (TURRET2_ON false), note the angle; then
    // turret2 only (TURRET1_ON false), move this until the angle matches. 0.02 since Dec 12 2026,
    // was 0.015. It is only right for the way the two servo gears are meshed now: find it again
    // every time the turret has been apart.
    // TODO(5): Turret Test, raw mode, fight check: holding still at raw 0.3, 0.5 and 0.7, "Hub power" must read about the same with both servos on as with one alone. More with both on means they push against each other: find TURRET2_OFFSET again there. If no single value works at all three, check TURRET2_REVERSED and that both ports have the same servo type ("Turret pulses").
    /** Added to turret2's position only (after TURRET2_REVERSED), in servo units, so the two servos agree on the same angle. */
    public static double TURRET2_OFFSET = 0.02;
    /**
     * The positions neither servo is ever sent past. Above 0.98 the servo misbehaves (both are the
     * same model). The turret's travel limits come from these (minDeg(), maxDeg()).
     */
    public static double MIN_SERVO_POSITION = 0;
    public static double MAX_SERVO_POSITION = 0.98;
    // TODO(5): Turret Test, raw mode, moving with the stick: if the turret gets tight or stops before an end of the safe range (a wire pulling, a hard stop), set these just inside the raw positions where it still turns freely. 0 and 1 mean no limit.
    /**
     * turret's own position (the raw position Turret Test shows) is never sent below
     * FREE_MIN_POSITION or above FREE_MAX_POSITION. They limit turret alone, one end of the travel
     * each. (MIN_SERVO_POSITION and MAX_SERVO_POSITION limit both servos, and with turret2 mirrored
     * that cuts both ends at once.) The turret then stays out of a tight spot, and an aim it can no
     * longer reach shows TURRET_LIMIT: the robot has to turn. They never widen the safe range.
     */
    public static double FREE_MIN_POSITION = 0;
    public static double FREE_MAX_POSITION = 1;
    /**
     * False cuts that servo's signal: it goes limp and the turret turns on the other one alone,
     * weaker and slower. Turret Test uses them to line the two servos up (TURRET2_OFFSET). They
     * work in TeleOp and auto too, so the robot can still play on one servo while the pair is
     * being fixed: every turret screen says so while one is off. Both true is normal.
     * A servo without a signal lets go only if it is set to release on signal loss (a setting in
     * the servo itself, made with the Axon programmer). Set to hold, it keeps pushing where it was.
     */
    public static boolean TURRET1_ON = true;
    public static boolean TURRET2_ON = true;
    // TODO(5): Turret Test, Square (step test, STEP_DEG 90): film it and time a 90° step. 90 / seconds = this. Lower it if "On target" shows before the turret really stops.
    /** How fast the servos turn the turret, degrees per second. The angle estimate moves at this speed. */
    public static double TURRET_DEG_PER_SEC = 300;

    // TODO(5): Largest aim error that still scores. Find it once the shooter works.
    public static double ON_TARGET_DEG = 3;

    private final CachedServo servo1;
    private final CachedServo servo2;
    // For cutting a servo's signal (TURRET1_ON, TURRET2_ON); null if the servo can't.
    private final PwmControl pwm1;
    private final PwmControl pwm2;
    // Each port's pulse range, {lowest, highest} in microseconds, read once. Null if the servo can't say.
    private final double[] pulseRange1;
    private final double[] pulseRange2;
    // Each servo's port on its hub (0 to 5, -1 if it can't say), and whether both are on one hub. Read once.
    private final int port1;
    private final int port2;
    private final boolean sameHub;

    private double targetDeg = 0;
    private double trimDeg = 0;
    /** The angle sent to the servos last update(), inside the limits. */
    private double commandDeg;
    /** The estimated angle (see the class comment), moved in readSensors(). NaN before the first write. */
    private double angleDeg = Double.NaN;
    /** The angle the servos were last sent to: commandDeg, or a raw test position's angle. */
    private double sentDeg = Double.NaN;
    /** Seconds left before the estimate can be trusted after Start (the first move's worst case). */
    private double settleLeftSec = 0;
    private final ElapsedTime sinceRead = new ElapsedTime();
    private boolean canReach = true;
    /** Main TeleOp's back-only arc as one window of angles inside the travel (see setArcLimit). NaN = no arc. */
    private double arcLoDeg = Double.NaN;
    private double arcHiDeg = Double.NaN;
    /** Test only: a raw servo position, or null to aim. */
    private Double testPosition = null;
    // Whether each servo's signal is cut right now (TURRET1_ON, TURRET2_ON).
    private boolean servo1Limp = false;
    private boolean servo2Limp = false;

    public Turret(HardwareMap hardwareMap) {
        Servo raw1 = hardwareMap.get(Servo.class, HardwareNames.TURRET_1);
        Servo raw2 = hardwareMap.get(Servo.class, HardwareNames.TURRET_2);
        servo1 = new CachedServo(raw1);
        servo2 = new CachedServo(raw2);
        pwm1 = raw1 instanceof PwmControl ? (PwmControl) raw1 : null;
        pwm2 = raw2 instanceof PwmControl ? (PwmControl) raw2 : null;
        pulseRange1 = pulseRange(pwm1);
        pulseRange2 = pulseRange(pwm2);
        port1 = portOf(raw1);
        port2 = portOf(raw2);
        sameHub = onTheSameHub(raw1, raw2);
        // Where the turret sits is unknown: the first move picks the way round from the middle.
        commandDeg = (minDeg() + maxDeg()) / 2;
    }

    public void setTargetDeg(double degrees) {
        targetDeg = degrees;
    }

    public void addTrim(double degrees) {
        trimDeg += degrees;
    }

    public void resetTrim() {
        trimDeg = 0;
    }

    /** Remote Tune: the trim set to exactly this, degrees, not added. */
    public void setTrim(double degrees) {
        trimDeg = degrees;
    }

    /**
     * Keeps the turret inside center +- half degrees, on ONE copy of that arc, so it never swings the
     * long way round through the other side. The back is at two servo positions a turn apart (0.1 and
     * about 0.84) and the servos only run from minDeg() to maxDeg(), so the arc is cut on one side at
     * either copy; this picks the copy that keeps the most of it. An aim outside it goes to the nearer
     * edge and canReach() is false, so the robot has to turn. NaN center or half 180 or more: no arc.
     * Set it every loop, so Panels edits apply live.
     */
    public void setArcLimit(double centerDeg, double halfDeg) {
        double[] window = arcWindow(centerDeg, halfDeg);
        arcLoDeg = window == null ? Double.NaN : window[0];
        arcHiDeg = window == null ? Double.NaN : window[1];
    }

    /**
     * A locked turret (Robot.turretLockDeg, the turretcooked TeleOp): the window is this one angle, so
     * the servos go to exactly its position and never to the same direction a whole turn away (the back
     * is at servo positions 0.1 and about 0.84). Set it every loop, like setArcLimit, which it replaces.
     */
    /** False cuts both servos' signal (a turret locked mechanically, Robot.turretLockPowered). Set every loop it applies. */
    public void setPowered(boolean powered) {
        this.powered = powered;
    }

    private boolean powered = true;

    public void setLockDeg(double degrees) {
        double inside = Double.isNaN(degrees) ? Double.NaN : Range.clip(degrees, minDeg(), maxDeg());
        arcLoDeg = inside;
        arcHiDeg = inside;
    }

    /** True while an arc limit narrows the servo travel. */
    public boolean arcLimited() {
        return !Double.isNaN(arcLoDeg);
    }

    /** The arc's low and high angle now (NaN, NaN with no arc). */
    public double arcLowDeg() {
        return arcLoDeg;
    }

    public double arcHighDeg() {
        return arcHiDeg;
    }

    /**
     * The part of center +- half that sits inside minDeg()..maxDeg(), on the whole turn (copy of the
     * arc) that has the most of it. null when there is no arc to make. Static, so the tests can check it.
     */
    static double[] arcWindow(double center, double half) {
        if (Double.isNaN(center) || Double.isNaN(half) || half >= 180 || half <= 0) return null;
        double[] best = null;
        for (int turn = -3; turn <= 3; turn++) {
            double low = Math.max(center - half + 360 * turn, minDeg());
            double high = Math.min(center + half + 360 * turn, maxDeg());
            if (high <= low) continue;
            if (best == null || high - low > best[1] - best[0] + 1e-9) best = new double[] {low, high};
        }
        return best;
    }

    /** The aim trim, degrees (driver 2's left stick, or Remote Tune). */
    public double trimDeg() {
        return trimDeg;
    }

    /** For setup only: send this servo position to both servos (turret2 through turret2Position). Pass null to go back to aiming. */
    public void setTestPosition(Double position) {
        testPosition = position;
    }

    /** The target plus trim, wrapped to -180..180: where the turret is trying to point. */
    public double aimDeg() {
        return Angles.wrapDegrees(targetDeg + trimDeg);
    }

    /** The angle sent to the servos, inside the limits. */
    public double commandDeg() {
        return commandDeg;
    }

    /** The estimated angle (see the class comment). NaN until the servos have been sent a position. */
    public double angleDeg() {
        return angleDeg;
    }

    /** Shortest way from the estimated angle to the aim. NaN before the first write. */
    public double errorDeg() {
        return Angles.wrapDegrees(aimDeg() - angleDeg);
    }

    /** False while the aim is past the limits (canReach()), the turret is still on its way, both servos are off, or the servos are not written (limitsProblem()). */
    public boolean onTarget() {
        return testPosition == null && canReach && (TURRET1_ON || TURRET2_ON) && limitsOk()
                && settleLeftSec <= 0 && Math.abs(errorDeg()) < ON_TARGET_DEG;
    }

    /** False when no angle inside minDeg()..maxDeg() points at the aim: the robot has to turn. */
    public boolean canReach() {
        return canReach;
    }

    /** The servo position for an angle, before turret2's offset, clipped so both servos stay safe. */
    public static double positionFor(double degrees) {
        double turn = degrees / Math.max(Math.abs(DEG_PER_POSITION), 1);
        return Range.clip(CENTER_POSITION + (REVERSED ? -turn : turn), minPosition(), maxPosition());
    }

    /** turret2's position for the position turret gets: mirrored if TURRET2_REVERSED, then TURRET2_OFFSET added, clipped to the safe range. */
    public static double turret2Position(double position) {
        double mirrored = TURRET2_REVERSED ? 1 - position : position;
        return Range.clip(mirrored + TURRET2_OFFSET, servoLow(), servoHigh());
    }

    /** MIN_SERVO_POSITION, kept inside 0..1. */
    private static double servoLow() {
        return Range.clip(MIN_SERVO_POSITION, 0, 1);
    }

    /** MAX_SERVO_POSITION, kept inside 0..1. */
    private static double servoHigh() {
        return Range.clip(MAX_SERVO_POSITION, 0, 1);
    }

    /** The lowest position turret may get: both servos inside the safe range, and not below FREE_MIN_POSITION. */
    public static double minPosition() {
        // A NaN (bad Panels value) means no extra limit.
        if (Double.isNaN(FREE_MIN_POSITION)) return safeMinPosition();
        return Range.clip(FREE_MIN_POSITION, safeMinPosition(), safeMaxPosition());
    }

    /** The highest position turret may get: both servos inside the safe range, and not above FREE_MAX_POSITION. */
    public static double maxPosition() {
        if (Double.isNaN(FREE_MAX_POSITION)) return safeMaxPosition();
        // Never below minPosition(): two limits the wrong way round hold the turret at one position.
        return Range.clip(FREE_MAX_POSITION, minPosition(), safeMaxPosition());
    }

    /** The lowest position turret may get with both servos inside the safe range. */
    static double safeMinPosition() {
        // turret2 gets (1 - p) + offset when reversed, p + offset when not.
        double fromTurret2 = TURRET2_REVERSED ? 1 + TURRET2_OFFSET - servoHigh() : servoLow() - TURRET2_OFFSET;
        return Math.max(servoLow(), fromTurret2);
    }

    /** The highest position turret may get with both servos inside the safe range. */
    static double safeMaxPosition() {
        double fromTurret2 = TURRET2_REVERSED ? 1 + TURRET2_OFFSET - servoLow() : servoHigh() - TURRET2_OFFSET;
        return Math.min(servoHigh(), fromTurret2);
    }

    /** False when no position is inside the safe range for both servos (see limitsProblem()), and for a NaN in one of the numbers. */
    private static boolean limitsOk() {
        return safeMinPosition() <= safeMaxPosition();
    }

    /**
     * Null when there is a position both servos may take, otherwise what is wrong, for telemetry.
     * turret2 is mirrored, so MIN_SERVO_POSITION above the middle (or MAX_SERVO_POSITION below it)
     * leaves no position inside the safe range for both. Each servo would then be held at its own
     * limit and the two would push against each other, so update() writes nothing while this is so.
     */
    public static String limitsProblem() {
        if (limitsOk()) return null;
        return String.format("MIN_SERVO_POSITION %.2f, MAX_SERVO_POSITION %.2f and TURRET2_OFFSET %.3f leave no position that both servos may take, "
                        + "so the servos get no new position. Put them back. To keep the turret out of one end of the travel use FREE_MIN_POSITION / FREE_MAX_POSITION.",
                MIN_SERVO_POSITION, MAX_SERVO_POSITION, TURRET2_OFFSET);
    }

    /** The turret's lowest angle: where one servo reaches the end of its safe range. */
    public static double minDeg() {
        return Math.min(angleFor(minPosition()), angleFor(maxPosition()));
    }

    /** The turret's highest angle: where one servo reaches the end of its safe range. */
    public static double maxDeg() {
        return Math.max(angleFor(minPosition()), angleFor(maxPosition()));
    }

    /**
     * How far the turret can turn either way from the front (0 degrees) before it reaches a travel
     * limit and has to swing the long way round, in degrees. Biggest with the front in the middle
     * of the travel. NaN if the front is outside the travel.
     */
    public static double roomAroundFrontDeg() {
        double low = minDeg();
        double high = maxDeg();
        // The front is 0 degrees and every whole turn from it. Of those, the one nearest the middle
        // of the travel has the most room: it is one of the two on either side of the middle.
        double below = 360 * Math.floor((low + high) / 2 / 360);
        double above = below + 360;
        double room = Math.max(Math.min(below - low, high - below), Math.min(above - low, high - above));
        return room >= 0 ? room : Double.NaN;
    }

    /**
     * How far the turret can turn from the front before it reaches a travel limit: {to the right
     * (clockwise), to the left}, in degrees. With more than a full turn of travel the front is
     * inside the travel twice, and each number is the room on the side where that limit is: past
     * it the turret has to swing a full turn the other way. Null if the front is outside the travel.
     */
    static double[] roomFromFrontDeg() {
        double low = minDeg();
        double high = maxDeg();
        // The front is 0 degrees and every whole turn from it.
        double lowestFront = 360 * Math.ceil(low / 360);
        double highestFront = 360 * Math.floor(high / 360);
        if (lowestFront > high || highestFront < low) return null;
        return new double[]{lowestFront - low, high - highestFront};
    }

    /**
     * The angle inside the limits that points at aim (wrapped to -180..180), the one nearest
     * to fromDeg if more than one does. NaN if none does. Static, so the tests can check it without hardware.
     */
    static double reachableAngle(double aim, double fromDeg) {
        return reachableAngle(aim, fromDeg, Double.NaN, Double.NaN);
    }

    /** Same, and only angles from arcLow to arcHigh (the arc limit's window; NaN: no arc). */
    static double reachableAngle(double aim, double fromDeg, double arcLow, double arcHigh) {
        boolean arc = !Double.isNaN(arcLow) && !Double.isNaN(arcHigh);
        double low = arc ? Math.max(minDeg(), arcLow) : minDeg();
        double high = arc ? Math.min(maxDeg(), arcHigh) : maxDeg();
        double best = Double.NaN;
        // Every whole number of turns that lands aim inside low..high.
        int firstTurn = (int) Math.ceil((low - aim) / 360 - 1e-9);
        int lastTurn = (int) Math.floor((high - aim) / 360 + 1e-9);
        for (int turns = firstTurn; turns <= lastTurn; turns++) {
            double candidate = aim + 360 * turns;
            if (Double.isNaN(best) || Math.abs(candidate - fromDeg) < Math.abs(best - fromDeg)) best = candidate;
        }
        return best;
    }

    /** The limit nearest to aim, the short way round. Static, so the tests can check it. */
    static double nearestLimit(double aim) {
        return nearestLimit(aim, Double.NaN, Double.NaN);
    }

    /** Same with an arc limit: the nearer end of its window (NaN window: the travel's ends). */
    static double nearestLimit(double aim, double arcLow, double arcHigh) {
        boolean arc = !Double.isNaN(arcLow) && !Double.isNaN(arcHigh);
        double low = arc ? Math.max(minDeg(), arcLow) : minDeg();
        double high = arc ? Math.min(maxDeg(), arcHigh) : maxDeg();
        double toLow = Math.abs(Angles.wrapDegrees(aim - low));
        double toHigh = Math.abs(Angles.wrapDegrees(aim - high));
        return toLow <= toHigh ? low : high;
    }

    /** The angle a servo position points the turret at: the inverse of positionFor() (before clipping). */
    public static double angleFor(double position) {
        double turn = (position - CENTER_POSITION) * Math.max(Math.abs(DEG_PER_POSITION), 1);
        return REVERSED ? -turn : turn;
    }

    /**
     * Moves the estimate from where it was toward where it was sent, at most speed x seconds.
     * Static, so the tests can check it without hardware.
     */
    static double estimateToward(double fromDeg, double sentDeg, double seconds, double degPerSec) {
        double step = Math.max(degPerSec, 0) * Math.max(seconds, 0);
        double gap = sentDeg - fromDeg;
        return Math.abs(gap) <= step ? sentDeg : fromDeg + Math.signum(gap) * step;
    }

    /** Moves the angle estimate for the time since the last call. Call it at the start of the loop, before anything uses angleDeg() or onTarget(). */
    public void readSensors() {
        // A stalled loop counts as at most 0.1 s, so one long pause can't jump the estimate.
        double seconds = Math.min(sinceRead.seconds(), 0.1);
        sinceRead.reset();
        if (Double.isNaN(angleDeg)) return;
        angleDeg = estimateToward(angleDeg, sentDeg, seconds, TURRET_DEG_PER_SEC);
        settleLeftSec = Math.max(0, settleLeftSec - seconds);
    }

    /** Remembers where the servos were sent. The first time, the estimate starts there but isn't trusted for a full-travel move. */
    private void sent(double degrees) {
        sentDeg = degrees;
        if (Double.isNaN(angleDeg)) {
            angleDeg = degrees;
            settleLeftSec = (maxDeg() - minDeg()) / Math.max(TURRET_DEG_PER_SEC, 1);
        }
    }

    /** Picks the angle and writes both servos. Call it at the end of the loop. */
    public void update() {
        // No position both servos may take (see limitsProblem()): they keep the one they have.
        if (!limitsOk()) return;
        if (testPosition != null) {
            // A NaN (a bad Panels value) holds the last position.
            if (Double.isNaN(testPosition)) return;
            double position = Range.clip(testPosition, minPosition(), maxPosition());
            writeServos(position);
            sent(angleFor(position));
            // Pick the way round from where the turret is when aiming comes back.
            commandDeg = angleDeg;
            return;
        }
        double aim = aimDeg();
        // A NaN target (bad Panels value) holds the last command.
        if (!Double.isNaN(aim)) {
            double reachable = reachableAngle(aim, commandDeg, arcLoDeg, arcHiDeg);
            canReach = !Double.isNaN(reachable);
            commandDeg = canReach ? reachable : nearestLimit(aim, arcLoDeg, arcHiDeg);
        }
        double position = positionFor(commandDeg);
        writeServos(position);
        sent(commandDeg);
    }

    /** Writes both servos (turret2 through turret2Position), skipping one that is set limp. */
    private void writeServos(double position) {
        // Clipped again here, so no Panels value can send turret past the safe range.
        servo1Limp = write(servo1, pwm1, TURRET1_ON && powered, servo1Limp, Range.clip(position, servoLow(), servoHigh()));
        servo2Limp = write(servo2, pwm2, TURRET2_ON && powered, servo2Limp, turret2Position(position));
    }

    /**
     * Writes one servo, or cuts its signal while it is off. The hub turns the signal back on with
     * any new position, so a limp servo gets no writes at all. Returns whether it is limp now.
     */
    private static boolean write(CachedServo servo, PwmControl pwm, boolean on, boolean limp, double position) {
        if (pwm == null) {
            servo.setPosition(position);
            return false;
        }
        if (!on) {
            if (!limp) pwm.setPwmDisable();
            return true;
        }
        if (limp) servo.raw(); // clears the write cache, so the position goes out again
        servo.setPosition(position);
        // The signal after the position, not before: turned on first, the port could put out the
        // pulse from before it was cut until the new one arrives, a kick against the other servo.
        // On a REV hub the position itself turns the signal on, so this call then sends nothing.
        if (limp) pwm.setPwmEnable();
        return false;
    }

    /**
     * Null when both servos' ports have the same pulse range, otherwise what is wrong, for telemetry.
     * The range comes from the servo type picked for each port in the configuration. With two
     * different ranges the same position is not the same angle: the servos agree at one position
     * and push against each other harder the farther the turret turns from it.
     */
    public String pulseRangeProblem() {
        return pulseRangeProblem(pulseRange1, pulseRange2);
    }

    /** The same, from the two ranges ({lowest, highest} in microseconds, null if unknown). Static, so the tests can check it. */
    static String pulseRangeProblem(double[] turret, double[] turret2) {
        if (turret == null || turret2 == null) return null;
        if (turret[0] == turret2[0] && turret[1] == turret2[1]) return null;
        return String.format("turret's port sends pulses of %.0f to %.0f us but turret2's %.0f to %.0f. "
                        + "The two ports are set to different servo types in the configuration, so the servos fight. Give both the same type.",
                turret[0], turret[1], turret2[0], turret2[1]);
    }

    /** A port's pulse range, {lowest, highest} in microseconds. Null if the servo can't say (a fake one in the sim). */
    private static double[] pulseRange(PwmControl pwm) {
        if (pwm == null) return null;
        try {
            PwmControl.PwmRange range = pwm.getPwmRange();
            return range == null ? null : new double[]{range.usPulseLower, range.usPulseUpper};
        } catch (RuntimeException e) {
            return null;
        }
    }

    /**
     * Null when the two servos are on different pairs of servo ports, otherwise what is wrong, for
     * telemetry. A hub feeds its servo ports in pairs (0-1, 2-3, 4-5), each pair through its own
     * 2 A limit. Two turret servos on one pair share that, and one Axon alone takes more when it
     * pushes hard: the turret can turn on one servo and stop when both push.
     */
    public String portProblem() {
        return portProblem(sameHub, port1, port2);
    }

    /** The same, from the two ports (0 to 5, -1 unknown) and whether they are on one hub. Static, so the tests can check it. */
    static String portProblem(boolean sameHub, int turretPort, int turret2Port) {
        // Two servos can't share a port: the same number twice is the sim's fake servos.
        if (!sameHub || turretPort < 0 || turret2Port < 0 || turretPort == turret2Port) return null;
        if (turretPort / 2 != turret2Port / 2) return null;
        return String.format("turret (port %d) and turret2 (port %d) are on the same pair of servo ports. "
                        + "A pair shares one 2 A supply, less than one Axon takes when it pushes hard. "
                        + "Move one to a port in another pair (0-1, 2-3, 4-5) and change the configuration to match, or use a servo power module.",
                turretPort, turret2Port);
    }

    /** Null with both servos on, otherwise which one is off (TURRET1_ON, TURRET2_ON), for telemetry. */
    public static String servosOffProblem() {
        if (TURRET1_ON && TURRET2_ON) return null;
        if (!TURRET1_ON && !TURRET2_ON) return "both servos are off (TURRET1_ON and TURRET2_ON are false): nothing turns the turret.";
        return String.format("%s is off (%s is false): the turret runs on one servo, weaker and slower.",
                TURRET1_ON ? "turret2" : "turret", TURRET1_ON ? "TURRET2_ON" : "TURRET1_ON");
    }

    /** The servo's port on its hub, or -1 if it can't say. */
    private static int portOf(Servo servo) {
        try {
            return servo.getPortNumber();
        } catch (RuntimeException e) {
            return -1;
        }
    }

    /** Both servos are plugged into the same hub. False if they can't say. */
    private static boolean onTheSameHub(Servo one, Servo two) {
        try {
            return one.getController() != null && one.getController() == two.getController();
        } catch (RuntimeException e) {
            return false;
        }
    }

    /** The pulse a position becomes on a port with this range, in microseconds. */
    static double pulseUs(double[] range, double position) {
        return range[0] + position * (range[1] - range[0]);
    }

    public void addTelemetry(Telemetry telemetry) {
        String problem = pulseRangeProblem();
        if (problem != null) telemetry.addLine("!! Turret: " + problem);
        problem = portProblem();
        if (problem != null) telemetry.addLine("!! Turret: " + problem);
        problem = servosOffProblem();
        if (problem != null) telemetry.addLine("!! Turret: " + problem);
        problem = limitsProblem();
        if (problem != null) telemetry.addLine("!! Turret: " + problem);
        if (testPosition != null) {
            double position = Range.clip(testPosition, minPosition(), maxPosition());
            telemetry.addData("Turret", "raw position %.3f%s, turret2 %.3f%s, angle %.1f",
                    position, position != testPosition ? String.format(" (clipped from %.3f)", testPosition) : "",
                    turret2Position(position), TURRET2_REVERSED ? " (reversed)" : "", angleDeg);
            telemetry.addData("Turret safe range", "turret %.3f to %.3f%s", minPosition(), maxPosition(),
                    minPosition() > safeMinPosition() || maxPosition() < safeMaxPosition()
                            ? " (cut by FREE_MIN_POSITION / FREE_MAX_POSITION)" : "");
            telemetry.addData("Turret servos", "turret %s (port %d), turret2 %s (port %d)%s",
                    TURRET1_ON ? "on" : "no signal", port1, TURRET2_ON ? "on" : "no signal", port2,
                    sameHub ? ", on the same hub" : "");
            if (pulseRange1 != null && pulseRange2 != null) {
                // A servo that is off gets no pulse at all.
                telemetry.addData("Turret pulses", "turret %s (port %.0f to %.0f), turret2 %s (port %.0f to %.0f)",
                        TURRET1_ON ? String.format("%.0f us", pulseUs(pulseRange1, position)) : "none", pulseRange1[0], pulseRange1[1],
                        TURRET2_ON ? String.format("%.0f us", pulseUs(pulseRange2, turret2Position(position))) : "none", pulseRange2[0], pulseRange2[1]);
            }
            double[] room = roomFromFrontDeg();
            telemetry.addData("Turret travel", "%.0f to %.0f deg, %s", minDeg(), maxDeg(),
                    room == null ? "the front is outside it"
                            : String.format("from the front %.0f deg right and %.0f deg left, then it %s", room[0], room[1],
                            maxDeg() - minDeg() >= 360 ? "swings a full turn the other way" : "waits at the limit"));
            return;
        }
        telemetry.addData("Turret angle (estimate)", "%.1f -> %.1f (trim %+.1f)%s", angleDeg(), commandDeg, trimDeg,
                settleLeftSec > 0 ? String.format(", settling %.1f s", settleLeftSec) : "");
        telemetry.addData("Turret servo", "%.3f, turret2 %.3f, limits %.0f to %.0f%s", positionFor(commandDeg),
                turret2Position(positionFor(commandDeg)), minDeg(), maxDeg(),
                canReach ? "" : String.format(" (aim %.0f past the limits)", aimDeg()));
    }
}
