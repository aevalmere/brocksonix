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
 * It does not spin forever: it turns between MIN_DEG and MAX_DEG.
 *
 * Angles are in degrees, relative to the robot: 0 = shooter points out the robot's front,
 * counter-clockwise positive. The servo position is CENTER_POSITION at 0 degrees, and moves
 * 1 / DEG_PER_POSITION for every degree.
 *
 * The aim (target plus trim) is wrapped to -180..180. If that is past a limit, but the same
 * direction one turn over (plus or minus 360) is inside, it goes there; when both are inside it
 * picks the one nearer to where it is now. A target no angle inside the limits reaches sends the
 * turret to the nearest limit, and canReach() is false: the robot has to turn.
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
    // TODO(5): Turret Test, raw mode: find the servo position where the shooter points straight out the robot's front.
    /** Servo position at 0 degrees (shooter out the front). */
    public static double CENTER_POSITION = 0.5;
    // TODO(5): Turret Test, raw mode: move the position by 0.1 and measure how far the turret turns. Degrees turned / 0.1 = this.
    /** Turret degrees per 1.0 of servo position. An Axon in servo mode turns about 355 degrees over its range; the gearing changes that. */
    public static double DEG_PER_POSITION = 355;
    // TODO(5): Turret Test, aiming mode: a positive target must turn the turret counter-clockwise (seen from above). Flip if it turns the other way.
    public static boolean REVERSED = false;
    // TODO(5): Turret Test, raw mode: turret2 only (TURRET1_ON false), move the stick: it must turn the turret the same way as turret alone. Flip if not, before setting TURRET2_OFFSET.
    /** True mirrors turret2's position (1 - position): turret2 is mounted facing the other way. */
    public static boolean TURRET2_REVERSED = true;
    // TODO(5): Turret Test, raw mode: turret only (TURRET2_ON false), note the angle; then turret2 only (TURRET1_ON false), move this until the angle matches.
    /** Added to turret2's position only (after TURRET2_REVERSED), in servo units, so the two servos agree on the same angle. */
    public static double TURRET2_OFFSET = 0;
    // TODO(5): Turret Test, aiming mode: the farthest it may turn each way without hitting a stop or pulling wires. Keep both inside the servo's range.
    /** Turret limits in degrees. Targets past them go one turn over if that fits, else to the nearest limit. */
    public static double MIN_DEG = -170;
    public static double MAX_DEG = 170;
    // TODO(5): Turret Test, Square (step test, STEP_DEG 90): film it and time a 90° step. 90 / seconds = this. Lower it if "On target" shows before the turret really stops.
    /** How fast the servos turn the turret, degrees per second. The angle estimate moves at this speed. */
    public static double TURRET_DEG_PER_SEC = 300;

    // TODO(5): Largest aim error that still scores. Find it once the shooter works.
    public static double ON_TARGET_DEG = 3;

    private final CachedServo servo1;
    private final CachedServo servo2;
    // For cutting a servo's signal (Turret Test only); null if the servo can't.
    private final PwmControl pwm1;
    private final PwmControl pwm2;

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
    /** Test only: a raw servo position, or null to aim. */
    private Double testPosition = null;
    /** Test only: false lets that servo go limp (no signal), so it can't fight the other one. */
    private boolean servo1On = true;
    private boolean servo2On = true;
    // Whether each servo's signal is cut right now.
    private boolean servo1Limp = false;
    private boolean servo2Limp = false;

    public Turret(HardwareMap hardwareMap) {
        Servo raw1 = hardwareMap.get(Servo.class, HardwareNames.TURRET_1);
        Servo raw2 = hardwareMap.get(Servo.class, HardwareNames.TURRET_2);
        servo1 = new CachedServo(raw1);
        servo2 = new CachedServo(raw2);
        pwm1 = raw1 instanceof PwmControl ? (PwmControl) raw1 : null;
        pwm2 = raw2 instanceof PwmControl ? (PwmControl) raw2 : null;
        // Where the turret sits is unknown: the first move picks the way round from the middle.
        commandDeg = (MIN_DEG + MAX_DEG) / 2;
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

    /** For setup only: send this servo position to both servos (turret2 through turret2Position). Pass null to go back to aiming. */
    public void setTestPosition(Double position) {
        testPosition = position;
    }

    /** The target plus trim, wrapped to -180..180: where the turret is trying to point. */
    public double aimDeg() {
        return Angles.wrapDegrees(targetDeg + trimDeg);
    }

    /**
     * For setup only: false cuts that servo's signal, so it goes limp and the turret turns on the
     * other one alone (Turret Test, TURRET1_ON / TURRET2_ON). Match code never calls it.
     */
    public void setTestServosOn(boolean one, boolean two) {
        servo1On = one;
        servo2On = two;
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

    /** False while the aim is past the limits (canReach()), or the turret is still on its way. */
    public boolean onTarget() {
        return testPosition == null && canReach && settleLeftSec <= 0 && Math.abs(errorDeg()) < ON_TARGET_DEG;
    }

    /** False when no angle inside MIN_DEG..MAX_DEG points at the aim: the robot has to turn. */
    public boolean canReach() {
        return canReach;
    }

    /** The servo position for an angle, before turret2's offset, clipped to 0..1. */
    public static double positionFor(double degrees) {
        double turn = degrees / Math.max(Math.abs(DEG_PER_POSITION), 1);
        return Range.clip(CENTER_POSITION + (REVERSED ? -turn : turn), 0, 1);
    }

    /** turret2's position for the position turret gets: mirrored if TURRET2_REVERSED, then TURRET2_OFFSET added, clipped to 0..1. */
    public static double turret2Position(double position) {
        double mirrored = TURRET2_REVERSED ? 1 - position : position;
        return Range.clip(mirrored + TURRET2_OFFSET, 0, 1);
    }

    /**
     * The angle inside the limits that points at aim (wrapped to -180..180), the one nearer
     * to fromDeg if two do. NaN if none does. Static, so the tests can check it without hardware.
     */
    static double reachableAngle(double aim, double fromDeg) {
        double low = Math.min(MIN_DEG, MAX_DEG);
        double high = Math.max(MIN_DEG, MAX_DEG);
        double best = Double.NaN;
        for (int turns = -1; turns <= 1; turns++) {
            double candidate = aim + 360 * turns;
            if (candidate < low || candidate > high) continue;
            if (Double.isNaN(best) || Math.abs(candidate - fromDeg) < Math.abs(best - fromDeg)) best = candidate;
        }
        return best;
    }

    /** The limit nearest to aim, the short way round. */
    private static double nearestLimit(double aim) {
        double toMin = Math.abs(Angles.wrapDegrees(aim - MIN_DEG));
        double toMax = Math.abs(Angles.wrapDegrees(aim - MAX_DEG));
        return toMin <= toMax ? MIN_DEG : MAX_DEG;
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
            settleLeftSec = Math.abs(MAX_DEG - MIN_DEG) / Math.max(TURRET_DEG_PER_SEC, 1);
        }
    }

    /** Picks the angle and writes both servos. Call it at the end of the loop. */
    public void update() {
        if (testPosition != null) {
            double position = Range.clip(testPosition, 0, 1);
            writeServos(position);
            sent(angleFor(position));
            // Pick the way round from where the turret is when aiming comes back.
            commandDeg = angleDeg;
            return;
        }
        double aim = aimDeg();
        // A NaN target (bad Panels value) holds the last command.
        if (!Double.isNaN(aim)) {
            double reachable = reachableAngle(aim, commandDeg);
            canReach = !Double.isNaN(reachable);
            commandDeg = canReach ? reachable : nearestLimit(aim);
        }
        double position = positionFor(commandDeg);
        writeServos(position);
        sent(commandDeg);
    }

    /** Writes both servos (turret2 through turret2Position), skipping one that is set limp. */
    private void writeServos(double position) {
        servo1Limp = write(servo1, pwm1, servo1On, servo1Limp, position);
        servo2Limp = write(servo2, pwm2, servo2On, servo2Limp, turret2Position(position));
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
        if (limp) {
            pwm.setPwmEnable();
            servo.raw(); // clears the write cache, so the position goes out again
        }
        servo.setPosition(position);
        return false;
    }

    public void addTelemetry(Telemetry telemetry) {
        if (testPosition != null) {
            telemetry.addData("Turret", "raw position %.3f, turret2 %.3f%s, angle %.1f",
                    testPosition, turret2Position(Range.clip(testPosition, 0, 1)),
                    TURRET2_REVERSED ? " (reversed)" : "", angleDeg);
            telemetry.addData("Turret servos", "turret %s, turret2 %s",
                    servo1On ? "on" : "LIMP", servo2On ? "on" : "LIMP");
            return;
        }
        telemetry.addData("Turret angle (estimate)", "%.1f -> %.1f (trim %+.1f)%s", angleDeg(), commandDeg, trimDeg,
                settleLeftSec > 0 ? String.format(", settling %.1f s", settleLeftSec) : "");
        telemetry.addData("Turret servo", "%.3f%s", positionFor(commandDeg),
                canReach ? "" : String.format(" (aim %.0f past the limits)", aimDeg()));
    }
}
