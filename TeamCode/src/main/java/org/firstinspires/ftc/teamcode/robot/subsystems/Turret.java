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
 * servos stay inside MIN_SERVO_POSITION..MAX_SERVO_POSITION (an Axon past 0.98 misbehaves).
 * They are worked out from the numbers below every time, so a Panels edit moves them at once.
 * With the measured numbers that is about -206.6 to +250.6 degrees, more than a full turn.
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
    // The steps aren't quite even (0.18, 0.20, 0.18, 0.18), so these two numbers are the best
    // straight line through the five: each is within 0.008 (about 4 degrees) of it, the front the worst.
    // To measure again: note the position at each of the five, check they still step evenly, then
    // CENTER_POSITION = the 0 deg position and DEG_PER_POSITION = 90 / the step.
    /** Servo position at 0 degrees (shooter out the front). */
    public static double CENTER_POSITION = 0.462;
    /** Turret degrees per 1.0 of servo position: 90 degrees for every 0.186 (about 483.9). */
    public static double DEG_PER_POSITION = 90 / 0.186;
    /** False: a higher position turns the turret counter-clockwise (seen from above), as measured. */
    public static boolean REVERSED = false;
    /** True mirrors turret2's position (1 - position): turret2 is mounted facing the other way. */
    public static boolean TURRET2_REVERSED = true;
    // Measured with TURRET2_REVERSED true: turret only (TURRET2_ON false), note the angle; then
    // turret2 only (TURRET1_ON false), move this until the angle matches.
    /** Added to turret2's position only (after TURRET2_REVERSED), in servo units, so the two servos agree on the same angle. */
    public static double TURRET2_OFFSET = 0.015;
    /**
     * The positions neither servo is ever sent past. Above 0.98 the servo misbehaves (both are the
     * same model). The turret's travel limits come from these (minDeg(), maxDeg()).
     */
    public static double MIN_SERVO_POSITION = 0;
    public static double MAX_SERVO_POSITION = 0.98;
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

    /** The lowest position turret may get with both servos inside the safe range. */
    public static double minPosition() {
        // turret2 gets (1 - p) + offset when reversed, p + offset when not.
        double fromTurret2 = TURRET2_REVERSED ? 1 + TURRET2_OFFSET - servoHigh() : servoLow() - TURRET2_OFFSET;
        return Math.max(servoLow(), fromTurret2);
    }

    /** The highest position turret may get with both servos inside the safe range. */
    public static double maxPosition() {
        double fromTurret2 = TURRET2_REVERSED ? 1 + TURRET2_OFFSET - servoLow() : servoHigh() - TURRET2_OFFSET;
        return Math.min(servoHigh(), fromTurret2);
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
     * The angle inside the limits that points at aim (wrapped to -180..180), the one nearest
     * to fromDeg if more than one does. NaN if none does. Static, so the tests can check it without hardware.
     */
    static double reachableAngle(double aim, double fromDeg) {
        double low = minDeg();
        double high = maxDeg();
        double best = Double.NaN;
        // Every whole number of turns that lands aim inside low..high.
        int firstTurn = (int) Math.ceil((low - aim) / 360);
        int lastTurn = (int) Math.floor((high - aim) / 360);
        for (int turns = firstTurn; turns <= lastTurn; turns++) {
            double candidate = aim + 360 * turns;
            if (Double.isNaN(best) || Math.abs(candidate - fromDeg) < Math.abs(best - fromDeg)) best = candidate;
        }
        return best;
    }

    /** The limit nearest to aim, the short way round. Static, so the tests can check it. */
    static double nearestLimit(double aim) {
        double toMin = Math.abs(Angles.wrapDegrees(aim - minDeg()));
        double toMax = Math.abs(Angles.wrapDegrees(aim - maxDeg()));
        return toMin <= toMax ? minDeg() : maxDeg();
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
        if (testPosition != null) {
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
        // Clipped again here, so no Panels value can send turret past the safe range.
        servo1Limp = write(servo1, pwm1, servo1On, servo1Limp, Range.clip(position, servoLow(), servoHigh()));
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
            double position = Range.clip(testPosition, minPosition(), maxPosition());
            telemetry.addData("Turret", "raw position %.3f%s, turret2 %.3f%s, angle %.1f",
                    position, position != testPosition ? String.format(" (clipped from %.3f)", testPosition) : "",
                    turret2Position(position), TURRET2_REVERSED ? " (reversed)" : "", angleDeg);
            telemetry.addData("Turret safe range", "turret %.3f to %.3f", minPosition(), maxPosition());
            telemetry.addData("Turret servos", "turret %s, turret2 %s",
                    servo1On ? "on" : "LIMP", servo2On ? "on" : "LIMP");
            return;
        }
        telemetry.addData("Turret angle (estimate)", "%.1f -> %.1f (trim %+.1f)%s", angleDeg(), commandDeg, trimDeg,
                settleLeftSec > 0 ? String.format(", settling %.1f s", settleLeftSec) : "");
        telemetry.addData("Turret servo", "%.3f, turret2 %.3f, limits %.0f to %.0f%s", positionFor(commandDeg),
                turret2Position(positionFor(commandDeg)), minDeg(), maxDeg(),
                canReach ? "" : String.format(" (aim %.0f past the limits)", aimDeg()));
    }
}
