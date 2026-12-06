package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.robot.hardware.CachedCRServo;
import org.firstinspires.ftc.teamcode.robot.hardware.HardwareNames;
import org.firstinspires.ftc.teamcode.robot.hardware.VoltageCache;
import org.firstinspires.ftc.teamcode.util.Angles;
import org.firstinspires.ftc.teamcode.util.PIDF;

/**
 * Infinite-rotation turret: an Axon in CR mode, geared so the turret turns
 * twice per servo turn, with an ELC absolute encoder on the turret itself.
 *
 * Angles are in degrees, relative to the robot: 0 = shooter points out the
 * robot's front, counter-clockwise positive. Because the turret spins
 * forever, it always takes the shortest way to the target.
 *
 * Control: our own PIDF (util/PIDF, its top comment explains each part) plus a KS push.
 * Every gain is power at 12 V: the sum is multiplied by the battery voltage
 * compensation, then clipped to MAX_POWER (PREDICTED_MAX_POWER while a caller gives the
 * target speed, since the robot turns faster than the turret).
 *   P: kP * error                       (two gain sets: FAR when the error is big, CLOSE to settle)
 *   I: KI * the error added up over time. Only under I_ZONE_DEG, never more than I_MAX_POWER
 *      (before the voltage compensation, like every gain), and it stops adding up while the
 *      power is at MAX_POWER. It starts again from 0 when the turret crosses the target, when
 *      the target jumps, in manual mode, while the watchdog has it off and while the stuck check
 *      rests. While the stuck check tests, it holds still (the test needs its push to go on).
 *   D: kD * (target speed - turret speed) (FAR/CLOSE too). It uses the turret's measured speed,
 *      so a target jump (D-pad, switching cells), a trim change or the angle wrapping past 180
 *      can't kick it. D_FILTER smooths the turret speed.
 *   F: KV * how fast the target moves   (cancels the robot turning underneath the turret).
 *      The target speed is smoothed (TARGET_RATE_FILTER), capped (MAX_TARGET_RATE_DEG_PER_SEC),
 *      and 0 in a loop where the target jumps more than TARGET_JUMP_DEG. A caller that knows
 *      the target speed ahead of time (shot/TurnPredictor, from the turn stick) passes it
 *      with setTargetRateDegPerSec instead: no smoothing, so no lag.
 *   + KS toward the target              (ramped in near zero so it doesn't buzz)
 * Telemetry shows each part ("Turret P / I / D / F / KS") for tuning.
 *
 * Safety. The first three checks turn the turret off until the OpMode restarts
 * (watchdogTripped()). Each method comment has the details.
 *   - checkWrongWay: turns more than WRONG_WAY_DEG against its own push (the two REVERSED
 *     flags disagree). Trips within about 1.5 s, about 0.3 s when the target is near.
 *   - checkWatchdog: full power for WATCHDOG_MS without the error shrinking. A backup, since
 *     the wrong-way check sees wrong flags first.
 *   - checkStuck: pushes at KS or more for STUCK_WATCH_MS and the angle doesn't move. It
 *     tests (pushes harder) and rests, and trips after FAILED_TESTS_TO_LATCH failed tests
 *     in a row: a held turret comes back, a dead encoder is off in about 4 to 6 s.
 *   - cutUnderKs: a push under KS is cut to 0 once the angle has stood still for
 *     STUCK_WATCH_MS, so a frozen encoder can't leave the turret creeping.
 *   - Not caught: an encoder that freezes close to the target, under the KS power. The
 *     turret creeps for up to STUCK_WATCH_MS, then stops, and onTarget() believes the
 *     frozen reading. A frozen reading and a turret at rest look the same.
 *
 * Call readSensors() at the start of each loop (after the bulk-read clear) and
 * update() at the end. That way angleDeg(), errorDeg() and onTarget() are this
 * loop's values when the loop decides whether to fire, not last loop's.
 */
@Configurable
public class Turret {
    // TODO(5): Turret Test, manual: turn slowly through full turns. Use the highest clean volts before it drops to 0.
    /** Encoder output at a full turn. The ELC's top end is noisy; Meta-Infinity used 3.2 V. Measure ours. */
    public static double ENCODER_FULL_TURN_VOLTS = 3.2;
    // TODO(5): Turret Test, manual, same slow turns: the lowest clean volts just after it drops. Leave 0 if it reads 0.000 there.
    /**
     * Encoder output just after it drops: the start of a turn, where ENCODER_FULL_TURN_VOLTS is
     * the end. With both measured, one turn reads exactly 360 degrees, so the angle doesn't jump
     * where the output wraps. Both are measured, not taken from AnalogInput.getMaxVoltage(): that
     * is the most the hub port can read, not the encoder's range. Set both before
     * ENCODER_ZERO_DEG: changing them moves every angle a little.
     */
    public static double ENCODER_MIN_VOLTS = 0;
    // To re-measure: point the shooter straight out the front, read "Turret raw encoder deg" in Tclurret Test.
    /**
     * Raw encoder angle (volts turned into 0 to 360, before ENCODER_REVERSED) when the shooter
     * points straight out the front. It is taken off before the flip, so flipping
     * ENCODER_REVERSED doesn't change it. Measured -141.2 on the robot (the same as 218.8).
     */
    public static double ENCODER_ZERO_DEG = -141.2;
    // The angle must increase when the turret turns counter-clockwise. It went down with false, so true.
    public static boolean ENCODER_REVERSED = true;
    // TODO(5): Turret Test, manual: stick left must turn the turret counter-clockwise (seen from above).
    public static boolean SERVO_REVERSED = false;

    // Tuned in Turret Test: FAR for big moves (fast, small overshoot), CLOSE to settle without buzzing.
    public static double FAR_KP = 0.006;
    public static double FAR_KD = 0.0001;
    public static double CLOSE_KP = 0.003;
    public static double CLOSE_KD = 0.00015;
    /** Use CLOSE gains under this error; the band stops it flickering between sets. */
    public static double CLOSE_ZONE_DEG = 5;
    public static double CLOSE_ZONE_BAND_DEG = 3;

    // TODO(5): Aiming mode, bumper nudges: if it stops a degree or two short of the target and stays there, raise KI until it closes the gap without overshoot. If it never stops short, leave it at 0.
    /** Power per degree-second of error. Only near the target (I_ZONE_DEG), capped at I_MAX_POWER. 0 = off. */
    public static double KI = 0;
    // TODO(5): Aiming mode, with KI on: set this a little above the biggest gap where it used to stop short, so KI only works near the target.
    /** KI only adds up the error while the error is under this. */
    public static double I_ZONE_DEG = 5;
    // TODO(5): Aiming mode, with KI on: start a little above KS. Lower it if KI makes the turret jump past the target.
    /** The most power the KI part may add (before the voltage compensation, like every gain here). */
    public static double I_MAX_POWER = 0.1;
    // Tuned in Turret Test (practically no smoothing). Raise toward 0.5 only if D jitters while the turret holds still.
    /** Smooths the turret speed that D uses: 0 = no smoothing, closer to 1 = smoother but slower to react. */
    public static double D_FILTER = 0.0001;

    // TODO(5): Manual mode (KS isn't used there): push the stick slowly, note the power where the turret starts to move, set KS a bit below it.
    public static double KS = 0.05;
    // TODO(5): Aiming mode: if it chatters near the target, adjust this. Higher = KS fades in over a wider zone.
    public static double KS_RAMP_DEG = 5;
    // TODO(11): Main TeleOp: spin the robot in place. Raise until the turret stops lagging behind the cell.
    /** Power per degree/second of target motion. */
    public static double KV = 0.0006;
    // TODO(11): Main TeleOp, while tuning KV: if the turret jerks when the robot starts or stops turning, raise this toward 0.8. 0 = no smoothing.
    /** Smooths the target speed that KV and D use: 0 = no smoothing, closer to 1 = smoother but slower to react. */
    public static double TARGET_RATE_FILTER = 0.5;
    // TODO(11): Time a full-stick spin in place (degrees divided by seconds) and set this a little above it.
    /** The target speed is capped here, so a quick target step (like switching cells) can't send one huge push. */
    public static double MAX_TARGET_RATE_DEG_PER_SEC = 900;
    // TODO(5): Lower if the gearing or wiring complains.
    public static double MAX_POWER = 0.8;
    // TODO(11): Lower toward MAX_POWER if the gearing or wiring complains during fast turns.
    /**
     * The power limit while a caller gives the target speed (setTargetRateDegPerSec: the
     * turn predictor). The robot turns faster than the turret, so the turret may use full
     * power to keep up with it. Never below MAX_POWER.
     */
    public static double PREDICTED_MAX_POWER = 1.0;

    // TODO(5): Largest aim error that still scores. Find it once the shooter works.
    public static double ON_TARGET_DEG = 3;

    // TODO(5): Aiming mode, D-pad 0 to 180: if a normal big move trips the watchdog, raise this time.
    /** The full-power check trips if the turret stays at full power this long and the error hasn't shrunk. */
    public static double WATCHDOG_MS = 1500;

    // Panels can set a tunable to 0; dividing by less than this would give NaN or Infinity.
    private static final double MIN_DIVISOR = 0.1;
    // "Full power" for the watchdog: this fraction of MAX_POWER or more.
    private static final double NEAR_MAX_POWER = 0.95;
    // The error must shrink by at least this much per watchdog window, or it counts as stuck.
    // The margin keeps a turret jittering around 180 degrees off from passing by luck.
    private static final double MIN_PROGRESS_DEG = 10;
    // If the target moves more than this during a watchdog window, the window doesn't count
    // (the robot is turning, so a stuck error is not proof of a fault).
    private static final double TARGET_MOVED_DEG = 20;
    // Stuck check. It watches while the power is at least KS (and at least STUCK_MIN_POWER, in case
    // KS is still 0): the turret should be moving then. Pushing for STUCK_WATCH_MS without moving starts a test.
    private static final double STUCK_MIN_POWER = 0.05;
    private static final double STUCK_WATCH_MS = 500;
    // The angle has to change more than this to count as moving. It is well above the encoder's noise.
    private static final double STUCK_ANGLE_DEG = 3;
    // Under KS, a push is cut to 0 once the angle hasn't moved more than this for STUCK_WATCH_MS.
    // Smaller than STUCK_ANGLE_DEG, so a turret that is following a slowly turning robot keeps its push.
    private static final double STILL_ANGLE_DEG = 1;
    // The test push grows this much per second, up to TEST_POWER. Slow growth means friction gives way
    // just above the power it needs, so the turret doesn't jump.
    private static final double TEST_RAMP_PER_SEC = 1.0;
    // Every working turret turns at TEST_POWER: several times a normal KS. A stiff turret with a big
    // KS is tested at TEST_KS_TIMES * KS instead, if that is more.
    private static final double TEST_POWER = 0.4;
    private static final double TEST_KS_TIMES = 2;
    // Not moving after this long at TEST_POWER fails the test.
    private static final double TEST_HOLD_MS = 200;
    // After a failed test the power is off this long, then it watches again.
    private static final double REST_MS = 1000;
    private static final int FAILED_TESTS_TO_LATCH = 3;
    // Wrong-way check: turning against the push adds up, turning with it takes away (never below 0).
    // Over this many degrees trips. A working turret only turns against its push while it brakes or
    // something shoves it, a few tens of degrees at most; wrong REVERSED flags pass 90 within about 1.5 s
    // (about 0.3 s when the target is near).
    private static final double WRONG_WAY_DEG = 90;
    // Faster than the turret can turn. A reading that jumps more than this in one loop is a bad reading
    // (the encoder's noisy top end), so that loop doesn't count. Then one bad reading can't trip it,
    // and D keeps last loop's turret speed instead of a made-up one.
    private static final double TOO_FAST_DEG_PER_SEC = 2000;
    // A target that moves more than this in one loop jumped (D-pad, switching cells or alliance) instead of
    // moving: its speed counts as 0 that loop, so KV and D don't send one huge push, and KI starts again.
    // The robot turning moves the target only a few degrees per loop.
    private static final double TARGET_JUMP_DEG = 30;

    private enum StuckStep { WATCH, TEST, REST }

    private final CachedCRServo servo;
    private final AnalogInput encoder;
    private final VoltageCache voltage;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime fullPowerTimer = new ElapsedTime();
    private final ElapsedTime stuckTimer = new ElapsedTime();
    private final ElapsedTime stillTimer = new ElapsedTime();
    // true: angles in degrees that wrap around.
    private final PIDF pidf = new PIDF(true);

    private double targetDeg = 0;
    private double lastTargetDeg = 0;
    private double trimDeg = 0;
    private double angleDeg = 0;
    private boolean closeGains = false;
    // The KS push of the last update(), for telemetry.
    private double staticPush = 0;
    private double power = 0;
    private Double manualPower = null;
    // How fast the target moves, when the caller knows it (deg/s). NaN: worked out from the target steps.
    private double knownTargetRate = Double.NaN;
    // This loop's power limit: MAX_POWER, or PREDICTED_MAX_POWER with a predicted target speed.
    private double powerLimit = MAX_POWER;
    private boolean wasFullPower = false;
    private double errorAtFullPowerStart = 0;
    private double targetMovedDeg = 0;
    private StuckStep stuckStep = StuckStep.WATCH;
    private boolean watching = false;
    private double pushSign = 0;
    private double angleAtPushStart = 0;
    private double testStartPower = 0;
    private int failedTests = 0;
    private boolean watchingStill = false;
    private double angleAtStillStart = 0;
    private double angleLastLoop = 0;
    private double powerLastLoop = 0;
    private double wrongWayDeg = 0;
    private boolean watchdogTripped = false;
    /** Which check tripped the watchdog, for telemetry. */
    private String tripReason = "";

    public Turret(HardwareMap hardwareMap, VoltageCache voltage) {
        this.voltage = voltage;
        CRServo crServo = hardwareMap.get(CRServo.class, HardwareNames.TURRET_SERVO);
        servo = new CachedCRServo(crServo);
        encoder = hardwareMap.get(AnalogInput.class, HardwareNames.TURRET_ENCODER);
        angleDeg = readAngle();
        targetDeg = angleDeg;
        lastTargetDeg = angleDeg;
        angleLastLoop = angleDeg;
    }

    public void setTargetDeg(double degrees) {
        targetDeg = degrees;
    }

    /**
     * How fast the target moves this loop, in deg/s, when the caller knows it ahead of time
     * (TurnPredictor: from the turn stick, before the robot turns). KV and D then use it as
     * is instead of the smoothed target steps, so they act with no lag. Call it every loop:
     * update() forgets it, and without it the target steps are used as before.
     */
    public void setTargetRateDegPerSec(double degPerSec) {
        knownTargetRate = degPerSec;
    }

    public void addTrim(double degrees) {
        trimDeg += degrees;
    }

    public void resetTrim() {
        trimDeg = 0;
    }

    /** For tuning only: drive the servo directly. Pass null to go back to aiming. */
    public void setTestPower(Double power) {
        manualPower = power;
    }

    /** The target plus trim, wrapped to -180..180: where the turret is trying to point. */
    public double aimDeg() {
        return Angles.wrapDegrees(targetDeg + trimDeg);
    }

    /** The output sent to the servo last update(), before SERVO_REVERSED. */
    public double power() {
        return power;
    }

    public double angleDeg() {
        return angleDeg;
    }

    /**
     * Shortest way from the angle readSensors() read to the aimed angle (target plus trim).
     * It is worked out on each call instead of stored, so it is never a loop old: the
     * target can change after readSensors() and onTarget() still sees it.
     */
    public double errorDeg() {
        return Angles.wrapDegrees(targetDeg + trimDeg - angleDeg);
    }

    /** False while the turret is off (watchdog), or being tested or rested by the stuck check: it isn't aimed then. */
    public boolean onTarget() {
        return !watchdogTripped && stuckStep == StuckStep.WATCH && Math.abs(errorDeg()) < ON_TARGET_DEG;
    }

    /** True once the watchdog cut the turret off (see the class comment). Stays true until the OpMode restarts. */
    public boolean watchdogTripped() {
        return watchdogTripped;
    }

    public double encoderVolts() {
        return encoder.getVoltage();
    }

    /** The encoder's own angle, 0 to 360 over one turn of its output, before ENCODER_ZERO_DEG and ENCODER_REVERSED. */
    public double rawEncoderDeg() {
        double span = Math.max(ENCODER_FULL_TURN_VOLTS - ENCODER_MIN_VOLTS, MIN_DIVISOR);
        return (encoder.getVoltage() - ENCODER_MIN_VOLTS) / span * 360;
    }

    // The zero comes off first, then the flip, then the wrap to -180..180. The wrap makes the
    // jump where the volts drop back to the bottom (raw 360 -> 0) disappear: both sides land on
    // the same angle, since 360 and 0 differ by exactly one turn.
    private double readAngle() {
        double fromFront = rawEncoderDeg() - ENCODER_ZERO_DEG;
        if (ENCODER_REVERSED) fromFront = -fromFront;
        return Angles.wrapDegrees(fromFront);
    }

    /** Reads the turret angle. Call it at the start of the loop, after the bulk-read clear, before anything uses angleDeg() or onTarget(). */
    public void readSensors() {
        angleDeg = readAngle();
    }

    /** Works out the servo power from the angle that readSensors() read, and writes it. Call it at the end of the loop. */
    public void update() {
        double dt = Math.max(loopTimer.seconds(), 1e-3);
        loopTimer.reset();
        double compensation = voltage.compensation();

        double errorDeg = errorDeg();
        // The raw target step, for the watchdog. The controller works out its own, smoothed target speed.
        double targetStep = Angles.wrapDegrees(targetDeg - lastTargetDeg);
        lastTargetDeg = targetDeg;

        // How far the turret turned since last loop, for the wrong-way check.
        double turnedDeg = Angles.wrapDegrees(angleDeg - angleLastLoop);
        angleLastLoop = angleDeg;

        double absError = Math.abs(errorDeg);
        if (absError < CLOSE_ZONE_DEG - CLOSE_ZONE_BAND_DEG) closeGains = true;
        if (absError > CLOSE_ZONE_DEG + CLOSE_ZONE_BAND_DEG) closeGains = false;
        double kP = closeGains ? CLOSE_KP : FAR_KP;
        double kD = closeGains ? CLOSE_KD : FAR_KD;

        staticPush = Math.signum(errorDeg) * KS * Math.min(absError / Math.max(KS_RAMP_DEG, MIN_DIVISOR), 1);
        // This loop's Panels values, so edits apply at once and FAR/CLOSE can switch.
        pidf.setGains(kP, KI, kD, KV);
        pidf.setIntegralLimits(I_ZONE_DEG, I_MAX_POWER);
        pidf.setFilters(D_FILTER, TARGET_RATE_FILTER);
        pidf.setTargetRateLimits(TARGET_JUMP_DEG, MAX_TARGET_RATE_DEG_PER_SEC);
        pidf.setMaxMeasuredRate(TOO_FAST_DEG_PER_SEC);
        // With a predicted target speed the turret may go up to PREDICTED_MAX_POWER to keep up.
        powerLimit = Double.isNaN(knownTargetRate) ? MAX_POWER
                : Math.max(MAX_POWER, Math.min(PREDICTED_MAX_POWER, 1));
        // The output gets multiplied by the compensation below, so before that, the limit is this much.
        pidf.setOutputLimit(powerLimit / compensation);
        // While the stuck check tests, its push sets the power, so KI stops adding up. It isn't emptied:
        // the test only goes on while the controller still pushes at KS or more, and near the target
        // that push comes from KI.
        pidf.setIntegralPaused(stuckStep == StuckStep.TEST);
        pidf.setKnownTargetRate(knownTargetRate);
        // Only for this loop: a caller that stops sending it gets the target steps again.
        knownTargetRate = Double.NaN;
        // The trim goes in apart from the target, so a trim change doesn't count as the target moving.
        double raw = pidf.update(targetDeg, trimDeg, angleDeg, staticPush, dt);

        if (manualPower != null) {
            // Tuning: the person on the stick is the safety, so the watchdog neither counts nor blocks this.
            power = manualPower;
            pidf.resetIntegral();
            wasFullPower = false;
            stuckStep = StuckStep.WATCH;
            watching = false;
            watchingStill = false;
            failedTests = 0;
            wrongWayDeg = 0;
        } else if (watchdogTripped) {
            power = 0;
            pidf.resetIntegral();
        } else {
            // Last loop's push moved the turret between last loop's reading and this one.
            checkWrongWay(turnedDeg, dt);
            power = Range.clip(raw * compensation, -powerLimit, powerLimit);
            // Range.clip lets NaN through (NaN target, bad Panels value). Never send that to the servo.
            if (Double.isNaN(power)) power = 0;
            // The stuck check may push harder or rest, so it goes first: the full-power check
            // must look at the power that is really sent.
            power = checkStuck(power);
            // While the stuck check rests, the power is 0 whatever the controller wants, so KI must not build up.
            if (stuckStep == StuckStep.REST) pidf.resetIntegral();
            checkWatchdog(absError, targetStep);
            if (watchdogTripped) power = 0;
        }
        powerLastLoop = power;
        servo.setPower(SERVO_REVERSED ? -power : power);
    }

    /**
     * Trips if the turret keeps turning against its own push: SERVO_REVERSED and
     * ENCODER_REVERSED disagree, so every push turns it the wrong way and it runs off.
     * Turning against the push adds to wrongWayDeg, turning with it takes away, and it
     * never goes below 0. Only loops with a real push count (at least the stuck line).
     *
     * A working turret turns with its push, so the count stays near 0. It only turns
     * against it for a moment: braking, a shove from another robot, or noise (and noise
     * cancels out from one loop to the next). A loop where the reading jumps faster than
     * TOO_FAST_DEG_PER_SEC is a bad reading and doesn't count. Holding still, the stuck
     * check's test, the KS ramp near the target (under the line) and manual mode add
     * nothing. The encoder measures the turret against the chassis, so the robot turning
     * doesn't count either.
     */
    private void checkWrongWay(double turnedDeg, double dt) {
        double line = Math.max(KS, STUCK_MIN_POWER) * voltage.compensation();
        if (Math.abs(powerLastLoop) < line) return;
        // A NaN here would stick in wrongWayDeg for good.
        if (Double.isNaN(turnedDeg) || Math.abs(turnedDeg) > TOO_FAST_DEG_PER_SEC * dt) return;
        double againstPush = -Math.signum(powerLastLoop) * turnedDeg;
        wrongWayDeg = Math.max(0, wrongWayDeg + againstPush);
        if (wrongWayDeg > WRONG_WAY_DEG) {
            trip(String.format("turned %.0f deg against its push: SERVO_REVERSED and ENCODER_REVERSED disagree (or the encoder reads garbage)", wrongWayDeg));
        }
    }

    /**
     * Trips if the turret has been at full power for WATCHDOG_MS and the error is not
     * smaller than when full power started. That catches SERVO_REVERSED and
     * ENCODER_REVERSED disagreeing: positive feedback, the error grows to about 180 and
     * stays there. (An unplugged or stuck encoder would trip it too, but the stuck check
     * sees that first, at 500 ms, and its rest restarts this window. So a dead encoder
     * ends up off through the stuck check instead, in about 4 to 6 s.)
     * It looks at the size of the error, not at whether the angle moved, because the
     * angle wraps and a runaway turret moves a lot.
     *
     * A normal big move (D-pad 0 to 180) can't trip it. A healthy turret at full power
     * closes tens of degrees every fraction of a second, so the error is much smaller
     * than at the start long before WATCHDOG_MS. Full power also ends once the error
     * gets small. And every time a window passes with progress, a new window starts from
     * the current error, so even a slow move is fine as long as it keeps closing in.
     *
     * It never trips on a window where the target moved more than TARGET_MOVED_DEG (the
     * robot is spinning faster than the turret can follow). The faults we want happen with
     * the target still. We add up the wrapped steps, so a spin of a full turn still counts.
     */
    private void checkWatchdog(double absError, double targetStep) {
        // power != 0 matters if MAX_POWER is set to 0: no power at all isn't "full power".
        // Against this loop's limit, not MAX_POWER, or a turret pushing past it would always count as full.
        boolean fullPower = power != 0 && Math.abs(power) >= NEAR_MAX_POWER * powerLimit;
        if (!fullPower) {
            wasFullPower = false;
            return;
        }
        if (!wasFullPower) {
            wasFullPower = true;
            startFullPowerWindow(absError);
        } else {
            targetMovedDeg += targetStep;
            if (fullPowerTimer.milliseconds() > WATCHDOG_MS) {
                boolean closedIn = absError <= errorAtFullPowerStart - MIN_PROGRESS_DEG;
                boolean targetMoved = Math.abs(targetMovedDeg) > TARGET_MOVED_DEG;
                if (closedIn || targetMoved) {
                    startFullPowerWindow(absError);
                } else {
                    trip("full power but the error did not shrink");
                }
            }
        }
    }

    private void startFullPowerWindow(double absError) {
        fullPowerTimer.reset();
        errorAtFullPowerStart = absError;
        targetMovedDeg = 0;
    }

    /**
     * The stuck check. Takes the power the controller wants and
     * returns the power to send. Three steps, like FireControl:
     *
     * WATCH: if the turret pushes the same way, at KS or more, for STUCK_WATCH_MS and the
     *   angle doesn't move more than STUCK_ANGLE_DEG, go to TEST. Pushing at KS should turn
     *   it, since KS is just under the power that does.
     * TEST: push harder, TEST_RAMP_PER_SEC more each second, up to TEST_POWER. If the angle
     *   moves, it was only friction: back to WATCH (the push even helped it to the target).
     *   If it still hasn't moved after TEST_HOLD_MS at TEST_POWER, the reading can't be
     *   trusted (encoder frozen or unplugged) or the turret is held: the test fails.
     * REST: power off for REST_MS, then WATCH again. FAILED_TESTS_TO_LATCH failed tests in
     *   a row turn the turret off until the OpMode restarts. Any real movement resets the count.
     *
     * The test only runs while the controller still wants that push: if the target moves
     * so the push drops under the line or turns around, it goes back to WATCH.
     *
     * Under the line, WATCH also cuts the push to 0 once the angle has stood still
     * (cutUnderKs below).
     */
    private double checkStuck(double wanted) {
        // Like KS itself, both of these are scaled for battery voltage.
        double line = Math.max(KS, STUCK_MIN_POWER) * voltage.compensation();
        double testPower = Math.min(Math.max(TEST_POWER, TEST_KS_TIMES * KS) * voltage.compensation(), MAX_POWER);
        boolean pushing = Math.abs(wanted) >= line;
        boolean sameWay = Math.signum(wanted) == pushSign;
        boolean moved = Math.abs(Angles.wrapDegrees(angleDeg - angleAtPushStart)) > STUCK_ANGLE_DEG;

        switch (stuckStep) {
            case WATCH:
                if (!pushing) {
                    watching = false;
                    return cutUnderKs(wanted);
                }
                watchingStill = false;
                if (!watching || !sameWay || moved) {
                    if (watching && moved) failedTests = 0;
                    startWatching(wanted);
                } else if (stuckTimer.milliseconds() >= STUCK_WATCH_MS) {
                    stuckStep = StuckStep.TEST;
                    testStartPower = Math.abs(wanted);
                    stuckTimer.reset();
                }
                return wanted;

            case TEST:
                if (!pushing || !sameWay) {
                    stuckStep = StuckStep.WATCH;
                    watching = false;
                    return wanted;
                }
                if (moved) {
                    failedTests = 0;
                    stuckStep = StuckStep.WATCH;
                    startWatching(wanted);
                    return wanted;
                }
                double seconds = stuckTimer.seconds();
                double push = Math.min(testStartPower + TEST_RAMP_PER_SEC * seconds, testPower);
                double secondsToTestPower = Math.max(testPower - testStartPower, 0) / TEST_RAMP_PER_SEC;
                if (seconds >= secondsToTestPower + TEST_HOLD_MS / 1000) {
                    failedTests++;
                    if (failedTests >= FAILED_TESTS_TO_LATCH) {
                        trip("pushed up to TEST_POWER " + failedTests + " times and the angle never moved (encoder frozen or unplugged, or turret jammed)");
                    }
                    stuckStep = StuckStep.REST;
                    stuckTimer.reset();
                    return 0;
                }
                return pushSign * Math.max(Math.abs(wanted), push);

            default: // REST
                if (stuckTimer.milliseconds() >= REST_MS) {
                    stuckStep = StuckStep.WATCH;
                    watching = false;
                }
                return 0;
        }
    }

    /**
     * For a push under the stuck line (under KS). KS is just under the power that starts the
     * turret from standing still, so a turret at rest stays at rest with this push or without
     * it. A turret that is already moving needs less (moving friction is lower), so if the
     * encoder froze mid-move, this push would keep it creeping and nothing would see it. So
     * once the angle hasn't moved more than STILL_ANGLE_DEG for STUCK_WATCH_MS, send 0.
     */
    private double cutUnderKs(double wanted) {
        boolean moved = Math.abs(Angles.wrapDegrees(angleDeg - angleAtStillStart)) > STILL_ANGLE_DEG;
        if (!watchingStill || moved) {
            watchingStill = true;
            angleAtStillStart = angleDeg;
            stillTimer.reset();
        }
        return stillTimer.milliseconds() >= STUCK_WATCH_MS ? 0 : wanted;
    }

    private void startWatching(double wanted) {
        watching = true;
        pushSign = Math.signum(wanted);
        angleAtPushStart = angleDeg;
        stuckTimer.reset();
    }

    private void trip(String reason) {
        watchdogTripped = true;
        tripReason = reason;
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Turret angle", "%.1f -> %.1f (trim %+.1f)", angleDeg, targetDeg + trimDeg, trimDeg);
        telemetry.addData("Turret error / power", "%.1f / %.2f %s", errorDeg(), power, closeGains ? "close" : "far");
        // The controller's parts, at 12 V (before the voltage compensation, the clip and the safety checks).
        telemetry.addData("Turret P / I / D / F / KS", "%.3f / %.3f / %.3f / %.3f / %.3f",
                pidf.lastP(), pidf.lastI(), pidf.lastD(), pidf.lastF(), staticPush);
        if (watchdogTripped) {
            telemetry.addData("TURRET OFF", "TRIPPED: " + tripReason + ". Turret is off. Check the encoder wiring and the two REVERSED flags, then restart the OpMode.");
        } else if (stuckStep != StuckStep.WATCH || failedTests > 0) {
            telemetry.addData("Turret stuck check", "%s, failed tests %d of %d", stuckStep, failedTests, FAILED_TESTS_TO_LATCH);
        }
    }
}
