package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.robot.hardware.MotorSetup;
import org.firstinspires.ftc.teamcode.robot.hardware.CachedMotor;
import org.firstinspires.ftc.teamcode.robot.hardware.HardwareNames;
import org.firstinspires.ftc.teamcode.robot.hardware.VoltageCache;
import org.firstinspires.ftc.teamcode.util.PIDF;

/**
 * One motor ("shooter") on the flywheel, with its encoder for the speed. The hood
 * is fixed, so RPM is the only thing that changes how far a ball goes.
 *
 * Control is GNCE Ditto's (their final Shooter.java, linked below): a feedforward of kV x target,
 * the power the wheel needs at that speed, plus a strong kP x error, scaled for battery voltage.
 * Unlike Ditto, the power never goes below MIN_POWER (-0.2 since Dec 12 2026, a light brake;
 * it was 0, coasting only). Driving it backward at full power at 3750 RPM draws about 15 A (the
 * battery's 12 V plus the motor's own 7.3 V across 1.3 ohms), more than a stalled motor, and
 * burns the wheel's energy as heat. Their kV and kP were per encoder tick/s; ours are per RPM
 * (1 RPM = 28 / 60 ticks/s on this motor), so kV 0.000388 became 0.000181 and kP 0.015 became 0.007.
 * They ran no kF, kI or kD; ours are still there, at 0, for a wheel that needs them:
 * power = kF + kV * target + kP * error + kI * integral + kD part + kA * how fast the target changes.
 * kF is the same small push at any target, to get past friction. kV * target is the
 * power the wheel usually needs at that speed (about 0.5 at 3000 RPM), given before any
 * error builds up. kP reacts to the error right now, and the integral adds up what is
 * left over time, so kI clears a small steady miss. The kD part brakes when the wheel speeds up fast, so
 * it doesn't overshoot. The kA part pushes the wheel along while the target changes as
 * the robot drives closer or farther, so it doesn't lag behind. It is 0 when the target
 * holds still, so it never biases a shot. It is GNCE Ditto's
 * FLYWHEEL_ACCEL_KFF: https://github.com/GNCE/DECODEv2-Ditto/blob/c78b5268930d55c6d5a59c23922d9a8baf9f96e6/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/config/subsystems/Shooter.java
 * No boost: kP alone reaches full power about 120 RPM under target (kF + kV x target is about
 * 0.68 at 3200, and 0.0026 x 120 adds the other 0.32), so a separate full-power mode far under target
 * changed nothing.
 *
 * Call readSensors() at the start of each loop (after the bulk-read clear) and
 * update() at the end. That way atSpeed() and rpm() are this loop's values when
 * the loop decides whether to fire, not last loop's.
 *
 * With LOG on, update() also records one row per loop into a ShooterLog (target, RPM, the
 * power sent, battery volts, feeding). saveLog() writes it to /sdcard/FIRST/shooterlogs/ at
 * the end of the OpMode, for tools/shooter_tune.py to fit the gains (TUNING_GUIDE step 6).
 */
@Configurable
public class Shooter {
    // The motor stays FORWARD in the SDK. REVERSED flips the sign when power is written, so it
    // takes effect live. (The SDK's setDirection would also flip the encoder reading, which is why it isn't used.)
    // TODO(6): Shooter Test, hold Square at low power: the wheel must turn the shooting direction. false since Dec 11 2026 (the new shooter turned the wrong way with true).
    public static boolean REVERSED = false;
    // TODO(6): RPM must read positive while shooting. The code doesn't tie it to REVERSED, but with the encoder on this motor's port the two must be equal.
    public static boolean ENCODER_REVERSED = false;

    /** Fixed friction push, the same at any target (only while the target is above 0). Ditto: none. */
    // Measured Dec 10 2026 after the shooter rebuild (Shooter Tune over the tune link: the power it took to hold 2500, 3000, 3450, 3750 and 4100 RPM for 9 s each, as one straight line): 0.1085.
    // Measured Dec 10 2026 (tune link autotune, staircase 0.3 to 0.8 and a coast-down, wheel fit G 421.1 RPM/V, c 528 RPM, tau 2.9 s): 0.10458.
    // Measured Dec 12 2026 with the copper tape (tune link autotune, staircase 0.3 to 1.0 and a coast-down, wheel fit G 462.6 RPM/V, c 580 RPM, tau 1.225 s, delay 40 ms, fit error 29 RPM): 0.10451.
    public static double KF = 0.10451;
    // TODO(6): Shooter Test, KP at 0: set KV so the wheel settles just under target at 2000, 3500 and 5000 RPM ("Shooter parts" F is this part). Then put KP back.
    /**
     * Power per RPM of target: the power the wheel needs at that speed. Ditto's 0.000388 per tick/s
     * is 0.000181 per RPM (full power at about 5500 RPM). A bare 6000 RPM motor alone would need
     * about 1 / 6000; the flywheel's load needs a bit more.
     */
    // Measured Dec 10 2026, same holds: 0.0001817 (holding 3450 takes 0.73 power at 12 V; full power reaches about 4350 RPM at 12.3 V).
    // Measured Dec 10 2026 (same autotune): 0.0001979. With it the wheel settles on target (+3 RPM) instead of 34 RPM under.
    // Measured Dec 12 2026 (same autotune, the first staircase up to full power: 4261 RPM at 0.85, 5057 at 1.00): 0.0001802. Each staircase step sits within 91 RPM of the line.
    public static double KV = 0.0001802;
    // TODO(6): Raise until it gets back fast after a ball; lower if the power jumps around a lot at a steady target.
    /** Power per RPM of error. Ditto's 0.015 per tick/s = 0.007 per RPM: full power at about 140 RPM short. */
    // Dec 10 2026, same run: 0.0038 to 0.0045 all beat 0.007 (half the power chatter); the reading is about 0.1 s late, which is what limits it.
    // Measured Dec 10 2026 after the rebuild (steps 2500, 3200, 3750 with 6 s holds): 0.003 gets to a new target as fast as 0.0045 with a third less power swing; 0.007 overshot 100 RPM, 0.0018 was slower.
    // Measured Dec 10 2026 (same autotune, steps 2500, 3200, 3750, 3200, 2500): 0.00354 scored best of 0.00296 to 0.00709; 0.00709 had twice the power chatter.
    // Measured Dec 12 2026 (same autotune, steps 2500, 3200, 3750, 3200, 2500): 0.00260 scored best of 0.00182 to 0.00365 and beat the old 0.00354 with the old KV (overshoot 29 RPM, not 57; rise 0.78 s, not 0.85; steady error 9 RPM, not 20).
    public static double KP = 0.00260;
    // TODO(6): Only if it still settles off target after KV and KP: raise a little until it reaches target.
    /** Power per RPM-second of built-up error. Ditto: none. */
    public static double KI = 0;
    /**
     * Least power the controller may give. 0: over target the wheel coasts, the battery gives
     * nothing. Below 0 drives the wheel backward to slow it (Ditto: -1), up to about 15 A at -1.
     * With these gains the power only goes below 0 when the wheel is more than about 250 RPM over
     * target, so it brakes after a big drop in target and never during a burst.
     */
    // Measured Dec 12 2026 (Shooter Tune over the tune link, target 3925 to 3100, twice each): 0 took 2.2 s to come within 30 RPM, -0.2 took 0.6 s with the same lowest reading (3086) and the battery down 0.15 V at most. -0.5 and -1 were no faster (the sliding target keeps the power above about -0.4) and dipped to 3043.
    public static double MIN_POWER = -0.2;
    // TODO(6): Leave at 0 unless it overshoots after KV, KP and KI are tuned, and then only up to about 0.0002.
    /**
     * Power per RPM-per-second the wheel speeds up (brakes the climb). Keep it 0 or tiny. The RPM
     * reading moves in steps of 43, so one step in one loop reads as thousands of RPM per second.
     * With 0.008, every step down gave the wheel full power, but the motor can't brake (power
     * stops at 0), so each step up only let it coast. The wheel climbed until kP was big enough to
     * drown those kicks: it sat about 400 RPM above target.
     */
    public static double KD = 0;
    // TODO(6): Only with KD on: raise (smoother) if the D part jumps around.
    /** Smoothing for the wheel's acceleration in the D part: 0 = none, closer to 1 = smoother but later. */
    public static double D_FILTER = 0.7;
    // TODO(11): Main TeleOp: drive straight toward and away from the HIVE while watching Shooter RPM. Raise from 0 until the wheel keeps up with the target without overshooting it.
    /** Power per RPM-per-second that the target changes. */
    public static double KA = 0;
    // TODO(11): Raise (smoother) if the kA part jumps around; lower if it reacts too late.
    /** Smoothing for the target-change estimate: 0 = none, closer to 1 = smoother but later (same as the turret's filters). */
    public static double TARGET_RATE_FILTER = 0.7;
    // TODO(11): With KA on, drive full speed straight at the HIVE and watch "target changing" in telemetry. Set this a little above the biggest number you see.
    /** Limit on the target-change estimate, in RPM per second. */
    public static double MAX_TARGET_RATE = 8000;

    // TODO(6): Largest RPM error that still scores at mid range. Not under 90: the RPM reading moves in steps of about 43.
    /**
     * The shot is allowed when the wheel is within this many RPM of target. At least 2 steps of
     * the RPM reading (2 x 43 = 86, see TICKS_PER_REV), so one step of reading noise can't flip
     * atSpeed() on and off. FireControl.READY_HOLD_MS then makes it hold before a burst starts.
     */
    public static double RPM_TOLERANCE = 90;

    // TODO(6): Shooter Test: drop TARGET_RPM by 500 and watch the RPM come down. Lower (gentler) if it dips under the new target; raise if the wheel gets there long before "At speed" turns true.
    /**
     * After the target drops, the controller's target slides down at most this fast, RPM per
     * second, so the wheel eases down instead of the power cutting out at once. A rise is taken at
     * once. atSpeed() always checks the true target, never the sliding one, so nothing fires while
     * the wheel is still above the RPM the shot needs. 0 or less: no slide.
     */
    // Measured Dec 12 2026 (same autotune's coast-down, 5100 to 3214 RPM): with no power the wheel loses 0.046 x RPM + 190 RPM/s, 328 RPM/s at 3000. With MIN_POWER -0.2 it comes down about 1400 RPM/s, still under 3000, so this slide is not what limits it.
    public static double RAMP_DOWN_RPM_PER_SEC = 3000;

    /**
     * A reading that jumps more than this many RPM in one loop is a glitch until it has lasted
     * GLITCH_HOLD_MS: the last good reading is used meanwhile. Measured Dec 10 2026: with no ball
     * near the wheel the reading jumped 200 to 450 RPM, up or down, for one 50 ms hub sample and
     * came back, and each jump sent the power to 0 or to full. A ball takes the reading down in
     * steps of 43 to 86 a loop, so it passes. 0 = no filter.
     */
    public static double GLITCH_RPM = 150;
    /** How long a jump must last before it is believed. The hub's speed covers its last 50 ms. */
    public static double GLITCH_HOLD_MS = 60;

    /**
     * Record every loop for tools/shooter_tune.py (ShooterLog). Recording only fills memory made
     * at construction; the file is written once, at the end of the OpMode, on its own thread.
     */
    public static boolean LOG = true;

    // Runaway watchdog. With the encoder unplugged (RPM reads 0) or ENCODER_REVERSED wrong
    // (RPM reads negative), the controller thinks the wheel is stuck and holds full power forever.
    // If the power stays above WATCHDOG_POWER for WATCHDOG_MS while the signed RPM is below
    // WATCHDOG_MIN_RPM, the shooter turns off until the OpMode restarts. The RPM is signed on
    // purpose: a wrong sign reads large negative RPM, which an absolute value would miss.
    // A normal spin-up passes 100 RPM well inside 500 ms, so it never trips.
    public static double WATCHDOG_POWER = 0.5;
    // TODO(6): Only if the watchdog trips on a normal spin-up: raise this, or lower WATCHDOG_MIN_RPM.
    public static double WATCHDOG_MS = 500;
    public static double WATCHDOG_MIN_RPM = 100;

    // Encoder counts per turn of a bare goBILDA 6000 RPM motor. Every RPM in the code is the motor's.
    // Since the Dec 10 2026 rebuild the wheel turns at 80/83 of it (20:20 belt, then 80:83; ROBOT.md),
    // so 3450 here is about 3325 at the wheel. The shot tables are measured in motor RPM, so no ratio is applied.
    // getVelocity() is ticks per second over the hub's last 50 ms, so it moves in steps of
    // 20 ticks/s: 20 * 60 / 28 = about 43 RPM per step. Full speed is 2800 ticks/s, far under
    // 32767, where the hub's 16-bit velocity would wrap around.
    public static final double TICKS_PER_REV = 28;
    // Finer than the 0.01 default. 0.01 power is about 60 RPM of wheel speed, so small
    // gain edits in Panels would look dead.
    private static final double MIN_POWER_CHANGE = 0.002;
    // A target change bigger than this in one loop is a jump (spin-up from 0, shoot to pass),
    // not the robot driving, so it doesn't feed the kA estimate. Trim changes are left out too.
    private static final double TARGET_JUMP_RPM = 200;
    // A long loop (a hiccup) would add a big chunk to the integral at once.
    private static final double MAX_INTEGRAL_DT = 0.1;

    private final CachedMotor motor;
    private final DcMotorEx encoderMotor;
    private final VoltageCache voltage;
    private final ElapsedTime runawayFor = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime jumpFor = new ElapsedTime();
    private boolean jumping = false;

    private double targetRpm = 0;
    // The target the controller follows: equal to the true target, except after the true target
    // drops, when it slides down at RAMP_DOWN_RPM_PER_SEC. 0 while the wheel is off.
    private double sentRpm = 0;
    private double trimRpm = 0;
    private double rpm = 0;
    private double power = 0;
    private double lastTarget = 0;
    private double targetRate = 0;
    private double integral = 0;
    private double lastRpm = 0;
    private double acceleration = 0;
    private double partF = 0, partP = 0, partI = 0, partD = 0;
    private boolean openLoop = false;
    private double openPower = 0;
    private boolean wasRunaway = false;
    private boolean watchdogTripped = false;

    private final ShooterLog log = new ShooterLog();
    private final ElapsedTime logClock = new ElapsedTime();
    private boolean feeding = false;
    private int tunePhase = 0;
    // The last loop's power, shooting direction positive, and a clock from construction: TuneLink's stream row.
    private double lastOutput = 0;
    private final ElapsedTime streamClock = new ElapsedTime();

    public Shooter(HardwareMap hardwareMap, VoltageCache voltage) {
        this.voltage = voltage;
        encoderMotor = hardwareMap.get(DcMotorEx.class, HardwareNames.SHOOTER_MOTOR);
        encoderMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        // TODO(6): Shooter Test, wheel on: D-pad down once or twice and time the 100 to 200 RPM coast-down. Driving toward the HIVE and trimming down both lower the target, and atSpeed() holds off a burst until the wheel gets there. If that takes too long, tell the programmers to add braking or a small reverse power.
        MotorSetup.configure(encoderMotor, DcMotor.ZeroPowerBehavior.FLOAT, DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor = new CachedMotor(encoderMotor, MIN_POWER_CHANGE);
    }

    /** 0 stops the wheel. Trim is added on top of any non-zero target. Also ends an open-loop test. */
    public void setTargetRpm(double rpm) {
        openLoop = false;
        targetRpm = rpm;
    }

    /**
     * Test only: drives the motor directly, -1 to 1, with no closed loop. Positive pushes the
     * shooting direction once REVERSED is right. Stays in effect until setTargetRpm is called.
     */
    public void setTestPower(double power) {
        openLoop = true;
        openPower = Range.clip(power, -1, 1);
    }

    /** End of the OpMode: target 0 and power 0, written now. The wheel coasts down (FLOAT). */
    public void stop() {
        openLoop = false;
        targetRpm = 0;
        sentRpm = 0;
        integral = 0;
        power = 0;
        motor.setPower(0);
    }

    public void addTrim(double rpm) {
        trimRpm += rpm;
    }

    public void resetTrim() {
        trimRpm = 0;
    }

    /** Remote Tune: the trim set to exactly this, not added. */
    public void setTrim(double rpm) {
        trimRpm = rpm;
    }

    /** The RPM trim (driver 2's right stick, or Remote Tune), added to every target above 0. */
    public double trimRpm() {
        return trimRpm;
    }

    public double effectiveTargetRpm() {
        return targetRpm > 0 ? targetRpm + trimRpm : 0;
    }

    /** The target the controller is following now: the true target, or above it while sliding down to it. */
    public double sentRpm() {
        return sentRpm;
    }

    public double rpm() {
        return rpm;
    }

    public boolean atSpeed() {
        double target = effectiveTargetRpm();
        return target > 0 && Math.abs(rpm - target) < RPM_TOLERANCE;
    }

    /** For the log only: true while the rail pushes balls into the wheel. Set it every loop before update(). */
    public void setFeeding(boolean feeding) {
        this.feeding = feeding;
    }

    /** For the log only: Shooter Tune's phase (1 to 4). Every other OpMode leaves it at 0. */
    public void setLogPhase(int phase) {
        tunePhase = phase;
    }

    /**
     * This loop's row in ShooterLog's columns (ShooterLog.HEADER), for TuneLink's stream. Call it
     * after update(). The time is seconds since this Shooter was built, not the log's clock.
     */
    public void appendStreamRow(StringBuilder line) {
        ShooterLog.appendRow(line, streamClock.seconds(), openLoop ? 0 : effectiveTargetRpm(), sentRpm, rpm,
                lastOutput, voltage.get(), feeding ? 1 : 0, openLoop ? 1 : 0, tunePhase);
    }

    /** The rows recorded so far. */
    public ShooterLog log() {
        return log;
    }

    /**
     * Writes the log to /sdcard/FIRST/shooterlogs/ in the background (ShooterLog.saveInBackground),
     * once, at the end of the OpMode. Returns what it did, for telemetry. tag goes in the file name.
     */
    public String saveLog(String tag) {
        return log.saveInBackground(tag);
    }

    /** True once the runaway watchdog has shut the shooter off. It stays off until the OpMode restarts. */
    public boolean watchdogTripped() {
        return watchdogTripped;
    }

    /** Reads the wheel speed. Call it at the start of the loop, after the bulk-read clear, before anything uses rpm() or atSpeed(). */
    public void readSensors() {
        double ticksPerSecond = encoderMotor.getVelocity();
        double raw = (ENCODER_REVERSED ? -ticksPerSecond : ticksPerSecond) * 60 / TICKS_PER_REV;
        boolean jump = isJump(raw, rpm, GLITCH_RPM);
        if (jump && !jumping) jumpFor.reset();
        jumping = jump;
        rpm = withoutGlitch(raw, rpm, jump ? jumpFor.milliseconds() : 0, GLITCH_RPM, GLITCH_HOLD_MS);
    }

    /** True when the new reading is more than glitchRpm from the last one used. Never with glitchRpm 0 or a NaN. */
    static boolean isJump(double raw, double last, double glitchRpm) {
        return glitchRpm > 0 && Math.abs(raw - last) > glitchRpm;
    }

    /** The reading to use: the new one, or the last one while a jump is younger than holdMs. */
    static double withoutGlitch(double raw, double last, double jumpedForMs, double glitchRpm, double holdMs) {
        if (isJump(raw, last, glitchRpm) && jumpedForMs <= holdMs) return last;
        return raw;
    }

    /** Works out the motor power from the rpm that readSensors() read, and writes it. Call it at the end of the loop. */
    public void update() {
        double dt = loopTimer.seconds();
        loopTimer.reset();
        updateTargetRate(dt);
        updateAcceleration(dt);

        double output;
        if (openLoop) {
            output = openPower;
            wasRunaway = false;
            integral = 0;
            sentRpm = 0;
        } else {
            updateSentRpm(dt);
            if (sentRpm <= 0) {
                power = 0;
                integral = 0;
            } else {
                power = pidPower(sentRpm, dt);
            }
            checkWatchdog();
            output = power;
        }

        if (watchdogTripped) {
            integral = 0;
            power = 0;
            output = 0;
        }
        motor.setPower(REVERSED ? -output : output);
        lastOutput = output;
        if (LOG) record(output);
    }

    /** One row for the log: the power just sent, shooting direction positive. */
    private void record(double output) {
        if (log.size() == 0) {
            // The gains the run started with. The log's clock starts here too.
            logClock.reset();
            log.setSetting("KF", KF);
            log.setSetting("KV", KV);
            log.setSetting("KP", KP);
            log.setSetting("KI", KI);
            log.setSetting("KD", KD);
            log.setSetting("MIN_POWER", MIN_POWER);
            log.setSetting("RPM_TOLERANCE", RPM_TOLERANCE);
            log.setSetting("NOMINAL_VOLTS", VoltageCache.NOMINAL_VOLTS);
        }
        log.add(logClock.seconds(), openLoop ? 0 : effectiveTargetRpm(), sentRpm, rpm, output,
                voltage.get(), feeding, openLoop, tunePhase);
    }

    /** PID plus the feedforward (kF, kV) and kA, times voltage compensation, 0 to 1. Adds to the integral unless the power is already at a limit. */
    private double pidPower(double target, double dt) {
        double error = target - rpm;
        partF = KF + KV * target;
        partP = KP * error;
        partD = -KD * acceleration;
        double rest = (partF + partP + partD + KA * targetRate) * voltage.compensation();
        double low = Range.clip(MIN_POWER, -1, 0);
        // Anti-windup: while the power is already at a limit in the direction the error pushes, don't add up more.
        double before = rest + KI * integral * voltage.compensation();
        boolean atLimit = (before >= 1 && error > 0) || (before <= low && error < 0);
        if (!atLimit && dt > 0) integral += error * Math.min(dt, MAX_INTEGRAL_DT);
        // The I part alone stays within full power either way. It may go below 0, so it can
        // pull the wheel down when kF + kV ask for more power than the wheel needs.
        if (KI > 0) integral = Range.clip(integral, -1 / KI, 1 / KI);
        else integral = 0;
        partI = KI * integral;
        double result = rest + partI * voltage.compensation();
        // A bad Panels value (NaN) would stay in the integral for good, and never goes to the motor.
        if (Double.isNaN(integral)) integral = 0;
        if (Double.isNaN(result)) return 0;
        return Range.clip(result, low, 1);
    }

    /**
     * Moves sentRpm toward the true target: up at once, down at most RAMP_DOWN_RPM_PER_SEC.
     * Turning the wheel on starts from the speed it is coasting at, so a still-spinning wheel
     * slides down to the target instead of the power cutting out.
     */
    private void updateSentRpm(double dt) {
        double target = effectiveTargetRpm();
        if (target <= 0) {
            sentRpm = 0;
        } else if (sentRpm <= 0) {
            sentRpm = Math.max(target, rpm);
        } else if (target >= sentRpm || RAMP_DOWN_RPM_PER_SEC <= 0) {
            sentRpm = target;
        } else {
            sentRpm = Math.max(target, sentRpm - RAMP_DOWN_RPM_PER_SEC * Math.min(dt, MAX_INTEGRAL_DT));
        }
        if (Double.isNaN(sentRpm)) sentRpm = target;
    }

    /** How fast the wheel speeds up, smoothed, for the kD part. */
    private void updateAcceleration(double dt) {
        double raw = (dt > 0.001 && dt < 0.1) ? (rpm - lastRpm) / dt : 0;
        lastRpm = rpm;
        acceleration = PIDF.smooth(acceleration, raw, D_FILTER);
        if (Double.isNaN(acceleration)) acceleration = 0;
    }

    /** How fast the target RPM is changing, smoothed, for the kA part. Jumps and odd loop times count as no change. */
    private void updateTargetRate(double dt) {
        // Without the trim, like the turret: a trim change isn't the robot driving.
        double target = Math.max(targetRpm, 0);
        double step = target - lastTarget;
        lastTarget = target;
        double rawRate = 0;
        if (dt > 0.001 && dt < 0.1 && Math.abs(step) < TARGET_JUMP_RPM) {
            rawRate = Range.clip(step / dt, -MAX_TARGET_RATE, MAX_TARGET_RATE);
        }
        targetRate = PIDF.smooth(targetRate, rawRate, TARGET_RATE_FILTER);
        // A NaN from a bad Panels value would stay in targetRate for good.
        if (Double.isNaN(targetRate)) targetRate = 0;
    }

    /** Trips when the power stays high but the wheel does not turn forward. */
    private void checkWatchdog() {
        boolean runaway = power > WATCHDOG_POWER && rpm < WATCHDOG_MIN_RPM;
        // Start the clock when it begins, not at construction, so a slow init can't trip it.
        if (runaway && !wasRunaway) runawayFor.reset();
        wasRunaway = runaway;
        if (runaway && runawayFor.milliseconds() > WATCHDOG_MS) watchdogTripped = true;
    }

    public void addTelemetry(Telemetry telemetry) {
        if (sentRpm > effectiveTargetRpm() + 1) {
            telemetry.addData("Shooter RPM", "%.0f / %.0f (trim %+.0f), sliding down, now %.0f", rpm, effectiveTargetRpm(), trimRpm, sentRpm);
        } else {
            telemetry.addData("Shooter RPM", "%.0f / %.0f (trim %+.0f)", rpm, effectiveTargetRpm(), trimRpm);
        }
        if (!openLoop && power > 0.3 && rpm < -WATCHDOG_MIN_RPM) {
            telemetry.addLine("!! Shooter RPM reads negative while it pushes: flip ENCODER_REVERSED (Panels, Shooter).");
        }
        if (openLoop) {
            telemetry.addData("Shooter power", "open-loop test, %.2f", openPower);
        } else {
            telemetry.addData("Shooter power", "%.2f (target changing %+.0f rpm/s)", power, targetRate);
            telemetry.addData("Shooter parts", "F %.2f  P %.2f  I %.2f  D %.2f", partF, partP, partI, partD);
        }
        if (LOG && log.isFull()) {
            telemetry.addLine("Shooter log full (" + log.size() + " rows): no longer recording.");
        }
        if (watchdogTripped) {
            telemetry.addData("SHOOTER OFF", "Power was over %.2f for %.0f ms but RPM stayed under %.0f. "
                    + "Check the encoder cable and ENCODER_REVERSED, then restart the OpMode.",
                    WATCHDOG_POWER, WATCHDOG_MS, WATCHDOG_MIN_RPM);
        }
    }
}
