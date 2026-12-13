package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.robot.hardware.MotorSetup;
import org.firstinspires.ftc.teamcode.robot.hardware.CachedMotor;
import org.firstinspires.ftc.teamcode.robot.hardware.HardwareNames;
import org.firstinspires.ftc.teamcode.robot.hardware.VoltageCache;

/**
 * The two transfer motors, which do different jobs.
 *
 * "transfer" drives the shooter end of the rail (slots 1-2); Intake drives the intake end.
 * Positive power moves balls toward the shooter. Collecting, it runs until a ball reaches
 * slot 1, keeps going SEAT_MS to seat it, then sits at 0 (no holding or backward power).
 *
 * "transfer2" is the gate between slot 1 and the shooter. It runs
 * forward at TRANSFER2_SHOOT_POWER only while feeding a shot (feed()). Every other time
 * after Start (collect, reverse, stop) it runs backward at TRANSFER2_IDLE_POWER, so a
 * ball at slot 1 can't creep into the wheel. off() stops both, for the end of the OpMode.
 *
 * transfer2 can also run closed loop, like the shooter (T2_CLOSED_LOOP, off until tuned): feed()
 * then holds it at T2_SHOOT_RPM with VelocityLoop (kF + kV x target + kP x error + kI), so a ball
 * enters a wheel that is already up to speed, and the rail waits for it (T2_WAIT_FOR_SPEED, at most
 * T2_WAIT_MAX_MS). Its speed is read from the transfer2 motor's encoder (a goBILDA 6000 RPM motor, 1:1,
 * 28 counts per turn, 72 mm wheel). A dead or backward encoder (power high, RPM under 100 for
 * T2_WATCHDOG_MS) drops it back to open loop at TRANSFER2_SHOOT_POWER until the OpMode restarts.
 * The backward hold (TRANSFER2_IDLE_POWER) is always open loop.
 *
 * No update(): each method writes the motors right away, and the closed loop works out its power
 * when feed() is called (once per loop). Nothing writes during INIT.
 */
@Configurable
public class Transfer {
    // TODO(3): Storage Test, Cross on: the transfer must move balls toward the shooter.
    public static boolean REVERSED = false;
    // transfer2 is mounted the other way: reversed (checked on the robot, Dec 2026).
    public static boolean REVERSED_2 = true;

    // TODO(3): Lower it if balls jam or bounce.
    /** Collecting power. Feeding a shot uses ShotTables.SHOT_FEED_POWER / PASS_FEED_POWER instead (0.6). */
    public static double COLLECT_POWER = 0.5;
    // TODO(3): Storage Test: the shortest time that leaves the first ball seated at slot 1. Lower it if the ball gets pushed into transfer2.
    /** After the slot 1 beam first sees a ball, the transfer keeps collecting this long (ms), then holds 0. */
    // 0 since Dec 11 2026: the transfer stops the loop the slot 1 beam sees the ball.
    public static double SEAT_MS = 0;
    // TODO(3): Storage Test, hold Circle with balls loaded: lower it (toward 0) along with Intake.REVERSE_POWER if balls fly out of the intake.
    /** Unjam power, negative: balls move away from the shooter. */
    public static double REVERSE_POWER = -1.0;

    // TODO(3): Shooter Test, wheel on, hold RB with balls loaded: every ball must go into the wheel. Lower it only if balls bounce off the wheel.
    /** transfer2 while feeding a shot: pushes the ball at slot 1 into the shooter. 0.8 since Dec 12 2026, was 1.0 (the user's call). */
    public static double TRANSFER2_SHOOT_POWER = 0.8;
    // TODO(3): Storage Test, balls loaded, not shooting: the least backward power (toward 0) that keeps the ball at slot 1 out of the wheel without fighting the transfer.
    /** transfer2 at every other time after Start, negative: holds balls back from the shooter. */
    public static double TRANSFER2_IDLE_POWER = -0.3;

    // TODO(6): Shooter Test, hold Cross (transfer2 alone, no balls): tune KF, KV, KP like the shooter until RPM sits on T2_SHOOT_RPM. Then turn this on.
    /** false: feed() runs transfer2 open loop at TRANSFER2_SHOOT_POWER, as always. true: closed loop at T2_SHOOT_RPM. */
    public static boolean T2_CLOSED_LOOP = false;
    // TODO(6): The RPM transfer2 should hold while feeding a shot: with balls loaded, the highest speed that still feeds them cleanly into the wheel.
    /** transfer2's speed while feeding a shot (closed loop). Measured Dec 13 2026, no balls: 0.9 power reaches only 2816 RPM, so 2300 (about what the old open-loop 0.8 gives) leaves room to catch up. Never set it past about 2800. */
    public static double T2_SHOOT_RPM = 2300;
    // TODO(6): Hold Cross in Shooter Test with T2_KP at 0: set T2_KV so RPM settles just under T2_SHOOT_RPM, then T2_KF for the friction part.
    /** Fixed push at any target above 0. From the Dec 13 2026 autotune (no balls). */
    public static double T2_KF = 0.2687;
    /** Power per RPM of target. From the Dec 13 2026 autotune (no balls). */
    public static double T2_KV = 0.000234;
    // TODO(6): Raise until it gets back to speed fast after a ball; lower if the power jumps around.
    /** Power per RPM of error. A rule of thumb from the autotune's lag (0.34 s), not tuned by hand yet. */
    public static double T2_KP = 0.0004;
    // TODO(6): Only if it still settles off target after KV and KP.
    /** Power per RPM-second of built-up error. */
    public static double T2_KI = 0;
    /** Within this many RPM of T2_SHOOT_RPM counts as up to speed. The RPM reading moves in steps of about 43. */
    public static double T2_RPM_TOLERANCE = 150;
    /** Closed loop: the rail (transfer) waits while transfer2 is not up to speed, so balls enter a spinning wheel. */
    public static boolean T2_WAIT_FOR_SPEED = true;
    /** The longest that wait lasts, ms, so a wheel that never gets there can't stop a shot. */
    public static double T2_WAIT_MAX_MS = 400;
    /** Flip if transfer2's RPM reads negative while it pushes forward. It already follows REVERSED_2. */
    public static boolean T2_ENCODER_REVERSED = false;
    /** Power over 0.5 with the RPM under 100 for this long (ms) means a dead or backward encoder: closed loop is dropped until restart. */
    public static double T2_WATCHDOG_MS = 500;
    /** Counts per turn of a bare goBILDA 6000 RPM motor. Every transfer2 RPM in the code is the motor's (1:1, so the wheel's too). */
    public static final double T2_TICKS_PER_REV = 28;
    private static final double MAX_DT = 0.1;

    private final CachedMotor motor;
    private final CachedMotor motor2;
    private final DcMotorEx encoder2;
    private final VoltageCache voltage;
    private final VelocityLoop loop2 = new VelocityLoop();
    private final ElapsedTime loop2Timer = new ElapsedTime();
    private final ElapsedTime gateTimer = new ElapsedTime();
    private final ElapsedTime runawayTimer = new ElapsedTime();
    private boolean closedFeeding = false;
    private boolean wasRunaway = false;
    private boolean encoderFault = false;
    private double rpm2 = 0;
    private double target2 = 0;
    private double power2Out = 0;
    private String state = "stopped";
    private boolean shooting = false;
    /** Time since the slot 1 beam first saw the ball that is there now. */
    private final ElapsedTime sinceSlot1 = new ElapsedTime();
    private boolean slot1Seen = false;

    public Transfer(HardwareMap hardwareMap) {
        this(hardwareMap, null);
    }

    /** With the battery reading, so the closed loop's power is the same at any voltage. */
    public Transfer(HardwareMap hardwareMap, VoltageCache voltage) {
        this.voltage = voltage;
        motor = new CachedMotor(motor(hardwareMap, HardwareNames.TRANSFER_MOTOR));
        encoder2 = motor(hardwareMap, HardwareNames.TRANSFER_2_MOTOR);
        motor2 = new CachedMotor(encoder2);
    }

    private static DcMotorEx motor(HardwareMap hardwareMap, String name) {
        DcMotorEx m = hardwareMap.get(DcMotorEx.class, name);
        m.setDirection(DcMotorSimple.Direction.FORWARD);
        // Float: at 0 power the transfer coasts to a stop instead of braking.
        MotorSetup.configure(m, DcMotor.ZeroPowerBehavior.FLOAT, DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        return m;
    }

    /** Both motors stay FORWARD. The REVERSED flags are applied here, so flipping one in Panels works live. */
    private void setPowers(double power, double power2) {
        // Open loop: the closed loop starts over the next time it runs.
        loop2.reset();
        wasRunaway = false;
        closedFeeding = false;
        target2 = 0;
        power2Out = power2;
        motor.setPower(REVERSED ? -power : power);
        motor2.setPower(REVERSED_2 ? -power2 : power2);
    }

    /** Same, with transfer2's power already worked out by the closed loop. */
    private void setPowersClosed(double power, double power2) {
        power2Out = power2;
        motor.setPower(REVERSED ? -power : power);
        motor2.setPower(REVERSED_2 ? -power2 : power2);
    }

    /** The power last sent to transfer2, toward the shooter positive (closed loop: what the loop worked out). */
    public double power2() {
        return power2Out;
    }

    /** The RPM the closed loop is aiming for now, 0 in open loop. */
    public double target2() {
        return target2;
    }

    /** transfer2's speed, toward the shooter positive: counts per second from the hub, over the last 50 ms. */
    public double rpm2() {
        double ticksPerSecond = encoder2.getVelocity();
        double sign = (REVERSED_2 ? -1 : 1) * (T2_ENCODER_REVERSED ? -1 : 1);
        rpm2 = sign * ticksPerSecond * 60 / T2_TICKS_PER_REV;
        return rpm2;
    }

    /** One step of the closed loop toward targetRpm: reads the speed, returns the power, and watches for a dead encoder. */
    private double closedPower2(double targetRpm) {
        double dt = Math.min(loop2Timer.seconds(), MAX_DT);
        loop2Timer.reset();
        double rpm = rpm2();
        double compensation = voltage != null ? voltage.compensation() : 1;
        double power = loop2.power(targetRpm, rpm, dt, compensation, T2_KF, T2_KV, T2_KP, T2_KI);
        boolean runaway = power > 0.5 && rpm < 100;
        if (runaway && !wasRunaway) runawayTimer.reset();
        wasRunaway = runaway;
        if (runaway && runawayTimer.milliseconds() > T2_WATCHDOG_MS) encoderFault = true;
        target2 = targetRpm;
        return power;
    }

    /**
     * Collecting: COLLECT_POWER until the slot 1 beam sees a ball and for SEAT_MS after, then 0.
     * The intake packs the other balls in behind it. transfer2 holds them back.
     */
    public void collect(boolean slot1Occupied) {
        if (!slot1Occupied) {
            slot1Seen = false;
        } else if (!slot1Seen) {
            slot1Seen = true;
            sinceSlot1.reset();
        }
        boolean seating = slot1Occupied && sinceSlot1.milliseconds() < SEAT_MS;
        setPowers(collectPower(slot1Occupied, seating), TRANSFER2_IDLE_POWER);
        state = !slot1Occupied ? "collecting" : seating ? "seating the first ball" : "ball at slot 1, stopped";
        shooting = false;
    }

    static double collectPower(boolean slot1Occupied, boolean seating) {
        return !slot1Occupied || seating ? COLLECT_POWER : 0;
    }

    /** Feed a shot: the transfer at this power, transfer2 forward at TRANSFER2_SHOOT_POWER into the shooter. */
    public void feed(double power) {
        if (T2_CLOSED_LOOP && !encoderFault) {
            feedClosed(power);
            return;
        }
        setPowers(power, TRANSFER2_SHOOT_POWER);
        // The ball left at slot 1 afterwards gets seated again.
        slot1Seen = false;
        state = "feeding";
        shooting = true;
    }

    /** Closed-loop feed: transfer2 held at T2_SHOOT_RPM, the transfer waiting until it is there (or T2_WAIT_MAX_MS passes). */
    private void feedClosed(double power) {
        if (!closedFeeding) gateTimer.reset();
        double power2 = closedPower2(T2_SHOOT_RPM);
        boolean atSpeed = Math.abs(rpm2 - T2_SHOOT_RPM) < T2_RPM_TOLERANCE;
        boolean waiting = T2_WAIT_FOR_SPEED && !atSpeed && gateTimer.milliseconds() < T2_WAIT_MAX_MS;
        setPowersClosed(waiting ? 0 : power, power2);
        closedFeeding = true;
        slot1Seen = false;
        state = waiting ? "feeding, waiting for transfer2" : "feeding, transfer2 closed loop";
        shooting = true;
    }

    /** Test OpModes only: transfer2 closed loop at T2_SHOOT_RPM, the transfer at this power (0 spins transfer2 alone, for tuning). */
    public void setTestRpm(double power) {
        setTestRpm(power, T2_SHOOT_RPM);
    }

    /** Same, at the RPM given (Remote Tune's rail seam). */
    public void setTestRpm(double power, double rpm) {
        double power2 = encoderFault ? 0 : closedPower2(rpm);
        setPowersClosed(power, power2);
        slot1Seen = false;
        state = "test, transfer2 closed loop";
        shooting = power2 > 0;
    }

    /**
     * Robot's pulse when storage turns full: both motors at the powers given, for a moment, to press
     * the balls together. Positive moves balls toward the shooter.
     */
    public void compress(double power, double power2) {
        setPowers(power, power2);
        slot1Seen = false;
        state = "compressing";
        shooting = false;
    }

    /**
     * Test OpModes only: both motors at the powers given (Shooter Test's separate Panels powers).
     * Positive moves balls toward the shooter. Counts as shooting while transfer2 pushes forward.
     */
    public void setTestPowers(double power, double power2) {
        setPowers(power, power2);
        slot1Seen = false;
        state = "test powers";
        shooting = power2 > 0;
    }

    /** Unjam: the transfer backward at REVERSE_POWER, transfer2 at its idle reverse. */
    public void reverse() {
        setPowers(REVERSE_POWER, TRANSFER2_IDLE_POWER);
        slot1Seen = false;
        state = "reversing";
        shooting = false;
    }

    /** The transfer stops; transfer2 keeps its idle reverse so no ball creeps into the wheel. */
    public void stop() {
        setPowers(0, TRANSFER2_IDLE_POWER);
        state = "stopped";
        shooting = false;
    }

    /** Both motors at 0. Only for the end of the OpMode (Robot.stop()). */
    public void off() {
        setPowers(0, 0);
        state = "off";
        shooting = false;
    }

    public void addTelemetry(Telemetry telemetry) {
        String gate = shooting ? "shooting" : "off".equals(state) ? "off" : "holding back";
        telemetry.addData("Transfer", "%s, transfer2 %s", state, gate);
        telemetry.addData("Transfer2 RPM", target2 > 0 ? "%.0f / %.0f" : "%.0f (open loop)", rpm2(), target2);
        if (encoderFault) {
            telemetry.addLine("!! transfer2 closed loop is off: power was high but its RPM stayed under 100. Check its encoder cable and T2_ENCODER_REVERSED, then restart.");
        }
    }
}
