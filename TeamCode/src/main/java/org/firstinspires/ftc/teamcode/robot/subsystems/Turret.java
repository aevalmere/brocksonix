package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.robot.hardware.CachedServo;
import org.firstinspires.ftc.teamcode.robot.hardware.HardwareNames;
import org.firstinspires.ftc.teamcode.util.Angles;

/**
 * Turret on two positional servos (turret, turret2) that turn it together, the same
 * direction, so both always get the same position (plus TURRET2_OFFSET, to line them up).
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
 * An absolute encoder on the turret itself (turretEncoder, analog) says where it really is:
 * angleDeg() and onTarget() use that, not the command, so a turret that is still turning, or
 * that the servos can't push all the way, doesn't count as aimed. The servos aren't corrected
 * from it: they go to the position for the angle, and the encoder only checks they got there.
 *
 * Call readSensors() at the start of each loop (after the bulk-read clear) and update() at the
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
    // TODO(5): Turret Test, raw mode: turret only (TURRET2_ON false), note the angle; then turret2 only (TURRET1_ON false), move this until the angle matches.
    /** Added to turret2's position only, in servo units, so the two servos agree on the same angle. */
    public static double TURRET2_OFFSET = 0;
    // TODO(5): Turret Test, aiming mode: the farthest it may turn each way without hitting a stop or pulling wires. Keep both inside the servo's range, and no more than 360 apart (the encoder repeats every turn).
    /** Turret limits in degrees. Targets past them go one turn over if that fits, else to the nearest limit. */
    public static double MIN_DEG = -170;
    public static double MAX_DEG = 170;
    // TODO(5): Turret Test, raw mode: turn slowly through the whole travel. Use the highest clean volts before it drops to 0.
    /** Encoder output at a full turn. The ELC's top end is noisy; Meta-Infinity used 3.2 V. */
    public static double ENCODER_FULL_TURN_VOLTS = 3.2;
    // TODO(5): Same slow turn: the lowest clean volts just after it drops. Leave 0 if it reads 0.000 there.
    /** Encoder output just after it drops: the start of a turn, where ENCODER_FULL_TURN_VOLTS is the end. */
    public static double ENCODER_MIN_VOLTS = 0;
    // TODO(5): Turret Test, raw mode: point the shooter straight out the front and copy "Turret raw encoder deg" here (-141.2 was the old turret's).
    /**
     * Raw encoder angle (volts turned into 0 to 360, before ENCODER_REVERSED) with the shooter
     * straight out the front. It comes off before the flip, so flipping ENCODER_REVERSED doesn't
     * change it.
     */
    public static double ENCODER_ZERO_DEG = -141.2;
    // TODO(5): Turret Test: "Turret angle" must go up when the turret turns counter-clockwise (seen from above). It was true on the old turret.
    public static boolean ENCODER_REVERSED = true;

    // TODO(5): Largest aim error that still scores. Find it once the shooter works.
    public static double ON_TARGET_DEG = 3;

    private final CachedServo servo1;
    private final CachedServo servo2;
    // For cutting a servo's signal (Turret Test only); null if the servo can't.
    private final PwmControl pwm1;
    private final PwmControl pwm2;
    private final AnalogInput encoder;

    private double targetDeg = 0;
    private double trimDeg = 0;
    /** The angle sent to the servos last update(), inside the limits. */
    private double commandDeg;
    /** The encoder's angle, read in readSensors(). */
    private double angleDeg;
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
        encoder = hardwareMap.get(AnalogInput.class, HardwareNames.TURRET_ENCODER);
        // Reading isn't moving: start the command where the turret is, so the first move picks
        // the way round from there.
        angleDeg = unwrapped(readAngle());
        commandDeg = angleDeg;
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

    /** For setup only: send this servo position to both servos (turret2 with its offset). Pass null to go back to aiming. */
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

    /** The measured angle, from the encoder. */
    public double angleDeg() {
        return angleDeg;
    }

    /** Shortest way from the measured angle to the aim. */
    public double errorDeg() {
        return Angles.wrapDegrees(aimDeg() - angleDeg);
    }

    /** False while the aim is past the limits (canReach()), or the turret is still on its way. */
    public boolean onTarget() {
        return testPosition == null && canReach && Math.abs(errorDeg()) < ON_TARGET_DEG;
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

    /** Encoder volts, for setup. */
    public double encoderVolts() {
        return encoder.getVoltage();
    }

    /** The encoder's own angle, 0 to 360 over one turn of its output, before ENCODER_ZERO_DEG and ENCODER_REVERSED. */
    public double rawEncoderDeg() {
        double span = Math.max(ENCODER_FULL_TURN_VOLTS - ENCODER_MIN_VOLTS, 1e-6);
        return (encoder.getVoltage() - ENCODER_MIN_VOLTS) / span * 360;
    }

    // The zero comes off first, then the flip.
    private double readAngle() {
        double fromFront = rawEncoderDeg() - ENCODER_ZERO_DEG;
        return ENCODER_REVERSED ? -fromFront : fromFront;
    }

    /**
     * The encoder repeats every turn, so a reading is taken as the angle within half a turn of
     * the middle of the limits. The turret can't be anywhere else while MAX_DEG - MIN_DEG is at
     * most 360, and that also holds for limits past 180.
     */
    static double unwrapped(double degrees) {
        double middle = (MIN_DEG + MAX_DEG) / 2;
        return middle + Angles.wrapDegrees(degrees - middle);
    }

    /** Reads the turret angle. Call it at the start of the loop, after the bulk-read clear, before anything uses angleDeg() or onTarget(). */
    public void readSensors() {
        angleDeg = unwrapped(readAngle());
    }

    /** Picks the angle and writes both servos. Call it at the end of the loop. */
    public void update() {
        if (testPosition != null) {
            double position = Range.clip(testPosition, 0, 1);
            writeServos(position);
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
    }

    /** Writes both servos (turret2 with its offset), skipping one that is set limp. */
    private void writeServos(double position) {
        servo1Limp = write(servo1, pwm1, servo1On, servo1Limp, position);
        servo2Limp = write(servo2, pwm2, servo2On, servo2Limp, Range.clip(position + TURRET2_OFFSET, 0, 1));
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
            telemetry.addData("Turret", "raw position %.3f (turret2 %+.3f), angle %.1f",
                    testPosition, TURRET2_OFFSET, angleDeg);
            telemetry.addData("Turret servos", "turret %s, turret2 %s",
                    servo1On ? "on" : "LIMP", servo2On ? "on" : "LIMP");
            telemetry.addData("Turret raw encoder deg", "%.1f (%.3f V)", rawEncoderDeg(), encoderVolts());
            return;
        }
        telemetry.addData("Turret angle", "%.1f -> %.1f (trim %+.1f)", angleDeg(), commandDeg, trimDeg);
        telemetry.addData("Turret servo", "%.3f%s", positionFor(commandDeg),
                canReach ? "" : String.format(" (aim %.0f past the limits)", aimDeg()));
    }
}
