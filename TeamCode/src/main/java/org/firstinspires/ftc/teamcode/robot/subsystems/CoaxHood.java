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
import org.firstinspires.ftc.teamcode.util.Angles;

/**
 * Coax hood, on the coax turret: a hood that pivots around the flywheel's axle, so
 * turning the hood 1 degree turns the launch direction 1 degree. A CR servo ("coax")
 * turns a shaft through the turret that drives the hood, and an absolute encoder
 * ("hoodEncoder", HoodEncoder) reads it. The hood only moves when the coax turns
 * against the turret:
 *   - turret turning: the coax follows at COAX_FOLLOW_RATIO x the turret's power, hood still.
 *   - hood moving: extra coax power on top of that.
 * So whatever moves the turret must call update(turret.power()) every loop, or the hood
 * moves with it.
 *
 * Launch angles everywhere: degrees above horizontal the ball leaves at (0 = flat).
 *
 * Where the hood is: by change only, not by the encoder's absolute reading. The drive slips
 * at the top, so the same reading doesn't always mean the same hood angle. The hood's travel
 * is a window TRAVEL_DEG wide (closed to open, on HoodEncoder.turnedDeg()):
 *   - It starts with the hood closed: start every OpMode with the hood closed.
 *   - A reading past either end of the window means the hood is at that end and the drive
 *     slipped: the window moves with the reading. So slipping is fine, it just re-syncs.
 *   - Pushing toward an end and barely moving for STALL_MS also means it is at that end.
 * The launch angle maps onto the window linearly, MIN_LAUNCH_DEG to MAX_LAUNCH_DEG.
 *
 * Moving: full speed far away, slowing near the target (KP), at least MIN_POWER. A move is
 * done once the reading passes the target: >= going up (opening), <= going down (closing).
 * After that the hood stays put until the target is more than BUFFER_DEG away, so it doesn't
 * hunt back and forth. While it stays put it is locked: a light push back toward the target
 * (HOLD_KP per degree off, too little to move the hood by itself) resists a ball or a bump
 * moving it, and past BUFFER_DEG a full move puts it back. A target at an end drives until the reading reaches that end; at
 * the top it slips a little and re-syncs.
 *
 * Robot.HOOD picks the hood. COAX aims with this one. STATIC uses the fixed-angle
 * tables and holds STATIC_LAUNCH_DEG. The robot runs without the coax hood
 * (isConfigured): then the turret runs alone and STATIC is the only hood.
 *
 * Each loop: readSensors(turret angle) at the start, after turret.readSensors(); then
 * turret.update(); then update(turret.power()), so the coax follows this loop's turret power.
 */
@Configurable
public class CoaxHood {
    // TODO(16): Coax Turret Test: left stick only, slow full turns. Change until the hood stays still while the turret turns.
    /** Coax power per turret power that keeps the hood still while the turret turns (1 = same gearing on both). */
    public static double COAX_FOLLOW_RATIO = 1.0;
    // TODO(16): Coax Turret Test: flip if the coax servo turns against the turret servo.
    public static boolean COAX_REVERSED = false;
    // Right stick up in Coax Turret Test must open the hood. It closed it with false, so true.
    /** Flips only the hood part of the coax power, not the part that follows the turret. */
    public static boolean HOOD_REVERSED = true;

    // Measured on the robot: closed to open is 74 deg on "Hood angle".
    /** Hood travel, closed to open, in HoodEncoder degrees. */
    public static double TRAVEL_DEG = 74;
    // TODO(16): Coax Hood Test, angle mode: with a phone level on the exit lip, is the closed hood the flat (low) launch angle? If closed is the steep one, set false.
    /** True: closed = MIN_LAUNCH_DEG, open = MAX_LAUNCH_DEG. False: the other way round. */
    public static boolean CLOSED_IS_MIN_LAUNCH = true;
    // Measured on the robot: the hood's range is 10 to 34 degrees.
    /** Launch angle at the flat end of the travel. Hood angles are kept from here to MAX_LAUNCH_DEG. */
    public static double MIN_LAUNCH_DEG = 10;
    /** Launch angle at the steep end of the travel. */
    public static double MAX_LAUNCH_DEG = 34;

    // TODO(16): Coax Hood Test, angle mode: raise until moves are quick; lower if it often stops well past the target.
    /** Hood power per degree still to go, between MIN_POWER and MAX_POWER. */
    public static double KP = 0.03;
    // TODO(16): Coax Turret Test: the least right-stick power that still moves the hood.
    public static double MIN_POWER = 0.08;
    public static double MAX_POWER = 0.8;
    // TODO(16): Coax Hood Test: raise if the hood keeps restarting around a target, lower if its angle is too rough.
    /** Once a move is done, the hood stays put until the target is more than this far away (HoodEncoder degrees). */
    public static double BUFFER_DEG = 1.5;
    // TODO(16): Coax Hood Test, angle mode: push the hood by hand while it holds. Raise until it resists; lower if it buzzes or creeps. Keep HOLD_KP x BUFFER_DEG under MIN_POWER.
    /** Holding: hood power per degree off the target (HoodEncoder degrees), so it pushes back. 0 = no push while holding. */
    public static double HOLD_KP = 0.02;
    /** Pushing toward an end and moving less than STALL_DEG in STALL_MS: it is at that end. */
    public static double STALL_DEG = 0.5;
    public static double STALL_MS = 250;
    // TODO(16): Coax Turret Test: left stick only, one full turret turn with the hood still. If "Hood angle" changed anyway, set this to that change / 360.
    /** HoodEncoder degrees per turret degree, for an encoder that turns with the turret even while the hood stays still. 0 if it doesn't. */
    public static double TURRET_COUPLING = 0;

    // TODO(16): Measure the static hood's launch angle (phone level on its exit lip).
    /** Where the hood holds when Robot.HOOD is STATIC, so the static hood's shot spots (ShotTables) still fit. */
    public static double STATIC_LAUNCH_DEG = 60;
    // TODO(16): Main TeleOp, COAX: set it near the angle most shots use, so the hood has the least to move when a shot comes up.
    /** Where the hood goes when there's nothing to aim at. */
    public static double IDLE_LAUNCH_DEG = 22;
    // TODO(16): Main TeleOp, COAX, firing from the wrong half (passing): higher lobs clear robots, lower ones get there sooner.
    /**
     * The lob angle passes aim for. The pass RPM is what lands the ball on the pass target at
     * this angle; the hood then solves for the wheel's real RPM, like a shot.
     */
    public static double PASS_LAUNCH_DEG = 34;

    private final CachedCRServo coax;
    private final HoodEncoder encoder;
    private final ElapsedTime stallTimer = new ElapsedTime();

    // Where the hood is: position counts every degree the encoder turned, and closedAt is the
    // position with the hood closed. So the hood is (position - closedAt) from closed.
    private double position = 0;
    private double closedAt = Double.NaN;
    private double turretTurnedDeg = 0;
    private double lastTurretDeg = Double.NaN;
    private boolean slipped = false;

    // The launch angle asked for, unclipped, and the drivers' trim. commandedDeg() clips their sum.
    private double targetDeg = Double.NaN;
    private double trimDeg = 0;
    // +1 opening, -1 closing, 0 done (holding).
    private int direction = 0;
    private double stallStart = Double.NaN;
    private Double testHoodPower = null;
    private double hoodPower = 0;
    private double coaxPower = 0;

    public CoaxHood(HardwareMap hardwareMap) {
        coax = new CachedCRServo(hardwareMap.get(CRServo.class, HardwareNames.COAX_SERVO));
        encoder = new HoodEncoder(hardwareMap);
    }

    /** True if the robot configuration has the coax servo and the hood encoder. The robot runs without the coax hood. */
    public static boolean isConfigured(HardwareMap hardwareMap) {
        return hardwareMap.tryGet(CRServo.class, HardwareNames.COAX_SERVO) != null
                && hardwareMap.tryGet(AnalogInput.class, HardwareNames.HOOD_ENCODER) != null;
    }

    /** Reads the hood. Call it at the start of the loop, after the bulk-read clear and turret.readSensors(). */
    public void readSensors(double turretAngleDeg) {
        encoder.readSensors();
        if (!Double.isNaN(lastTurretDeg) && !Double.isNaN(turretAngleDeg)) {
            turretTurnedDeg += Angles.wrapDegrees(turretAngleDeg - lastTurretDeg);
        }
        if (!Double.isNaN(turretAngleDeg)) lastTurretDeg = turretAngleDeg;
        position = encoder.turnedDeg() - TURRET_COUPLING * turretTurnedDeg;

        // The first reading is the closed hood.
        if (Double.isNaN(closedAt)) closedAt = position;
        // Past an end: the hood is at that end and the drive slipped. Move the window with it.
        slipped = false;
        if (position > closedAt + TRAVEL_DEG) {
            closedAt = position - TRAVEL_DEG;
            slipped = true;
        } else if (position < closedAt) {
            closedAt = position;
            slipped = true;
        }
    }

    /** Launch angle to aim at. NaN or Infinity (no shot) is ignored, so the hood keeps its last target. */
    public void setTargetDeg(double launchDeg) {
        if (!Double.isFinite(launchDeg)) return;
        // Stored unclipped. commandedDeg() clips, so MIN and MAX edits in Panels apply live.
        targetDeg = launchDeg;
    }

    /** Drivers' correction during a match, added to the target. */
    public void addTrim(double degrees) {
        if (!Double.isFinite(degrees)) return;
        trimDeg += degrees;
    }

    public void resetTrim() {
        trimDeg = 0;
    }

    /** For tuning only: drive the hood part of the coax power directly. Pass null to go back to the target. */
    public void setTestHoodPower(Double power) {
        testHoodPower = power;
    }

    /** Target plus trim, clipped to the travel. Before any target: closed, where the hood starts. */
    public double commandedDeg() {
        if (Double.isNaN(targetDeg)) return launchDegAt(0);
        double low = Math.min(MIN_LAUNCH_DEG, MAX_LAUNCH_DEG);
        double high = Math.max(MIN_LAUNCH_DEG, MAX_LAUNCH_DEG);
        return Range.clip(targetDeg + trimDeg, low, high);
    }

    /** Works out the coax power and writes it. turretPower is turret.power() from this loop's turret.update(). */
    public void update(double turretPower) {
        double travel = travelDeg();
        double targetTravel = travelAt(commandedDeg());
        double error = targetTravel - travel;
        hoodPower = 0;

        if (testHoodPower != null) {
            hoodPower = testHoodPower;
            direction = 0;
        } else {
            // Done once the reading passes the target: >= going up, <= going down.
            if (direction > 0 && travel >= targetTravel) direction = 0;
            if (direction < 0 && travel <= targetTravel) direction = 0;
            // Start again only once the target is more than BUFFER_DEG away.
            if (direction == 0 && Math.abs(error) > BUFFER_DEG) direction = error > 0 ? 1 : -1;
            if (direction != 0) {
                hoodPower = direction * Range.clip(KP * Math.abs(error), MIN_POWER, MAX_POWER);
                checkStall(targetTravel);
            } else if (targetTravel > 0 && targetTravel < TRAVEL_DEG) {
                // Locked: a light push back toward the target. Not at an end, where it rests on the stop.
                hoodPower = Range.clip(HOLD_KP * error, -MAX_POWER, MAX_POWER);
            }
        }
        if (direction == 0) stallStart = Double.NaN;

        double follow = Double.isNaN(turretPower) ? 0 : turretPower * COAX_FOLLOW_RATIO;
        double hood = HOOD_REVERSED ? -hoodPower : hoodPower;
        // The follow keeps the hood still, so it comes first: the hood gets what is left of full power.
        hood = Range.clip(hood, -1 - follow, 1 - follow);
        coaxPower = Range.clip(follow + hood, -1, 1);
        // Range.clip lets NaN through. Never send that to the servo.
        if (Double.isNaN(coaxPower)) coaxPower = 0;
        coax.setPower(COAX_REVERSED ? -coaxPower : coaxPower);
    }

    // Pushing toward an end and not moving: it is at that end (where it is meant to go), so
    // the window re-syncs there and the move is done. Only for end targets: in the middle,
    // a stall is something in the way, and the hood keeps pushing.
    private void checkStall(double targetTravel) {
        boolean toEnd = (direction > 0 && targetTravel >= TRAVEL_DEG) || (direction < 0 && targetTravel <= 0);
        if (!toEnd) {
            stallStart = Double.NaN;
            return;
        }
        if (Double.isNaN(stallStart) || Math.abs(position - stallStart) > STALL_DEG) {
            stallStart = position;
            stallTimer.reset();
        } else if (stallTimer.milliseconds() > STALL_MS) {
            closedAt = direction > 0 ? position - TRAVEL_DEG : position;
            direction = 0;
            hoodPower = 0;
        }
    }

    /** Stops the coax servo. Stop the turret in the same loop, or the hood moves. */
    public void stop() {
        coax.setPower(0);
    }

    /** HoodEncoder degrees from closed, 0 to TRAVEL_DEG. */
    public double travelDeg() {
        return Range.clip(position - closedAt, 0, TRAVEL_DEG);
    }

    /** The launch angle the hood is at, degrees above horizontal. */
    public double angleDeg() {
        return launchDegAt(travelDeg());
    }

    /** True once a move is done and the hood is within BUFFER_DEG of the commanded angle. */
    public boolean atTarget() {
        return testHoodPower == null && direction == 0
                && Math.abs(travelAt(commandedDeg()) - travelDeg()) <= BUFFER_DEG;
    }

    // Launch angle -> travel from closed, and back. Linear over the travel.
    private static double travelAt(double launchDeg) {
        double span = MAX_LAUNCH_DEG - MIN_LAUNCH_DEG;
        double fraction = span == 0 ? 0 : (launchDeg - MIN_LAUNCH_DEG) / span;
        if (!CLOSED_IS_MIN_LAUNCH) fraction = 1 - fraction;
        return Range.clip(fraction, 0, 1) * TRAVEL_DEG;
    }

    private static double launchDegAt(double travel) {
        double fraction = TRAVEL_DEG == 0 ? 0 : travel / TRAVEL_DEG;
        if (!CLOSED_IS_MIN_LAUNCH) fraction = 1 - fraction;
        return MIN_LAUNCH_DEG + fraction * (MAX_LAUNCH_DEG - MIN_LAUNCH_DEG);
    }

    public void addTelemetry(Telemetry telemetry) {
        String state = testHoodPower != null ? "test power"
                : direction > 0 ? "opening" : direction < 0 ? "closing" : atTarget() ? "at target" : "holding";
        telemetry.addData("Hood launch angle", "%.1f -> %.1f deg, %s", angleDeg(), commandedDeg(), state);
        telemetry.addData("Hood target / trim", "%.1f / %+.1f deg", targetDeg, trimDeg);
        telemetry.addData("Hood travel", "%.1f of %.0f deg from closed%s",
                travelDeg(), TRAVEL_DEG, slipped ? ", SLIPPING at the end" : "");
        telemetry.addData("Coax power", "%.2f (hood %.2f)", coaxPower, hoodPower);
        encoder.addTelemetry(telemetry);
    }
}
