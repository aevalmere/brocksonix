package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.robot.hardware.HardwareNames;
import org.firstinspires.ftc.teamcode.util.Angles;

/**
 * Absolute encoder on the coax turret's hood ("hoodEncoder", analog port). Reads the
 * hood's launch angle in degrees above horizontal, the same as everywhere else.
 *
 * The volts turn into 0 to 360 over one turn of the encoder (like Turret's encoder), the
 * zero comes off, the result is wrapped to -180..180 and divided by the gearing. So the
 * hood's whole travel must stay within half an encoder turn either side of the zero
 * point, or the angle jumps by a turn.
 *
 * turnedDeg() is the same reading without the wrap: it counts every turn, so it keeps
 * going through slips (CoaxHood tracks the hood with it, by change only).
 *
 * Call readSensors() at the start of each loop, after the bulk-read clear.
 */
@Configurable
public class HoodEncoder {
    // TODO(16): Coax Turret Test: move the hood slowly through its travel. Use the highest clean volts the encoder reads before it drops to 0 (leave 3.2 if it never wraps).
    /** Encoder output at a full turn. */
    public static double FULL_TURN_VOLTS = 3.2;
    // TODO(16): Coax Turret Test: the lowest clean volts just after it drops. Leave 0 if it reads 0.000 there.
    /** Encoder output at the start of a turn. */
    public static double MIN_VOLTS = 0;
    // TODO(16): Coax Turret Test: put the hood at a known angle (phone level on the exit lip), read "Hood raw encoder deg", copy it here and the angle into ZERO_LAUNCH_DEG.
    /** Raw encoder degrees (before REVERSED) with the hood at ZERO_LAUNCH_DEG. */
    public static double ZERO_RAW_DEG = 0;
    /** The launch angle the hood was at when ZERO_RAW_DEG was read. */
    public static double ZERO_LAUNCH_DEG = 0;
    // TODO(16): Coax Turret Test: right stick up raises the hood; "Hood angle" must go up too. Flip if it goes down.
    public static boolean REVERSED = false;
    // TODO(16): From the gearing: encoder degrees per hood degree. 1 if the encoder is on the hood pivot.
    public static double ENCODER_DEG_PER_HOOD_DEG = 1.0;

    // Keeps a zero or Panels typo from dividing by 0.
    private static final double MIN_DIVISOR = 1e-6;

    private final AnalogInput encoder;
    private double angleDeg;
    private double turnedDeg = 0;
    private double lastRawDeg = Double.NaN;

    public HoodEncoder(HardwareMap hardwareMap) {
        encoder = hardwareMap.get(AnalogInput.class, HardwareNames.HOOD_ENCODER);
        readSensors();
    }

    /** Reads the hood angle. Call it at the start of the loop, after the bulk-read clear. */
    public void readSensors() {
        double fromZero = Angles.wrapDegrees(rawDeg() - ZERO_RAW_DEG);
        if (REVERSED) fromZero = -fromZero;
        double ratio = Math.abs(ENCODER_DEG_PER_HOOD_DEG) < MIN_DIVISOR ? 1 : ENCODER_DEG_PER_HOOD_DEG;
        angleDeg = ZERO_LAUNCH_DEG + fromZero / ratio;

        // The wrapped step since last loop: a jump from 359 to 1 is a 2 degree step, not -358.
        double raw = rawDeg();
        if (!Double.isNaN(lastRawDeg)) {
            double step = Angles.wrapDegrees(raw - lastRawDeg);
            turnedDeg += (REVERSED ? -step : step) / ratio;
        }
        lastRawDeg = raw;
    }

    /** Hood degrees turned since this object was built, every turn counted (no wrap). Only its changes mean anything. */
    public double turnedDeg() {
        return turnedDeg;
    }

    /** The hood's launch angle, degrees above horizontal, as readSensors() read it. */
    public double angleDeg() {
        return angleDeg;
    }

    public double volts() {
        return encoder.getVoltage();
    }

    /** The encoder's own angle, 0 to 360 over one turn, before ZERO_RAW_DEG and REVERSED. */
    public double rawDeg() {
        double span = Math.max(FULL_TURN_VOLTS - MIN_VOLTS, MIN_DIVISOR);
        return (encoder.getVoltage() - MIN_VOLTS) / span * 360;
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Hood angle", "%.1f deg", angleDeg);
        // Wrapped like the turret's, so it reads the same number ZERO_RAW_DEG holds.
        telemetry.addData("Hood raw encoder deg", "%.1f (%.3f V)", Angles.wrapDegrees(rawDeg()), volts());
    }
}
