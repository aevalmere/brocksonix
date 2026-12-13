package org.firstinspires.ftc.teamcode.robot.hardware;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

/** Battery voltage, re-read only every few hundred ms because each read is a slow hub call. */
public class VoltageCache {
    private static final double REFRESH_MS = 250;
    // The reference battery voltage: compensation() is 1.0 at this level. The shooter log records it.
    public static final double NOMINAL_VOLTS = 12.0;
    // Lower readings count as this, so a deep sag can't push the boost past 1.5x (12 / 8).
    private static final double MIN_VOLTS = 8.0;
    // A failed hub read comes back as 0 V, and no battery that still runs the hub reads this low.
    // Such a reading is thrown away and the last good one stays, or the wheel would get 1.5 times
    // its power until the next read.
    private static final double BAD_READ_VOLTS = 6.0;

    private final VoltageSensor sensor;
    private final ElapsedTime sinceRead = new ElapsedTime();
    private double volts;

    public VoltageCache(HardwareMap hardwareMap) {
        sensor = hardwareMap.voltageSensor.iterator().next();
        volts = sensor.getVoltage();
        // Nothing good to fall back on yet: no boost and no cut until a read works.
        if (!(volts >= BAD_READ_VOLTS)) volts = NOMINAL_VOLTS;
    }

    public double get() {
        if (sinceRead.milliseconds() >= REFRESH_MS) {
            double read = sensor.getVoltage();
            if (read >= BAD_READ_VOLTS) volts = read;
            sinceRead.reset();
        }
        return volts;
    }

    /** Multiply a motor power by this so it pushes the same at any battery level. */
    public double compensation() {
        return NOMINAL_VOLTS / Math.max(get(), MIN_VOLTS);
    }
}
