package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.qualcomm.robotcore.util.RobotLog;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.OutputStreamWriter;
import java.io.Writer;
import java.math.BigDecimal;
import java.nio.charset.Charset;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.LinkedHashMap;
import java.util.Locale;
import java.util.Map;

/**
 * Records the flywheel every loop, for tuning the Shooter's gains from data on the laptop
 * (tools/shooter_tune.py). Shooter.update() adds one row per loop while Shooter.LOG is on.
 *
 * The rows go into arrays made once, in the constructor, so recording costs no memory and no
 * file writes in the loop. When the arrays are full (CAPACITY rows, about 10 minutes at
 * 150 loops a second) recording stops and isFull() says so. The file is written once, at the
 * end of the OpMode, on its own thread (saveInBackground), so a slow write can't hold up the
 * OpMode's stop (the SDK restarts the app if an OpMode takes over a second to stop).
 *
 * File: /sdcard/FIRST/shooterlogs/shooter-yyyyMMdd-HHmmss-tag.csv. Lines starting with '#'
 * are "key=value" settings (the gains the run started with), then the header line HEADER,
 * then one line per row. The column meanings are in HEADER's comment.
 */
public class ShooterLog {
    /** Rows kept, at most. About 10 minutes at 150 loops a second, about 2.4 MB of memory. */
    public static final int CAPACITY = 90000;
    /** Where the robot saves logs. Only exists on the robot, so the desktop tests never write here. */
    private static final String FOLDER = "/sdcard/FIRST/shooterlogs";
    /** The folder FOLDER sits in. Saving is skipped when it is missing (not on a robot). */
    private static final String FIRST_FOLDER = "/sdcard/FIRST";
    /** Fewer rows than this with the wheel asked to turn, and saveInBackground skips the file. */
    public static final int MIN_ACTIVE_ROWS = 50;

    /**
     * t_s: seconds since the first row. target_rpm: the true target (0 when off or open loop).
     * sent_rpm: the target the controller follows (it slides down after a drop). rpm: measured.
     * power: the power sent, shooting direction positive (closed loop: already times 12 / volts).
     * volts: battery. feeding, open_loop: 1 or 0. phase: Shooter Tune's phase, 0 elsewhere.
     */
    public static final String HEADER = "t_s,target_rpm,sent_rpm,rpm,power,volts,feeding,open_loop,phase";

    private final int capacity;
    private final double[] time;
    private final float[] target, sent, rpm, power, volts;
    private final byte[] feeding, openLoop, phase;
    private final Map<String, String> settings = new LinkedHashMap<>();
    private int size = 0;
    private int activeRows = 0;

    public ShooterLog() {
        this(CAPACITY);
    }

    public ShooterLog(int capacity) {
        this.capacity = capacity;
        time = new double[capacity];
        target = new float[capacity];
        sent = new float[capacity];
        rpm = new float[capacity];
        power = new float[capacity];
        volts = new float[capacity];
        feeding = new byte[capacity];
        openLoop = new byte[capacity];
        phase = new byte[capacity];
    }

    /** A "# key=value" line written before the header. Numbers are written plainly (0.000181, not 1.81E-4). */
    public void setSetting(String key, double value) {
        settings.put(key, plain(value));
    }

    /** One loop. Returns false, and keeps nothing, once the log is full. */
    public boolean add(double tSec, double targetRpm, double sentRpm, double measuredRpm, double powerSent,
                       double batteryVolts, boolean isFeeding, boolean isOpenLoop, int tunePhase) {
        if (size >= capacity) return false;
        time[size] = tSec;
        target[size] = (float) targetRpm;
        sent[size] = (float) sentRpm;
        rpm[size] = (float) measuredRpm;
        power[size] = (float) powerSent;
        volts[size] = (float) batteryVolts;
        feeding[size] = (byte) (isFeeding ? 1 : 0);
        openLoop[size] = (byte) (isOpenLoop ? 1 : 0);
        phase[size] = (byte) tunePhase;
        if (targetRpm > 0 || powerSent != 0) activeRows++;
        size++;
        return true;
    }

    public int size() {
        return size;
    }

    public boolean isFull() {
        return size >= capacity;
    }

    /** Rows where the wheel was asked to turn (a target above 0, or any power). */
    public int activeRows() {
        return activeRows;
    }

    /** Lowercase letters, digits and '-' only, so the tag is safe in a file name. */
    public static String cleanTag(String tag) {
        String clean = (tag == null ? "" : tag.toLowerCase(Locale.US)).replaceAll("[^a-z0-9-]", "-");
        return clean.isEmpty() ? "log" : clean;
    }

    /** shooter-yyyyMMdd-HHmmss-tag.csv, for the time given. */
    static String fileName(Date when, String tag) {
        return "shooter-" + new SimpleDateFormat("yyyyMMdd-HHmmss", Locale.US).format(when) + "-" + cleanTag(tag) + ".csv";
    }

    /**
     * Saves the rows so far into FOLDER on a new thread and returns at once; the result goes to
     * the robot log (logcat, tag ShooterLog). Skipped, with the reason in the returned text, when fewer than MIN_ACTIVE_ROWS rows
     * had the wheel asked to turn, or off the robot (no /sdcard/FIRST, as in the desktop tests).
     */
    public String saveInBackground(String tag) {
        if (activeRows < MIN_ACTIVE_ROWS) return "not saved: the wheel ran for only " + activeRows + " loops";
        if (!new File(FIRST_FOLDER).isDirectory()) return "not saved: no " + FIRST_FOLDER + " (not on the robot)";
        final File file = new File(FOLDER, fileName(new Date(), tag));
        final String cleanTag = cleanTag(tag);
        // Rows added after this point aren't in the file. Rows before it are never written again,
        // and Thread.start() makes them visible to the new thread.
        final int rows = size;
        Thread saver = new Thread(new Runnable() {
            @Override
            public void run() {
                RobotLog.ii("ShooterLog", saveNow(file, cleanTag, rows));
            }
        }, "ShooterLog save");
        saver.start();
        return "saving " + file.getPath();
    }

    /** Writes the file now, on this thread. Returns what happened; never throws. */
    String saveNow(File file, String tag, int rows) {
        File folder = file.getParentFile();
        if (folder != null && !folder.isDirectory() && !folder.mkdirs()) {
            return "not saved: could not make " + folder.getPath();
        }
        try {
            save(file, tag, rows);
            return "saved " + rows + " rows to " + file.getPath();
        } catch (IOException e) {
            // A full or read-only storage, or the folder removed mid-write: report it, never crash the stop.
            return "not saved: " + e.getMessage();
        }
    }

    /** Writes every row so far to the file. */
    public void save(File file, String tag) throws IOException {
        save(file, cleanTag(tag), size);
    }

    private void save(File file, String tag, int rows) throws IOException {
        Writer out = new BufferedWriter(new OutputStreamWriter(new FileOutputStream(file), Charset.forName("US-ASCII")), 1 << 16);
        try {
            for (Map.Entry<String, String> setting : settings.entrySet()) {
                out.write("# " + setting.getKey() + "=" + setting.getValue() + "\n");
            }
            out.write("# tag=" + tag + "\n");
            out.write(HEADER + "\n");
            // String.format is slow on the Control Hub; 90,000 rows of it take seconds, so the numbers are built by hand.
            StringBuilder line = new StringBuilder(96);
            for (int i = 0; i < rows; i++) {
                line.setLength(0);
                appendRow(line, time[i], target[i], sent[i], rpm[i], power[i], volts[i], feeding[i], openLoop[i], phase[i]);
                out.append(line).append('\n');
            }
        } finally {
            out.close();
        }
    }

    /**
     * One row in HEADER's columns, without the line end. The file and TuneLink's stream both use
     * it, so tools/shooter_tune.py reads either the same way.
     */
    public static StringBuilder appendRow(StringBuilder line, double tSec, double targetRpm, double sentRpm,
                                          double measuredRpm, double powerSent, double batteryVolts,
                                          int isFeeding, int isOpenLoop, int tunePhase) {
        appendFixed(line, tSec, 4).append(',');
        appendFixed(line, targetRpm, 1).append(',');
        appendFixed(line, sentRpm, 1).append(',');
        appendFixed(line, measuredRpm, 1).append(',');
        appendFixed(line, powerSent, 4).append(',');
        appendFixed(line, batteryVolts, 3).append(',');
        return line.append(isFeeding).append(',').append(isOpenLoop).append(',').append(tunePhase);
    }

    /** The value with this many digits after the point, like String.format("%.4f"). NaN is "nan". */
    public static StringBuilder appendFixed(StringBuilder sb, double value, int decimals) {
        if (Double.isNaN(value) || Double.isInfinite(value)) return sb.append("nan");
        long scale = 1;
        for (int i = 0; i < decimals; i++) scale *= 10;
        long scaled = Math.round(Math.abs(value) * scale);
        if (value < 0 && scaled != 0) sb.append('-');
        sb.append(scaled / scale);
        if (decimals > 0) {
            sb.append('.');
            String fraction = Long.toString(scaled % scale);
            for (int i = fraction.length(); i < decimals; i++) sb.append('0');
            sb.append(fraction);
        }
        return sb;
    }

    /** A setting's number in plain decimals: 0.000181 stays 0.000181, 0 is "0.0". */
    public static String plain(double value) {
        if (Double.isNaN(value) || Double.isInfinite(value)) return Double.toString(value);
        String text = BigDecimal.valueOf(value).toPlainString();
        return text.contains(".") ? text : text + ".0";
    }
}
