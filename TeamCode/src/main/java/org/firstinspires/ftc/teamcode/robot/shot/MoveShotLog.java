package org.firstinspires.ftc.teamcode.robot.shot;

import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.robot.subsystems.ShooterLog;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.OutputStreamWriter;
import java.io.Writer;
import java.nio.charset.Charset;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.LinkedHashMap;
import java.util.Locale;
import java.util.Map;

/**
 * Records shooting on the move every loop, for tuning ShotSolver's LEAD and PREDICT numbers,
 * TurnPredictor and SHOT_FLIGHT_TIME from data on the laptop (tools/sotm_tune.py, TUNING_GUIDE
 * step 11). Robot.update() adds one row per loop while Robot.LOG_MOVE_SHOTS is on, with the
 * numbers that loop really used. Driver 2 marks how each volley landed (Robot.markShot), and
 * the mark goes on the next row.
 *
 * Same plan as ShooterLog: the rows go into arrays made once, in the constructor, so recording
 * costs no memory and no file writes in the loop. When the arrays are full (CAPACITY rows)
 * recording stops and isFull() says so. The file is written once, at the end of the OpMode,
 * on its own thread (saveInBackground).
 *
 * File: /sdcard/FIRST/moveshotlogs/moveshot-yyyyMMdd-HHmmss-tag.csv. Lines starting with '#'
 * are "key=value" settings (the numbers the run started with), then HEADER, then one line per
 * row. The column meanings are in HEADER's comment.
 */
public class MoveShotLog {
    /** Rows kept, at most. About 7 minutes at 150 loops a second, about 5 MB of memory. */
    public static final int CAPACITY = 60000;
    /** Where the robot saves logs. Only exists on the robot, so the desktop tests never write here. */
    private static final String FOLDER = "/sdcard/FIRST/moveshotlogs";
    /** The folder FOLDER sits in. Saving is skipped when it is missing (not on a robot). */
    private static final String FIRST_FOLDER = "/sdcard/FIRST";
    /** Fewer rows than this with a shot aimed at the HIVE, and saveInBackground skips the file. */
    public static final int MIN_AIM_ROWS = 50;

    /** The marks driver 2 puts on the last volley. 0 on every other row. */
    public static final int MARK_NONE = 0;
    public static final int MARK_SCORED = 1;
    /** Missed past the cell in the direction the robot was driving. */
    public static final int MARK_AHEAD = 2;
    /** Missed on the other side: behind, against the direction the robot was driving. */
    public static final int MARK_BEHIND = 3;
    /** Fell short of the HIVE. */
    public static final int MARK_SHORT = 4;
    /** Went over or past it. */
    public static final int MARK_LONG = 5;
    /** Bad data: the tool drops the last volley. */
    public static final int MARK_SCRAP = 6;
    /** Names for the marks, by number, for telemetry. */
    public static final String[] MARK_NAMES = {"none", "scored", "ahead", "behind", "short", "long", "scrap"};

    /**
     * t_s: seconds since the first row. x, y (in), heading (rad): Pedro's pose, field frame.
     * vx, vy (in/s), omega (rad/s): Pedro's field velocity, the one ShotSolver got. heading and
     * omega are counter-clockwise positive. turn_power: Drive.manualPowers().turn(), robot-centric,
     * counter-clockwise positive (Pedro's sign), nan without a drive() call (auto).
     * goal_x, goal_y: the cell shot at, before AIM_SHIFT_IN and LEAD move the aim point; nan with
     * no shot aim. aim_valid: 1 on a loop with a shot aimed at the HIVE (not a pass, not none).
     * turret_cmd_deg: the angle sent to the turret this loop (TurnPredictor's lead and the trim
     * included), turret_est_deg: Turret.angleDeg(), the estimate (no sensor); both robot frame,
     * counter-clockwise positive, wrapped to -180..180. distance: to the led aim point;
     * target_distance: to the shifted cell. launch_vx, launch_vy: the velocity LEAD used.
     * rpm_target: Shooter.effectiveTargetRpm(), rpm: measured. feeding: 1 while the rail feeds.
     * shots: Robot.shotsFired(). mark: see MARK_SCORED and the rest.
     * forward_power, strafe_power: Drive.manualPowers()'s other two, robot-centric (forward, and
     * to the robot's left), nan in auto: what DrivePredictor works from. motion_miss: ShotSolution.motionMissIn,
     * inches, nan with no shot aim. fire_held: 1 while the motion gate holds fire (ShotSolution.steady false).
     * These four were added Dec 13 2026, after mark, so older logs just lack them.
     */
    public static final String HEADER = "t_s,x,y,heading,vx,vy,omega,turn_power,goal_x,goal_y,aim_valid,"
            + "turret_cmd_deg,turret_est_deg,distance,target_distance,launch_vx,launch_vy,rpm_target,rpm,"
            + "feeding,shots,mark,forward_power,strafe_power,motion_miss,fire_held";

    /**
     * One loop's numbers. Robot fills one Row, made once, and hands it to add() every loop, so
     * nothing is made in the loop. Use NaN for a number that doesn't exist this loop.
     */
    public static class Row {
        public double tSec;
        public double x, y, heading;
        public double vx, vy, omega;
        public double turnPower;
        public double goalX, goalY;
        public boolean aimValid;
        public double turretCmdDeg, turretEstDeg;
        public double distance, targetDistance;
        public double launchVx, launchVy;
        public double rpmTarget, rpm;
        public boolean feeding;
        public int shots;
        public int mark;
        public double forwardPower, strafePower;
        public double motionMissIn;
        public boolean fireHeld;
    }

    private final int capacity;
    private final double[] time;
    private final float[] x, y, heading, vx, vy, omega, turnPower, goalX, goalY;
    private final float[] turretCmd, turretEst, distance, targetDistance, launchVx, launchVy, rpmTarget, rpm;
    private final float[] forwardPower, strafePower, motionMiss;
    private final byte[] aimValid, feeding, mark, fireHeld;
    private final int[] shots;
    private final Map<String, String> settings = new LinkedHashMap<>();
    private int size = 0;
    private int aimRows = 0;

    public MoveShotLog() {
        this(CAPACITY);
    }

    public MoveShotLog(int capacity) {
        this.capacity = capacity;
        time = new double[capacity];
        x = new float[capacity];
        y = new float[capacity];
        heading = new float[capacity];
        vx = new float[capacity];
        vy = new float[capacity];
        omega = new float[capacity];
        turnPower = new float[capacity];
        goalX = new float[capacity];
        goalY = new float[capacity];
        turretCmd = new float[capacity];
        turretEst = new float[capacity];
        distance = new float[capacity];
        targetDistance = new float[capacity];
        launchVx = new float[capacity];
        launchVy = new float[capacity];
        rpmTarget = new float[capacity];
        rpm = new float[capacity];
        aimValid = new byte[capacity];
        feeding = new byte[capacity];
        mark = new byte[capacity];
        shots = new int[capacity];
        forwardPower = new float[capacity];
        strafePower = new float[capacity];
        motionMiss = new float[capacity];
        fireHeld = new byte[capacity];
    }

    /** A "# key=value" line written before the header. Numbers are written plainly (0.000181, not 1.81E-4). */
    public void setSetting(String key, double value) {
        settings.put(key, ShooterLog.plain(value));
    }

    public void setSetting(String key, boolean value) {
        settings.put(key, value ? "true" : "false");
    }

    public void setSetting(String key, String value) {
        settings.put(key, value);
    }

    /** A lookup table as "distance:value;distance:value;..." (e.g. 30.0:0.31;35.0:0.38). */
    public void setSetting(String key, double[][] table) {
        StringBuilder text = new StringBuilder();
        for (double[] row : table) {
            if (row == null || row.length < 2) continue;
            if (text.length() > 0) text.append(';');
            text.append(ShooterLog.plain(row[0])).append(':').append(ShooterLog.plain(row[1]));
        }
        settings.put(key, text.toString());
    }

    /** True until the first row is added: the moment to record the settings the run starts with. */
    public boolean isEmpty() {
        return size == 0;
    }

    /** One loop, copied out of row. Returns false, and keeps nothing, once the log is full. */
    public boolean add(Row row) {
        if (size >= capacity) return false;
        int i = size;
        time[i] = row.tSec;
        x[i] = (float) row.x;
        y[i] = (float) row.y;
        heading[i] = (float) row.heading;
        vx[i] = (float) row.vx;
        vy[i] = (float) row.vy;
        omega[i] = (float) row.omega;
        turnPower[i] = (float) row.turnPower;
        goalX[i] = (float) row.goalX;
        goalY[i] = (float) row.goalY;
        aimValid[i] = (byte) (row.aimValid ? 1 : 0);
        turretCmd[i] = (float) row.turretCmdDeg;
        turretEst[i] = (float) row.turretEstDeg;
        distance[i] = (float) row.distance;
        targetDistance[i] = (float) row.targetDistance;
        launchVx[i] = (float) row.launchVx;
        launchVy[i] = (float) row.launchVy;
        rpmTarget[i] = (float) row.rpmTarget;
        rpm[i] = (float) row.rpm;
        feeding[i] = (byte) (row.feeding ? 1 : 0);
        shots[i] = row.shots;
        mark[i] = (byte) row.mark;
        forwardPower[i] = (float) row.forwardPower;
        strafePower[i] = (float) row.strafePower;
        motionMiss[i] = (float) row.motionMissIn;
        fireHeld[i] = (byte) (row.fireHeld ? 1 : 0);
        if (row.aimValid) aimRows++;
        size++;
        return true;
    }

    public int size() {
        return size;
    }

    public boolean isFull() {
        return size >= capacity;
    }

    /** Rows with a shot aimed at the HIVE. */
    public int aimRows() {
        return aimRows;
    }

    /**
     * One row as a CSV line in HEADER's order, with the same digits as the saved file (no line
     * end). The tune link streams it live (Remote Tune's "m" rows).
     */
    public static StringBuilder appendRow(StringBuilder line, Row row) {
        ShooterLog.appendFixed(line, row.tSec, 4).append(',');
        ShooterLog.appendFixed(line, row.x, 2).append(',');
        ShooterLog.appendFixed(line, row.y, 2).append(',');
        ShooterLog.appendFixed(line, row.heading, 4).append(',');
        ShooterLog.appendFixed(line, row.vx, 2).append(',');
        ShooterLog.appendFixed(line, row.vy, 2).append(',');
        ShooterLog.appendFixed(line, row.omega, 4).append(',');
        ShooterLog.appendFixed(line, row.turnPower, 3).append(',');
        ShooterLog.appendFixed(line, row.goalX, 2).append(',');
        ShooterLog.appendFixed(line, row.goalY, 2).append(',');
        line.append(row.aimValid ? 1 : 0).append(',');
        ShooterLog.appendFixed(line, row.turretCmdDeg, 2).append(',');
        ShooterLog.appendFixed(line, row.turretEstDeg, 2).append(',');
        ShooterLog.appendFixed(line, row.distance, 2).append(',');
        ShooterLog.appendFixed(line, row.targetDistance, 2).append(',');
        ShooterLog.appendFixed(line, row.launchVx, 2).append(',');
        ShooterLog.appendFixed(line, row.launchVy, 2).append(',');
        ShooterLog.appendFixed(line, row.rpmTarget, 1).append(',');
        ShooterLog.appendFixed(line, row.rpm, 1).append(',');
        line.append(row.feeding ? 1 : 0).append(',');
        line.append(row.shots).append(',');
        line.append(row.mark).append(',');
        ShooterLog.appendFixed(line, row.forwardPower, 3).append(',');
        ShooterLog.appendFixed(line, row.strafePower, 3).append(',');
        ShooterLog.appendFixed(line, row.motionMissIn, 2).append(',');
        return line.append(row.fireHeld ? 1 : 0);
    }

    /** moveshot-yyyyMMdd-HHmmss-tag.csv, for the time given. */
    static String fileName(Date when, String tag) {
        return "moveshot-" + new SimpleDateFormat("yyyyMMdd-HHmmss", Locale.US).format(when) + "-" + ShooterLog.cleanTag(tag) + ".csv";
    }

    /**
     * Saves the rows so far into FOLDER on a new thread and returns at once; the result goes to
     * the robot log (logcat, tag MoveShotLog). Skipped, with the reason in the returned text, when
     * fewer than MIN_AIM_ROWS rows had a shot aimed, or off the robot (no /sdcard/FIRST).
     */
    public String saveInBackground(String tag) {
        if (aimRows < MIN_AIM_ROWS) return "not saved: a shot was aimed for only " + aimRows + " loops";
        if (!new File(FIRST_FOLDER).isDirectory()) return "not saved: no " + FIRST_FOLDER + " (not on the robot)";
        final File file = new File(FOLDER, fileName(new Date(), tag));
        final String cleanTag = ShooterLog.cleanTag(tag);
        // Rows added after this point aren't in the file. Rows before it are never written again,
        // and Thread.start() makes them visible to the new thread.
        final int rows = size;
        Thread saver = new Thread(new Runnable() {
            @Override
            public void run() {
                RobotLog.ii("MoveShotLog", saveNow(file, cleanTag, rows));
            }
        }, "MoveShotLog save");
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
        save(file, ShooterLog.cleanTag(tag), size);
    }

    private void save(File file, String tag, int rows) throws IOException {
        Writer out = new BufferedWriter(new OutputStreamWriter(new FileOutputStream(file), Charset.forName("US-ASCII")), 1 << 16);
        try {
            for (Map.Entry<String, String> setting : settings.entrySet()) {
                out.write("# " + setting.getKey() + "=" + setting.getValue() + "\n");
            }
            out.write("# tag=" + tag + "\n");
            out.write(HEADER + "\n");
            // Built by hand, not with String.format, which is slow on the Control Hub (see ShooterLog).
            StringBuilder line = new StringBuilder(224);
            for (int i = 0; i < rows; i++) {
                line.setLength(0);
                ShooterLog.appendFixed(line, time[i], 4).append(',');
                ShooterLog.appendFixed(line, x[i], 2).append(',');
                ShooterLog.appendFixed(line, y[i], 2).append(',');
                ShooterLog.appendFixed(line, heading[i], 4).append(',');
                ShooterLog.appendFixed(line, vx[i], 2).append(',');
                ShooterLog.appendFixed(line, vy[i], 2).append(',');
                ShooterLog.appendFixed(line, omega[i], 4).append(',');
                ShooterLog.appendFixed(line, turnPower[i], 3).append(',');
                ShooterLog.appendFixed(line, goalX[i], 2).append(',');
                ShooterLog.appendFixed(line, goalY[i], 2).append(',');
                line.append(aimValid[i]).append(',');
                ShooterLog.appendFixed(line, turretCmd[i], 2).append(',');
                ShooterLog.appendFixed(line, turretEst[i], 2).append(',');
                ShooterLog.appendFixed(line, distance[i], 2).append(',');
                ShooterLog.appendFixed(line, targetDistance[i], 2).append(',');
                ShooterLog.appendFixed(line, launchVx[i], 2).append(',');
                ShooterLog.appendFixed(line, launchVy[i], 2).append(',');
                ShooterLog.appendFixed(line, rpmTarget[i], 1).append(',');
                ShooterLog.appendFixed(line, rpm[i], 1).append(',');
                line.append(feeding[i]).append(',');
                line.append(shots[i]).append(',');
                line.append(mark[i]).append(',');
                ShooterLog.appendFixed(line, forwardPower[i], 3).append(',');
                ShooterLog.appendFixed(line, strafePower[i], 3).append(',');
                ShooterLog.appendFixed(line, motionMiss[i], 2).append(',');
                line.append(fireHeld[i]).append('\n');
                out.append(line);
            }
        } finally {
            out.close();
        }
    }
}
