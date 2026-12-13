package org.firstinspires.ftc.teamcode.robot.shot;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.util.LookupTable;

/**
 * Shot and pass lookup tables. Each row is {distance to the target in inches, value}. Values in
 * between are interpolated, and past either end a table gives its end value. Apart from
 * SHOT_RPM's measured rows, every number here is worked out or a placeholder for the topspin
 * undershooter (fixed hood): fill them from real shots (TUNING_GUIDE.md, step 7).
 *
 * These are the numbers to tune live in Panels. Panels edits are lost when the
 * app restarts, so copy the final numbers back here.
 *
 * Panels can change the numbers but can't add or remove rows. To add a row,
 * edit the code. Keep the first column increasing from top to bottom: the
 * lookup assumes it, and a row out of order makes it skip rows or return a
 * wrong value with no error. orderProblem() checks this (Shooter Test and the
 * robot's warnings show it).
 */
@Configurable
public final class ShotTables {
    private ShotTables() {}

    // TODO(7): Shooter Test: stand at each distance (the screen shows it), trim RPM until shots score, put it in that row. Only 47.4 in is measured since the copper tape (Dec 12 2026); 35.6, 42.5 and 68.1 in were scored before it: shoot those three again first, then the autos' start pose (48.5 in, which scored at 3100 and now gets about 3245), near 38 in, near 55 in and past 75 in.
    /**
     * Flywheel RPM by distance to the aim point, for the topspin undershooter's fixed hood.
     * The distance is the one the shot solver aims at: the cell shifted by AIM_SHIFT_IN, and with
     * LEAD on, led for the robot's motion.
     * Measured with the new shooter (the four measured rows):
     * 35.6 in = pose 82.8, 122.8 on blue, straight in front of the FAR cell: 3925 scored, wheel
     * reading 3925 (Dec 12 2026, the LUT row line).
     * 42.5 in = straight in front of the cell, turret centre half a tile (11.8 in) off the wall
     * the cell faces, intake 90 deg from the goal: 3200 scored (Dec 11 2026).
     * 68.1 in = the Cross relocalize corner, pose 130.3, 135.4 on blue, FAR cell, 44 deg off the
     * front: 3250 scored, wheel reading 3257 (Dec 12 2026, the LUT row line).
     * 47.4 in = pose 86.2, 134.6 on blue, FAR cell, 3 deg off the front: 3250 scored, wheel
     * reading 3300 (Dec 12 2026, the LUT row line). The only row measured since the copper tape
     * went in the shooter (Dec 12 2026: less grip on the ball, so less spin and friction); the
     * three rows above were scored before the tape and are not rechecked.
     * It replaced a 48.5 in row at 3100 (Solo Auto's and Smart Auto's start pose, AUDIENCE cell,
     * scored there Dec 12 2026, with the tape), the user's call, Dec 12 2026: the two were 1.1 in
     * and 150 RPM apart. The table now gives about 3245 at the start pose; 3100 is still inside
     * the range the model says scores there. The table from before is in .claude/lut/ (local).
     * Every shot from before Dec 11 was the old shooter's and is dropped.
     * The other rows are worked out, not measured (nosnarcfit, Dec 12 2026; its project is in
     * .claude/nosnarcfit/): a flight model with gravity, drag and spin and the cell's opening
     * from the field CAD, fitted to the four measured shots, with the new shooter's CAD numbers
     * (ROBOT.md) and the flywheel's 2662 g cm^2. Each row's comment is the RPM range the model
     * says scores there and how unsure the row is. The RPM is lowest near 42.5 in, nearly flat
     * out to 68 in, and climbs steeply closer in (725 RPM from 42.5 to 35.6 in): with a fixed
     * hood a close shot has to rise steeply to the opening. Closer than 34 in the model is not
     * usable (+/- 400 and worse), so the table starts there. Past 82 in the table holds 3465.
     */
    public static double[][] SHOT_RPM = {
            {34.0, 4220},   // model: scores 3890 to 4620, +/- 260
            {35.0, 4015},   // model: scores 3675 to 4370, +/- 189
            {35.6, 3925},   // measured Dec 12, before the tape. Model: scores 3575 to 4255
            {37.0, 3700},   // model: scores 3405 to 4040, +/- 119
            {39.0, 3470},   // model: scores 3245 to 3830, +/- 88
            {42.5, 3200},   // measured Dec 11, before the tape. Model: scores 3095 to 3615
            {47.4, 3250},   // measured Dec 12, with the tape (in front of the FAR cell). Model: scores 3015 to 3470
            {59.0, 3215},   // model: scores 3040 to 3405, +/- 72
            {68.1, 3250},   // measured Dec 12, before the tape. Model: scores 3135 to 3460
            {82.0, 3465},   // model: scores 3320 to 3605, +/- 89
    };

    // TODO(7): Set to the closest and farthest distances where SHOT_RPM's shots really score.
    /**
     * Shots fire only from this far to this far from the cell, in inches (OUT_OF_RANGE outside).
     * 34: the closest row the model can be trusted at all, 1.6 in inside the closest measured shot. 82: the last
     * row, 14 in past the farthest measured shot.
     */
    public static double SHOT_MIN_DISTANCE = 34;
    public static double SHOT_MAX_DISTANCE = 82;

    // TODO(7): Set to the RPM the robot shoots at most, so the wheel is near speed when the first aim comes. 2200 scored in Shooter Test one tile off the GARDEN at the AUDIENCE cell.
    /**
     * The wheel spins from Start to the end of the OpMode (Robot.update()). Before the first aim
     * (no alliance yet, a NaN pose, the wrong half with passing off) it spins at this RPM; after
     * that it keeps the last aim's RPM. The wheel is heavy, so spinning up from 0 is slow.
     */
    public static double IDLE_RPM = 2200;

    // TODO(7): Fire from the GARDEN corner and from straight beside the HIVE. Balls hit the near side of the opening = raise it; bounce off the far wall and out = lower it. 0 turns the shift off.
    /**
     * Aim shift across the cell's opening, in inches. A shot from the side aims this far toward the
     * HIVE side wall on the far side of the opening, the wall that faces the robot, times how far off
     * head-on the shot is (sine of the angle): 0 head-on, all of it from straight beside the cell.
     * Turret, distance and RPM all use the shifted point.
     * The shift never goes past the HIVE wall (Field.CELL_OPENING_HALF_WIDTH), whatever this is set to.
     * Placeholder: a guess until measured. 3.5 since Dec 13 2026 (was 2.0), the user's call: aim 1.5 in. further out.
     */
    public static double AIM_SHIFT_IN = 3.5;

    // TODO(11): Slow-motion video of shots at near, mid and far distances.
    /**
     * Seconds from leaving the shooter to reaching the cell. Not measured: these are the flight
     * times of SHOT_RPM's rows in the same model (nosnarcfit, Dec 12 2026, four measured shots).
     */
    public static double[][] SHOT_FLIGHT_TIME = {
            {34.0, 0.23},
            {35.0, 0.24},
            {35.6, 0.25},
            {37.0, 0.28},
            {39.0, 0.31},
            {42.5, 0.35},
            {47.4, 0.40},
            {59.0, 0.50},
            {68.1, 0.56},
            {82.0, 0.64},
    };

    // TODO(7): Lower at long range if back-to-back balls miss because RPM hasn't recovered.
    /** Rail power while feeding a shot (the transfer and the intake). 0.6 since Dec 12 2026, was 0.9 (the user's call). */
    public static double[][] SHOT_FEED_POWER = {
            {20, 0.6},
            {110, 0.6},
    };

    // TODO(7): Remote Tune, set an up cell (`upcell`) and fire from the other half (Main TeleOp never passes now): fill it from real passes, like SHOT_RPM. Check from the far end of the table that no pass can leave the field (G405).
    /**
     * Flywheel RPM for a pass that lands at the pass target from this distance.
     * Outside this table's distances (G405) a pass is out of range and doesn't fire.
     */
    public static double[][] PASS_RPM = {
            {24, 1500},
            {165, 3200},
    };

    // TODO(7): Lower it if back-to-back passes land short or scatter.
    /** Rail power while feeding a pass. */
    public static double[][] PASS_FEED_POWER = {
            {24, 1.0},
            {165, 1.0},
    };

    /** SHOT_RPM at this distance to the aim point. */
    public static double shotRpm(double distance) {
        return LookupTable.at(SHOT_RPM, distance);
    }

    /**
     * Where a shot from (x, y) aims: the cell moved AIM_SHIFT_IN x sin(angle off front) along x,
     * away from the robot's side, toward the HIVE wall that faces it. Head-on it is the cell.
     * The shift is held within Field.CELL_OPENING_HALF_WIDTH, so the point is always on the HIVE:
     * inside the opening, at most on one of its side walls.
     */
    public static Pose shiftedAim(double x, double y, Pose cell) {
        double angle = Math.toRadians(angleOffFront(x, y, cell));
        double away = x < cell.x() ? 1 : -1;
        double shift = away * AIM_SHIFT_IN * Math.sin(angle);
        double wall = Field.CELL_OPENING_HALF_WIDTH;
        shift = Math.max(-wall, Math.min(wall, shift));
        return new Pose(cell.x() + shift, cell.y());
    }

    /**
     * Degrees between the cell's front and the line from the cell to (x, y): 0 = straight in front,
     * 180 = straight behind, the same on either side. A cell on the far half faces the far wall
     * (+y), one on the audience half the audience wall (-y). This holds for both alliances, since
     * the cells only move in x.
     */
    public static double angleOffFront(double x, double y, Pose cell) {
        double dx = x - cell.x();
        double dy = y - cell.y();
        double length = Math.hypot(dx, dy);
        if (length < 1e-9) return 0;
        double front = cell.y() > Field.SIZE / 2 ? 1 : -1;
        return Math.toDegrees(Math.acos(Range.clip(front * dy / length, -1, 1)));
    }

    /** Null if every table is in order, otherwise a message naming the first one that isn't. */
    public static String orderProblem() {
        if (!increasing(SHOT_RPM)) return "SHOT_RPM distances are not increasing";
        if (!increasing(SHOT_FLIGHT_TIME)) return "SHOT_FLIGHT_TIME distances are not increasing";
        if (!increasing(SHOT_FEED_POWER)) return "SHOT_FEED_POWER distances are not increasing";
        if (!increasing(PASS_RPM)) return "PASS_RPM distances are not increasing";
        if (!increasing(PASS_FEED_POWER)) return "PASS_FEED_POWER distances are not increasing";
        return null;
    }

    private static boolean increasing(double[][] table) {
        for (int i = 1; i < table.length; i++) {
            // Written as "not greater" so a NaN counts as out of order too.
            if (!(table[i][0] > table[i - 1][0])) return false;
        }
        return true;
    }
}
