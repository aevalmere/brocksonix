package org.firstinspires.ftc.teamcode.robot.shot;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.util.LookupTable;

/**
 * Shot and pass lookup tables. Each row is {distance to the target in inches, value}. Values in
 * between are interpolated, and past either end a table gives its end value. Every number here is
 * a placeholder for the topspin undershooter (fixed hood): fill them from real shots
 * (TUNING_GUIDE.md, step 7).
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

    // TODO(7): Shooter Test: stand at each distance (the screen shows it), trim RPM until shots score, put it in that row. Add rows where the RPM changes fast.
    /**
     * Flywheel RPM by distance to the aim point, for the topspin undershooter's fixed hood.
     * The distance is the one the shot solver aims at: the cell shifted by AIM_SHIFT_IN, and with
     * LEAD on, led for the robot's motion.
     * Measured (Dec 8 2026, Shooter Test, on the current shooter; distances to the aim point):
     * 28.4 in = red/blue center line (x 70.75), back of the robot on the first tile line from the
     * far wall, intake toward the HIVE, 27 deg off the front: 4100.
     * 39.9 in = pose 74.2, 126.0 on blue, 14 deg off the front: 3200.
     * 50.3 in = red/blue center line, back on the far wall, intake toward the HIVE, 15 deg: 3450.
     * 70.2 in = the GARDEN corner on the far wall, same heading, back in the corner, 47 deg: 3750.
     * The RPM is lowest near 40-45 in and climbs fast closer in: with a fixed hood, a close shot
     * has to rise steeply to the opening's height, so the ball needs more speed. The other rows
     * come from a fixed-angle, no-drag model fitted to the four shots
     * (RPM = sqrt(d^2 / (a d - b)), least squares), with the model's misses at the measured shots
     * blended in between them, so the curve goes through each measured row. In the model no speed
     * reaches the opening below about 22 in, and 24 in needs more than the wheel's top speed.
     * Past 70.2 in the table holds 3750. The older 31 and 47 in shots (3700, 4500) were on the
     * old shooter and are replaced.
     */
    public static double[][] SHOT_RPM = {
            {26, 4750},
            {28.4, 4100},
            {32, 3625},
            {35, 3410},
            {39.9, 3200},
            {45, 3300},
            {50.3, 3450},
            {60, 3580},
            {70.2, 3750},
    };

    // TODO(7): Set to the closest and farthest distances where SHOT_RPM's shots really score.
    /** Shots fire only from this far to this far from the cell, in inches (OUT_OF_RANGE outside). */
    public static double SHOT_MIN_DISTANCE = 20;
    public static double SHOT_MAX_DISTANCE = 72;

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
     * Placeholder: a guess until measured.
     */
    public static double AIM_SHIFT_IN = 2.0;

    // TODO(11): Slow-motion video of shots at near, mid and far distances.
    /** Seconds from leaving the shooter to reaching the cell. */
    public static double[][] SHOT_FLIGHT_TIME = {
            {20, 0.45},
            {110, 0.90},
    };

    // TODO(7): Lower at long range if back-to-back balls miss because RPM hasn't recovered.
    /** Rail power while feeding a shot. */
    public static double[][] SHOT_FEED_POWER = {
            {20, 1.0},
            {110, 1.0},
    };

    // TODO(7): Main TeleOp, pick an up cell (driver 2 LB/RB) and fire from the other half: fill it from real passes, like SHOT_RPM. Check from the far end of the table that no pass can leave the field (G405).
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
