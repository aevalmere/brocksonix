package org.firstinspires.ftc.teamcode.robot.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Cell;
import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.util.Angles;
import org.firstinspires.ftc.teamcode.util.LookupTable;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.ArrayDeque;

/**
 * Shooting on the move, closed loop: a made-up robot drives in front of the FAR cell while
 * ShotSolver aims, and every ball the code would let go is flown to where it lands.
 *
 * The world here is not the one the code believes in, on purpose: the robot is slower than
 * DrivePredictor's top speeds, brakes quicker than it speeds up, turns slower than TurnPredictor
 * says, its readings jump like the Dec 10 2026 logs, the turret answers after a delay that is
 * not TURRET_LATENCY_SEC, and the wheel runs behind its target. A ball leaves at any millisecond,
 * with the turret where it really points and the wheel at its real speed, keeps the robot's
 * real velocity, and lands by the same tables the code aims with (so a standing shot is exact
 * and only the motion is on trial). It scores inside the opening: SCORE_ACROSS to either side,
 * SCORE_DEPTH short or long.
 *
 * A ball is let go when the code says so the way Robot does: the aim valid and steady (the
 * motion gate) and the turret's estimate on target. The wheel's speed is not asked, as in the
 * middle of a burst.
 *
 * Not the real robot: the numbers of this world are guesses. What it proves is the math, the
 * signs, the frames and the timing, and that the gate holds back what the aim can't make.
 */
public class MoveShotFlightTest {
    private static final double LOOP = 0.02;
    private static final double STEP = 0.001;
    /** How far the ball's centre may land from the cell's centre across the opening: half the opening less the ball. */
    private static final double SCORE_ACROSS = Field.CELL_OPENING_HALF_WIDTH - 1.4;
    /** And short or long. A guess, the same one tools/sotm_tune.py makes. */
    private static final double SCORE_DEPTH = 4;

    // The world's own numbers (DrivePredictor has 85, 70 and 0.25; TurnPredictor 633 and 0.128).
    private static final double TRUE_FORWARD = 76;
    private static final double TRUE_STRAFE = 61;
    private static final double TRUE_SPEED_UP_TAU = 0.32;
    private static final double TRUE_BRAKE_TAU = 0.18;
    private static final double TRUE_TURN_DEG_PER_SEC = 560;
    private static final double TRUE_TURN_TAU = 0.15;
    /** The turret starts moving this long after a command (ShotSolver.TURRET_LATENCY_SEC is 0.08), then turns at TURRET_SPEED. */
    private static final double TRUE_TURRET_DELAY = 0.06;
    private static final double TURRET_SPEED = 300;
    private static final double ON_TARGET_DEG = 3;
    private static final double TRUE_WHEEL_TAU = 0.1;

    private boolean lead, predict, gate;
    private double aimShift, minDistance, maxDistance;
    private double[][] shotRpm, flightTime;
    /** Every number the runs depend on, as it was, so retuning the robot can't break (or be broken by) this test. */
    private double[] tuned;

    private static double[] tunedNumbers() {
        return new double[]{
                ShotSolver.TURRET_LATENCY_SEC, ShotSolver.RELEASE_LATENCY_SEC, ShotSolver.VELOCITY_LATENCY_SEC,
                ShotSolver.ACCEL_FILTER, ShotSolver.MAX_ACCEL, ShotSolver.MAX_ANGULAR_ACCEL, ShotSolver.FLIGHT_TIME_SCALE,
                ShotSolver.STILL_SPEED, ShotSolver.STILL_TURN_DEG_PER_SEC, ShotSolver.TURN_RATE_FILTER,
                ShotSolver.FLIGHT_TIME_ERROR, ShotSolver.TIMING_ERROR_SEC, ShotSolver.MAX_MOTION_MISS_IN,
                ShotSolver.WHEEL_LAG_SEC, ShotSolver.WHEEL_BEHIND_RPM,
                DrivePredictor.MAX_FORWARD_SPEED, DrivePredictor.MAX_STRAFE_SPEED, DrivePredictor.TIME_CONSTANT_SEC,
                TurnPredictor.MAX_TURN_RATE_DEG_PER_SEC, TurnPredictor.TURN_TIME_CONSTANT_SEC};
    }

    private static void setTunedNumbers(double[] n) {
        ShotSolver.TURRET_LATENCY_SEC = n[0];
        ShotSolver.RELEASE_LATENCY_SEC = n[1];
        ShotSolver.VELOCITY_LATENCY_SEC = n[2];
        ShotSolver.ACCEL_FILTER = n[3];
        ShotSolver.MAX_ACCEL = n[4];
        ShotSolver.MAX_ANGULAR_ACCEL = n[5];
        ShotSolver.FLIGHT_TIME_SCALE = n[6];
        ShotSolver.STILL_SPEED = n[7];
        ShotSolver.STILL_TURN_DEG_PER_SEC = n[8];
        ShotSolver.TURN_RATE_FILTER = n[9];
        ShotSolver.FLIGHT_TIME_ERROR = n[10];
        ShotSolver.TIMING_ERROR_SEC = n[11];
        ShotSolver.MAX_MOTION_MISS_IN = n[12];
        ShotSolver.WHEEL_LAG_SEC = n[13];
        ShotSolver.WHEEL_BEHIND_RPM = n[14];
        DrivePredictor.MAX_FORWARD_SPEED = n[15];
        DrivePredictor.MAX_STRAFE_SPEED = n[16];
        DrivePredictor.TIME_CONSTANT_SEC = n[17];
        TurnPredictor.MAX_TURN_RATE_DEG_PER_SEC = n[18];
        TurnPredictor.TURN_TIME_CONSTANT_SEC = n[19];
    }

    @Before
    public void remember() {
        lead = ShotSolver.LEAD;
        predict = ShotSolver.PREDICT;
        gate = ShotSolver.MOTION_GATE;
        aimShift = ShotTables.AIM_SHIFT_IN;
        minDistance = ShotTables.SHOT_MIN_DISTANCE;
        maxDistance = ShotTables.SHOT_MAX_DISTANCE;
        shotRpm = ShotTables.SHOT_RPM;
        flightTime = ShotTables.SHOT_FLIGHT_TIME;
        tuned = tunedNumbers();
        // The values the code shipped with on Dec 13 2026, in tunedNumbers()'s order.
        setTunedNumbers(new double[]{0.08, 0.03, 0, 0.8, 560, 20, 1, 2.5, 15, 0.5, 0.15, 0.03, 4, 0.15, 150,
                85, 70, 0.25, 633, 0.128});
        ShotSolver.LEAD = true;
        ShotSolver.PREDICT = true;
        ShotSolver.MOTION_GATE = true;
        // Straight at the cell's centre, so a landing is judged against the middle of the opening.
        ShotTables.AIM_SHIFT_IN = 0;
        // One RPM for one distance, so the world can turn the wheel's real speed back into a range.
        ShotTables.SHOT_RPM = new double[][]{{30, 2800}, {90, 4000}};
        ShotTables.SHOT_FLIGHT_TIME = new double[][]{{30, 0.25}, {90, 0.65}};
        ShotTables.SHOT_MIN_DISTANCE = 30;
        ShotTables.SHOT_MAX_DISTANCE = 90;
    }

    @After
    public void putBack() {
        ShotSolver.LEAD = lead;
        ShotSolver.PREDICT = predict;
        ShotSolver.MOTION_GATE = gate;
        setTunedNumbers(tuned);
        ShotTables.AIM_SHIFT_IN = aimShift;
        ShotTables.SHOT_MIN_DISTANCE = minDistance;
        ShotTables.SHOT_MAX_DISTANCE = maxDistance;
        ShotTables.SHOT_RPM = shotRpm;
        ShotTables.SHOT_FLIGHT_TIME = flightTime;
    }

    /** Robot-centric stick powers at a time, as Drive.manualPowers() gives them. */
    private interface Sticks {
        DrivePowers at(double seconds);
    }

    /** What a run did. */
    private static class Result {
        int loops, heldLoops, gateLoops, balls, scored;
        double worstAcross, worstDepth, topSpeed;

        double scoredShare() {
            return balls == 0 ? 0 : (double) scored / balls;
        }

        double firingShare() {
            return (double) (loops - heldLoops) / loops;
        }

        @Override
        public String toString() {
            return String.format("%d of %d balls scored, worst %.1f in across and %.1f in deep, fire held %d of %d loops (%d by the motion gate), top speed %.0f in/s",
                    scored, balls, worstAcross, worstDepth, heldLoops, loops, gateLoops, topSpeed);
        }
    }

    /**
     * Drives the sticks for `seconds` from a start pose and flies every ball let go.
     *
     * @param withSticks true: the solver gets a DrivePredictor, as in TeleOp. false: as in auto.
     */
    private static Result run(double startX, double startY, double startHeading, double seconds, Sticks sticks, boolean withSticks) {
        Pose cell = Field.cellTarget(Alliance.RED, Cell.FAR);
        ShotSolver solver = new ShotSolver();
        DrivePredictor predictor = new DrivePredictor();
        Result result = new Result();

        // The truth.
        double x = startX, y = startY, heading = startHeading;
        double vx = 0, vy = 0, omega = 0;
        ShotSolution first = solver.solveStill(new Pose(x, y, heading), cell);
        double turret = first.turretDeg;
        double rpm = first.rpm;
        // What the code has.
        double turretEstimate = turret;
        double command = turret;
        ArrayDeque<double[]> sent = new ArrayDeque<>();
        double arrived = turret;
        long noise = 12345;

        int loops = (int) Math.round(seconds / LOOP);
        for (int loop = 0; loop < loops; loop++) {
            double now = loop * LOOP;
            DrivePowers powers = sticks.at(now);

            // The code's loop, as Robot.update() runs it. The readings jump around like the real ones.
            noise = noise * 6364136223846793005L + 1442695040888963407L;
            double jumpX = ((noise >>> 20) % 2001 - 1000) / 1000.0;
            double jumpY = ((noise >>> 34) % 2001 - 1000) / 1000.0;
            double jumpTurn = ((noise >>> 48) % 2001 - 1000) / 1000.0 * 0.3;
            Pose pose = new Pose(x, y, heading);
            Velocity measured = new Velocity(vx + jumpX, vy + jumpY, omega + jumpTurn);
            predictor.update(powers, heading, LOOP);
            // Turret.readSensors(): the estimate follows the last command at the servo's speed.
            turretEstimate += clip(Angles.wrapDegrees(command - turretEstimate), TURRET_SPEED * LOOP);
            ShotSolution aim = solver.solve(pose, measured, cell, withSticks ? predictor : null, now);
            command = aim.turretDeg;
            sent.add(new double[]{now + TRUE_TURRET_DELAY, command});
            boolean onTarget = Math.abs(Angles.wrapDegrees(command - turretEstimate)) < ON_TARGET_DEG;
            boolean fire = aim.valid && aim.steady && onTarget;
            result.loops++;
            if (!fire) result.heldLoops++;
            if (!aim.steady) result.gateLoops++;

            // The world, a millisecond at a time, until the next loop.
            double scale = DrivePredictor.wheelScale(powers);
            double forward = powers.forward() * scale * TRUE_FORWARD;
            double left = powers.strafe() * scale * TRUE_STRAFE;
            double askedTurn = Math.toRadians(powers.turn() * scale * TRUE_TURN_DEG_PER_SEC);
            for (int step = 0; step < (int) Math.round(LOOP / STEP); step++) {
                double time = now + step * STEP;
                double askedVx = forward * Math.cos(heading) - left * Math.sin(heading);
                double askedVy = forward * Math.sin(heading) + left * Math.cos(heading);
                boolean braking = Math.hypot(askedVx, askedVy) < Math.hypot(vx, vy);
                double tau = braking ? TRUE_BRAKE_TAU : TRUE_SPEED_UP_TAU;
                vx += (askedVx - vx) * STEP / tau;
                vy += (askedVy - vy) * STEP / tau;
                omega += (askedTurn - omega) * STEP / TRUE_TURN_TAU;
                x += vx * STEP;
                y += vy * STEP;
                heading += omega * STEP;
                result.topSpeed = Math.max(result.topSpeed, Math.hypot(vx, vy));

                while (!sent.isEmpty() && sent.peek()[0] <= time) arrived = sent.poll()[1];
                turret += clip(Angles.wrapDegrees(arrived - turret), TURRET_SPEED * STEP);
                rpm += (aim.rpm - rpm) * STEP / TRUE_WHEEL_TAU;

                if (!fire) continue;
                // A ball leaves now. In the robot's frame it flies along the turret as far as the wheel's
                // speed carries it; on the field it also keeps the robot's velocity for the whole flight.
                double range = rangeFor(rpm);
                double flight = LookupTable.at(ShotTables.SHOT_FLIGHT_TIME, range);
                double direction = heading + Math.toRadians(turret);
                double landX = x + Math.cos(direction) * range + vx * flight;
                double landY = y + Math.sin(direction) * range + vy * flight;
                double across = Math.abs(landX - cell.x());
                double depth = Math.abs(landY - cell.y());
                result.balls++;
                if (across <= SCORE_ACROSS && depth <= SCORE_DEPTH) result.scored++;
                result.worstAcross = Math.max(result.worstAcross, across);
                result.worstDepth = Math.max(result.worstDepth, depth);
            }
        }
        return result;
    }

    private static double clip(double value, double most) {
        return Math.max(-most, Math.min(most, value));
    }

    /** How far the wheel throws at this speed: SHOT_RPM read backward (it is one straight line here). */
    private static double rangeFor(double rpm) {
        double[] near = ShotTables.SHOT_RPM[0];
        double[] far = ShotTables.SHOT_RPM[1];
        return near[0] + (rpm - near[1]) * (far[0] - near[0]) / (far[1] - near[1]);
    }

    // The FAR cell is at (58, 87.25) and opens toward +y. Every run starts on that side of it,
    // facing -y (at the cell), so "left" on the sticks is +x on the field.
    private static final double FACING_CELL = -Math.PI / 2;

    private static Sticks hold(final double forward, final double left, final double turn) {
        return new Sticks() {
            @Override
            public DrivePowers at(double seconds) {
                return new DrivePowers(forward, left, turn);
            }
        };
    }

    /** The powers until `until`, then the sticks let go. */
    private static Sticks thenLetGo(final double forward, final double left, final double until) {
        return new Sticks() {
            @Override
            public DrivePowers at(double seconds) {
                return seconds < until ? new DrivePowers(forward, left, 0) : DrivePowers.zero();
            }
        };
    }

    private static void assertAllScore(String what, Result r, double leastFiringShare) {
        // Shows in the test report (TeamCode/build/reports/tests), for when a number here is retuned.
        System.out.println(what + ": " + r);
        assertTrue(what + ": " + r, r.balls > 0);
        assertEquals(what + ": " + r, r.balls, r.scored);
        assertTrue(what + ": fired too little, " + r, r.firingShare() >= leastFiringShare);
    }

    @Test
    public void standingStillEveryBallScores() {
        Result r = run(40, 135, FACING_CELL, 1.0, hold(0, 0, 0), true);
        assertAllScore("standing", r, 1.0);
        assertTrue(r.toString(), r.worstAcross < 0.5 && r.worstDepth < 0.5);
    }

    @Test
    public void drivingAcrossInFrontOfTheCellScores() {
        // About 30 in/s along the far wall, from one side of the cell to the other, 46 in. out.
        Result r = run(35, 133, FACING_CELL, 1.6, hold(0, 0.5, 0), true);
        assertTrue(r.toString(), r.topSpeed > 25);
        assertAllScore("across", r, 0.6);

        // The same drive the other way, and without the sticks (auto's predictor).
        assertAllScore("across, other way", run(81, 133, FACING_CELL, 1.6, hold(0, -0.5, 0), true), 0.6);
        assertAllScore("across, no sticks", run(35, 133, FACING_CELL, 1.6, hold(0, 0.5, 0), false), 0.5);
    }

    @Test
    public void withoutTheLeadTheSameDriveMisses() {
        // What the test is worth: with everything off, the balls from that drive land past the cell.
        ShotSolver.LEAD = false;
        ShotSolver.PREDICT = false;
        ShotSolver.MOTION_GATE = false;
        Result r = run(35, 133, FACING_CELL, 1.6, hold(0, 0.5, 0), true);
        assertTrue(r.toString(), r.balls > 1000);
        assertTrue(r.toString(), r.scoredShare() < 0.5);

        // And with the gate back on, it holds those balls instead of throwing them.
        ShotSolver.MOTION_GATE = true;
        Result gated = run(35, 133, FACING_CELL, 1.6, hold(0, 0.5, 0), true);
        assertEquals(gated.toString(), gated.balls, gated.scored);
        assertTrue(gated.toString(), gated.firingShare() < 0.5);
    }

    @Test
    public void drivingStraightAtTheCellAndAwayScores() {
        assertAllScore("closing", run(58, 150, FACING_CELL, 1.2, hold(0.3, 0, 0), true), 0.6);
        assertAllScore("backing away", run(58, 125, FACING_CELL, 1.2, hold(-0.3, 0, 0), true), 0.6);
    }

    @Test
    public void aDiagonalDriveScores() {
        assertAllScore("diagonal", run(40, 145, FACING_CELL, 1.4, hold(0.2, 0.35, 0), true), 0.5);
    }

    @Test
    public void lettingGoAndFiringAsItStopsScores() {
        // Fast across the front, then the sticks let go 0.9 s in: every ball let go on the way
        // down to a stop has to score, and once stopped all of them fire.
        Result r = run(30, 133, FACING_CELL, 2.2, thenLetGo(0, 0.8, 0.9), true);
        assertTrue(r.toString(), r.topSpeed > 40);
        assertAllScore("brake, from the sticks", r, 0.4);
        // Auto's predictor sees the brake later; the gate has to cover that.
        assertAllScore("brake, no sticks", run(30, 133, FACING_CELL, 2.2, thenLetGo(0, 0.8, 0.9), false), 0.3);
    }

    @Test
    public void pullingAwayFromRestScores() {
        assertAllScore("launch", run(58, 133, FACING_CELL, 1.2, hold(0, 0.6, 0), true), 0.3);
    }

    @Test
    public void turningWhileDrivingScores() {
        // A slow turn (about 60 deg/s) on top of a slow drive across.
        assertAllScore("turning", run(45, 133, FACING_CELL, 1.4, hold(0, 0.3, 0.11), true), 0.5);
    }

    @Test
    public void aFastSpinHoldsFire() {
        // Spinning on the spot at full stick: the turret can't keep up and no timing is good enough.
        Result r = run(58, 133, FACING_CELL, 1.5, hold(0, 0, 1), true);
        assertEquals(r.toString(), r.balls, r.scored);
        assertTrue(r.toString(), r.firingShare() < 0.3);
        // Held by the gate itself, not only by a turret that can't keep up.
        assertTrue(r.toString(), r.gateLoops > r.loops * 0.6);
    }

    @Test
    public void stoppedButStillTurningInAutoIsNotLedBackward() {
        // No sticks for the solver. A hard stop while the robot keeps turning slowly (about 28 deg/s,
        // over STILL_TURN_DEG_PER_SEC): the balls let go right after the stop must still score.
        Sticks stopStillTurning = new Sticks() {
            @Override
            public DrivePowers at(double seconds) {
                return new DrivePowers(0, seconds < 0.9 ? 0.8 : 0, 0.05);
            }
        };
        Result r = run(30, 133, FACING_CELL, 2.4, stopStillTurning, false);
        assertAllScore("auto, brake", r, 0.3);
        assertTrue(r.toString(), r.worstAcross < SCORE_ACROSS - 1);
    }
}
