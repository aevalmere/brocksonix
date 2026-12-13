package org.firstinspires.ftc.teamcode.robot.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Cell;
import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.util.Angles;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/**
 * ShotSolver: with PREDICT off the shot is the plain static one (and LEAD's aim point)
 * from where the robot is now, with PREDICT on a robot braking to a stop gets no lead
 * the wrong way, and the turret aims from the turret's horizon while the distance and
 * LEAD use the ball's release, each with the virtual goal of its own moment. A standing robot
 * gets the plain shot whatever its readings say, the motion gate holds a shot the robot moves
 * too hard for (and never a standing one), and in TeleOp the sticks tell PREDICT about a brake
 * before the velocity shows it.
 */
public class ShotSolverTest {
    private static final double EPS = 1e-9;
    private static final double DT = 0.02;
    // The same at every distance, so LEAD's aim point is easy to work out by hand.
    private static final double FLIGHT_TIME = 0.5;

    private boolean lead, predict, useAccel;
    private double turretLatency, releaseLatency, velocityLatency, accelFilter, maxAccel, maxAngularAccel;
    private int leadIterations;
    private double[][] shotFlightTime, shotFeedPower, shotRpm;
    private double minDistance, maxDistance, aimShift;
    private boolean motionGate, driveEnabled;
    private double flightTimeScale, stillSpeed, stillTurn, turnRateFilter, flightTimeError, timingError, maxMiss, wheelLag, wheelBehind;
    private double driveForward, driveStrafe, driveTau;

    @Before
    public void remember() {
        lead = ShotSolver.LEAD;
        predict = ShotSolver.PREDICT;
        useAccel = ShotSolver.USE_ACCEL;
        turretLatency = ShotSolver.TURRET_LATENCY_SEC;
        releaseLatency = ShotSolver.RELEASE_LATENCY_SEC;
        velocityLatency = ShotSolver.VELOCITY_LATENCY_SEC;
        accelFilter = ShotSolver.ACCEL_FILTER;
        maxAccel = ShotSolver.MAX_ACCEL;
        maxAngularAccel = ShotSolver.MAX_ANGULAR_ACCEL;
        leadIterations = ShotSolver.LEAD_ITERATIONS;
        shotFlightTime = ShotTables.SHOT_FLIGHT_TIME;
        shotFeedPower = ShotTables.SHOT_FEED_POWER;
        shotRpm = ShotTables.SHOT_RPM;
        minDistance = ShotTables.SHOT_MIN_DISTANCE;
        maxDistance = ShotTables.SHOT_MAX_DISTANCE;
        aimShift = ShotTables.AIM_SHIFT_IN;
        motionGate = ShotSolver.MOTION_GATE;
        flightTimeScale = ShotSolver.FLIGHT_TIME_SCALE;
        stillSpeed = ShotSolver.STILL_SPEED;
        stillTurn = ShotSolver.STILL_TURN_DEG_PER_SEC;
        turnRateFilter = ShotSolver.TURN_RATE_FILTER;
        flightTimeError = ShotSolver.FLIGHT_TIME_ERROR;
        timingError = ShotSolver.TIMING_ERROR_SEC;
        maxMiss = ShotSolver.MAX_MOTION_MISS_IN;
        wheelLag = ShotSolver.WHEEL_LAG_SEC;
        wheelBehind = ShotSolver.WHEEL_BEHIND_RPM;
        driveEnabled = DrivePredictor.ENABLED;
        driveForward = DrivePredictor.MAX_FORWARD_SPEED;
        driveStrafe = DrivePredictor.MAX_STRAFE_SPEED;
        driveTau = DrivePredictor.TIME_CONSTANT_SEC;

        // Our own numbers, so these tests don't change when ShotTables is tuned.
        ShotTables.SHOT_RPM = new double[][]{{20, 2000}, {60, 2800}, {120, 4000}};
        ShotTables.SHOT_MIN_DISTANCE = 20;
        ShotTables.SHOT_MAX_DISTANCE = 120;
        // Off, so the aim math below is plain; aimShiftsTowardTheFarWallFromTheSide turns it on.
        ShotTables.AIM_SHIFT_IN = 0;
        ShotTables.SHOT_FLIGHT_TIME = new double[][]{{20, FLIGHT_TIME}, {120, FLIGHT_TIME}};
        ShotTables.SHOT_FEED_POWER = new double[][]{{20, 1.0}, {120, 1.0}};
        // The defaults, in case they were tuned.
        ShotSolver.LEAD = false;
        ShotSolver.PREDICT = false;
        ShotSolver.USE_ACCEL = true;
        ShotSolver.TURRET_LATENCY_SEC = 0.08;
        ShotSolver.RELEASE_LATENCY_SEC = 0.03;
        ShotSolver.VELOCITY_LATENCY_SEC = 0.06;
        ShotSolver.ACCEL_FILTER = 0.7;
        ShotSolver.MAX_ACCEL = 200;
        ShotSolver.MAX_ANGULAR_ACCEL = 20;
        ShotSolver.LEAD_ITERATIONS = 3;
        ShotSolver.MOTION_GATE = true;
        ShotSolver.FLIGHT_TIME_SCALE = 1;
        ShotSolver.STILL_SPEED = 2.5;
        ShotSolver.STILL_TURN_DEG_PER_SEC = 15;
        ShotSolver.TURN_RATE_FILTER = 0.5;
        ShotSolver.FLIGHT_TIME_ERROR = 0.15;
        ShotSolver.TIMING_ERROR_SEC = 0.03;
        ShotSolver.MAX_MOTION_MISS_IN = 4;
        ShotSolver.WHEEL_LAG_SEC = 0.15;
        ShotSolver.WHEEL_BEHIND_RPM = 150;
        DrivePredictor.ENABLED = true;
        DrivePredictor.MAX_FORWARD_SPEED = 85;
        DrivePredictor.MAX_STRAFE_SPEED = 70;
        DrivePredictor.TIME_CONSTANT_SEC = 0.25;
    }

    @After
    public void putBack() {
        ShotSolver.LEAD = lead;
        ShotSolver.PREDICT = predict;
        ShotSolver.USE_ACCEL = useAccel;
        ShotSolver.TURRET_LATENCY_SEC = turretLatency;
        ShotSolver.RELEASE_LATENCY_SEC = releaseLatency;
        ShotSolver.VELOCITY_LATENCY_SEC = velocityLatency;
        ShotSolver.ACCEL_FILTER = accelFilter;
        ShotSolver.MAX_ACCEL = maxAccel;
        ShotSolver.MAX_ANGULAR_ACCEL = maxAngularAccel;
        ShotSolver.LEAD_ITERATIONS = leadIterations;
        ShotTables.SHOT_FLIGHT_TIME = shotFlightTime;
        ShotTables.SHOT_FEED_POWER = shotFeedPower;
        ShotTables.SHOT_RPM = shotRpm;
        ShotTables.SHOT_MIN_DISTANCE = minDistance;
        ShotTables.SHOT_MAX_DISTANCE = maxDistance;
        ShotTables.AIM_SHIFT_IN = aimShift;
        ShotSolver.MOTION_GATE = motionGate;
        ShotSolver.FLIGHT_TIME_SCALE = flightTimeScale;
        ShotSolver.STILL_SPEED = stillSpeed;
        ShotSolver.STILL_TURN_DEG_PER_SEC = stillTurn;
        ShotSolver.TURN_RATE_FILTER = turnRateFilter;
        ShotSolver.FLIGHT_TIME_ERROR = flightTimeError;
        ShotSolver.TIMING_ERROR_SEC = timingError;
        ShotSolver.MAX_MOTION_MISS_IN = maxMiss;
        ShotSolver.WHEEL_LAG_SEC = wheelLag;
        ShotSolver.WHEEL_BEHIND_RPM = wheelBehind;
        DrivePredictor.ENABLED = driveEnabled;
        DrivePredictor.MAX_FORWARD_SPEED = driveForward;
        DrivePredictor.MAX_STRAFE_SPEED = driveStrafe;
        DrivePredictor.TIME_CONSTANT_SEC = driveTau;
    }

    @Test
    public void rpmComesFromTheDistanceToTheAimPoint() {
        // Interpolated between rows, and the end rows past either end.
        assertEquals(2400, ShotTables.shotRpm(40), EPS);
        assertEquals(2000, ShotTables.shotRpm(5), EPS);
        assertEquals(4000, ShotTables.shotRpm(200), EPS);

        // The solver looks it up at the distance it aims at: LEAD's aim point with LEAD on.
        Pose robot = new Pose(30, 40, 0);
        Velocity velocity = new Velocity(20, -10, 0);
        Pose target = new Pose(110, 100, 0);
        ShotSolution still = new ShotSolver().solveShot(robot, velocity, target);
        assertEquals(ShotTables.shotRpm(100), still.rpm, EPS);
        ShotSolver.LEAD = true;
        ShotSolution led = new ShotSolver().solveShot(robot, velocity, target);
        assertEquals(ShotTables.shotRpm(led.distance), led.rpm, EPS);
        assertTrue(led.rpm < still.rpm);
    }

    @Test
    public void aimShiftsTowardTheFarWallFromTheSide() {
        ShotTables.AIM_SHIFT_IN = 2;
        Pose cell = Field.cellTarget(Alliance.RED, Cell.AUDIENCE);
        // Head-on: no shift.
        assertEquals(58, ShotTables.shiftedAim(58, 7.99, cell).x(), EPS);
        // From straight beside it on the red side (-x): the full 2 in., toward +x.
        Pose beside = ShotTables.shiftedAim(20, 54.25, cell);
        assertEquals(60, beside.x(), EPS);
        assertEquals(54.25, beside.y(), EPS);
        // From the GARDEN corner: 2 x sin(48.3 deg), still toward +x; from the other side, toward -x.
        assertEquals(58 + 2 * Math.sin(Math.toRadians(ShotTables.angleOffFront(23.58, 23.58, cell))),
                ShotTables.shiftedAim(23.58, 23.58, cell).x(), EPS);
        assertTrue(ShotTables.shiftedAim(90, 30, cell).x() < 58);

        // A huge shift stops at the HIVE wall on the far side of the opening.
        ShotTables.AIM_SHIFT_IN = 50;
        assertEquals(58 + Field.CELL_OPENING_HALF_WIDTH, ShotTables.shiftedAim(20, 54.25, cell).x(), EPS);
        ShotTables.AIM_SHIFT_IN = 2;

        // The solver aims the turret at the shifted point.
        ShotSolution shot = new ShotSolver().solveShot(new Pose(20, 54.25, 0), new Velocity(0, 0, 0), cell);
        assertEquals(0, shot.turretDeg, EPS);
        assertEquals(40, shot.distance, EPS);
    }

    @Test
    public void aimPointNeverLeavesTheHive() {
        Pose[] cells = {
                Field.cellTarget(Alliance.RED, Cell.AUDIENCE), Field.cellTarget(Alliance.RED, Cell.FAR),
                Field.cellTarget(Alliance.BLUE, Cell.AUDIENCE), Field.cellTarget(Alliance.BLUE, Cell.FAR)};
        // Spots around each cell, as (dx, dy) from it: beside on both sides, corners, head-on, behind.
        double[][] spots = {{-38, 0}, {38, 0}, {-34, -30}, {34, -30}, {-34, 30}, {34, 30},
                {0, -46}, {0, 46}, {-5, 40}, {5, -40}};
        for (double shift : new double[] {50, -50, 1e6}) {
            ShotTables.AIM_SHIFT_IN = shift;
            for (Pose cell : cells) {
                for (double[] spot : spots) {
                    Pose aim = ShotTables.shiftedAim(cell.x() + spot[0], cell.y() + spot[1], cell);
                    assertTrue("shift " + shift + " from " + spot[0] + ", " + spot[1],
                            Math.abs(aim.x() - cell.x()) <= Field.CELL_OPENING_HALF_WIDTH + 1e-9);
                    assertEquals(cell.y(), aim.y(), 0);
                }
            }
        }
    }

    /** Robot-relative turret angle, in degrees, from (x, y) facing heading (radians) toward (aimX, aimY). */
    private static double turretDeg(double x, double y, double heading, double aimX, double aimY) {
        return Angles.wrapDegrees(Math.toDegrees(Math.atan2(aimY - y, aimX - x) - heading));
    }

    @Test
    public void predictOffIsTheSameAsBefore() {
        ShotSolver solver = new ShotSolver();
        Pose robot = new Pose(30, 40, Math.toRadians(30));
        Velocity velocity = new Velocity(20, -10, 1);
        Pose target = new Pose(110, 100, 0);

        // Static: straight at the target, from where the robot is now. 80 in. along x, 60 along y.
        ShotSolution still = solver.solveShot(robot, velocity, target);
        assertEquals(100, still.distance, EPS);
        assertEquals(100, still.targetDistance, EPS);
        assertEquals(Math.toDegrees(Math.atan2(60, 80)) - 30, still.turretDeg, EPS);
        assertEquals(ShotTables.shotRpm(100), still.rpm, EPS);
        assertTrue(still.valid);

        // LEAD: aim at target - velocity * flight time = (110 - 10, 100 + 5), still from right here.
        ShotSolver.LEAD = true;
        ShotSolution led = solver.solveShot(robot, velocity, target);
        assertEquals(Math.hypot(70, 65), led.distance, EPS);
        assertEquals(100, led.targetDistance, EPS);
        assertEquals(Math.toDegrees(Math.atan2(65, 70)) - 30, led.turretDeg, EPS);

        // The acceleration estimate changes underneath (here a hard brake), but with PREDICT
        // off nothing uses it: every shot is still from right here, with the velocity as read.
        for (int i = 0; i < 20; i++) {
            double vx = 60 - 3 * i;
            ShotSolution s = solver.solve(robot, new Velocity(vx, 0, 0), target, i * DT);
            double aimX = 110 - vx * FLIGHT_TIME;
            assertEquals("loop " + i, Math.hypot(aimX - 30, 60), s.distance, EPS);
            assertEquals("loop " + i, turretDeg(30, 40, Math.toRadians(30), aimX, 100), s.turretDeg, EPS);
        }
    }

    @Test
    public void brakingToAStopLeadsNoneInsteadOfBackward() {
        ShotSolver.LEAD = true;
        ShotSolver.PREDICT = true;
        ShotSolver solver = new ShotSolver();
        // Driving straight at the target, so the lead is how much nearer the aim point is than the target.
        Pose robot = new Pose(20, 0, 0);
        Pose target = new Pose(100, 0, 0);

        // Measured: 60 in/s for 10 loops, then 4 in/s less every 20 ms (200 in/s²) down to 0.
        // The robot is really 3 loops (0.06 s, VELOCITY_LATENCY_SEC) ahead of that.
        boolean sawTheStop = false;
        for (int i = 0; i < 40; i++) {
            double measured = Math.max(0, Math.min(60, 60 - 4 * (i - 10)));
            double real = Math.max(0, Math.min(60, 60 - 4 * (i + 3 - 10)));
            ShotSolution s = solver.solve(robot, new Velocity(measured, 0, 0), target, i * DT);
            double leadInches = s.targetDistance - s.distance;
            String when = "loop " + i + ", measured " + measured + " in/s, really " + real + ": lead " + leadInches;

            // Never backward, and never more than the plain lead from the measured velocity.
            assertTrue(when, leadInches >= -EPS);
            assertTrue(when, leadInches <= measured * FLIGHT_TIME + EPS);
            // Once the robot has really stopped, no lead, even while the reading still says it's moving.
            if (real == 0) assertEquals(when, 0, leadInches, EPS);
            if (real == 0 && measured > 0) sawTheStop = true;
        }
        assertTrue("the reading lags the stop", sawTheStop);

        // Loop 23: really stopped, measured still 8 in/s. Without PREDICT that is a 4 in. lead.
        ShotSolver.PREDICT = false;
        ShotSolution stale = new ShotSolver().solve(robot, new Velocity(8, 0, 0), target, 0);
        assertEquals(8 * FLIGHT_TIME, stale.targetDistance - stale.distance, EPS);
    }

    @Test
    public void turretUsesTheTurretHorizonAndDistanceTheRelease() {
        ShotSolver.PREDICT = true;
        // Constant velocity first, to keep the numbers simple.
        ShotSolver.USE_ACCEL = false;
        ShotSolver solver = new ShotSolver();
        Pose robot = new Pose(20, 30, 0);
        Velocity velocity = new Velocity(40, 0, 2);
        Pose target = new Pose(100, 90, 0);
        ShotSolution s = solver.solve(robot, velocity, target, 0);

        // The ball leaves 0.03 s from now, 1.2 in. further along x.
        assertEquals(Math.hypot(100 - 21.2, 60), s.distance, EPS);
        assertEquals(s.distance, s.targetDistance, EPS);
        // The turret gets there 0.08 s from now: 3.2 in. along x, turned 0.16 rad.
        assertEquals(turretDeg(23.2, 30, 0.16, 100, 90), s.turretDeg, EPS);
        // So not both from one pose.
        assertTrue(Math.abs(s.distance - Math.hypot(100 - 23.2, 60)) > 1);
        assertTrue(Math.abs(s.turretDeg - turretDeg(21.2, 30, 0.06, 100, 90)) > 1);
    }

    @Test
    public void accelerationLearnedWithPredictOffIsUsedWhenItIsTurnedOn() {
        ShotSolver.LEAD = true;
        ShotSolver solver = new ShotSolver();
        Pose robot = new Pose(20, 30, 0);
        Pose target = new Pose(100, 90, 0);

        // Speeding up along y at 100 in/s² (2 in/s more every 20 ms) for a second, PREDICT off.
        for (int i = 0; i <= 50; i++) {
            solver.solve(robot, new Velocity(0, 10 + 2 * i, 0), target, i * DT);
        }

        // Turned on: measured 112 in/s, really 112 + 100 * 0.06 = 118 now.
        ShotSolver.PREDICT = true;
        ShotSolution s = solver.solve(robot, new Velocity(0, 112, 0), target, 51 * DT);
        // At release (0.03 s): y = 30 + 118 * 0.03 + 50 * 0.03², going 118 + 100 * 0.03 = 121 in/s.
        double releaseY = 30 + 118 * 0.03 + 50 * 0.03 * 0.03;
        // LEAD with the velocity at release.
        double aimY = 90 - 121 * FLIGHT_TIME;
        // The turret: y = 30 + 118 * 0.08 + 50 * 0.08², and its own virtual goal, for the
        // velocity at its own moment: 118 + 100 * 0.08 = 126 in/s.
        double turretY = 30 + 118 * 0.08 + 50 * 0.08 * 0.08;
        double turretAimY = 90 - 126 * FLIGHT_TIME;
        // The smoothed estimate is a hair under 100 after 51 loops.
        double tolerance = 1e-5;
        assertEquals(Math.hypot(80, aimY - releaseY), s.distance, tolerance);
        assertEquals(Math.hypot(80, 90 - releaseY), s.targetDistance, tolerance);
        assertEquals(turretDeg(20, turretY, 0, 100, turretAimY), s.turretDeg, tolerance);
    }

    @Test
    public void aStandingRobotGetsThePlainShotWhateverItsReadingsSay() {
        ShotSolver.LEAD = true;
        ShotSolver.PREDICT = true;
        ShotSolver solver = new ShotSolver();
        Pose robot = new Pose(30, 40, 0.3);
        Pose target = new Pose(110, 100, 0);
        ShotSolution plain = solver.solveStill(robot, target);
        assertEquals(100, plain.distance, EPS);

        // What a standing robot read in the Dec 10 2026 logs: up to 1.5 in/s, and a turn rate
        // that jumps by 0.2 rad/s and more from loop to loop.
        double[][] readings = {{1.2, -0.8, 0.2}, {-1.0, 0.5, -0.24}, {0.3, 1.4, 0.1}, {-1.4, -0.3, -0.2}};
        for (int i = 0; i < 40; i++) {
            double[] r = readings[i % readings.length];
            ShotSolution s = solver.solve(robot, new Velocity(r[0], r[1], r[2]), target, i * DT);
            assertEquals("loop " + i, plain.turretDeg, s.turretDeg, EPS);
            assertEquals("loop " + i, plain.distance, s.distance, EPS);
            assertEquals("loop " + i, plain.rpm, s.rpm, EPS);
            assertEquals("loop " + i, 0, s.motionMissIn, EPS);
            assertTrue("loop " + i, s.steady);
        }
    }

    @Test
    public void aRobotThatJustBrakedIsNotLedBackwardWhileItStillTurns() {
        ShotSolver.LEAD = true;
        ShotSolver.PREDICT = true;
        ShotSolver.VELOCITY_LATENCY_SEC = 0;
        ShotSolver solver = new ShotSolver();
        // Along x toward the target, so a lead shows as the virtual goal being nearer than the target.
        Pose robot = new Pose(20, 0, 0);
        Pose target = new Pose(100, 0, 0);
        // A hard brake from 60 in/s (3 in/s less every loop, 150 in/s^2) down to 2 in/s, still turning 0.5 rad/s.
        ShotSolution s = null;
        int loop = 0;
        for (double v = 60; v > 2; v -= 3) s = solver.solve(robot, new Velocity(v, 0, 0.5), target, loop++ * DT);
        // Under STILL_SPEED the speed counts as 0, but the braking acceleration is still in the
        // estimate. It must not carry the stopped robot backward: no lead either way.
        for (int i = 0; i < 10; i++) {
            s = solver.solve(robot, new Velocity(2, 0, 0.5), target, loop++ * DT);
            assertEquals("loop " + i, 0, s.targetDistance - s.distance, EPS);
            assertEquals("loop " + i, 80, s.distance, EPS);
        }
    }

    @Test
    public void solveStillLeavesTheMotionEstimatesAlone() {
        ShotSolver.LEAD = true;
        ShotSolver.PREDICT = true;
        Pose robot = new Pose(20, 30, 0);
        Pose target = new Pose(100, 90, 0);
        ShotSolver solver = new ShotSolver();
        ShotSolver same = new ShotSolver();
        for (int i = 0; i <= 50; i++) {
            Velocity velocity = new Velocity(0, 10 + 2 * i, 0);
            ShotSolution a = solver.solve(robot, velocity, target, i * DT);
            // Auto's preset asks for a shot from somewhere else in between.
            solver.solveStill(new Pose(60, 20, 1), target);
            ShotSolution b = same.solve(robot, velocity, target, i * DT);
            assertEquals("loop " + i, b.turretDeg, a.turretDeg, EPS);
            assertEquals("loop " + i, b.distance, a.distance, EPS);
        }
    }

    @Test
    public void flightTimeScaleStretchesTheLead() {
        ShotSolver.LEAD = true;
        Pose robot = new Pose(20, 30, 0);
        // Driving across the shot line at 40 in/s: the virtual goal is 40 x the flight time back along y.
        Velocity velocity = new Velocity(0, 40, 0);
        Pose target = new Pose(100, 30, 0);
        assertEquals(turretDeg(20, 30, 0, 100, 30 - 40 * FLIGHT_TIME), new ShotSolver().solveShot(robot, velocity, target).turretDeg, EPS);
        ShotSolver.FLIGHT_TIME_SCALE = 1.2;
        assertEquals(turretDeg(20, 30, 0, 100, 30 - 40 * FLIGHT_TIME * 1.2), new ShotSolver().solveShot(robot, velocity, target).turretDeg, EPS);
    }

    /** The miss the gate works out for a robot 60 in. in front of the target going this fast across the shot line. */
    private static ShotSolution across(ShotSolver solver, double speed) {
        return solver.solve(new Pose(60, 40, 0), new Velocity(speed, 0, 0), new Pose(60, 100, 0), 0);
    }

    @Test
    public void theMotionGateHoldsAFastPassAndLetsASlowOneGo() {
        ShotSolver.LEAD = true;
        ShotSolver.PREDICT = true;
        // Constant velocity, to keep the numbers simple.
        ShotSolver.USE_ACCEL = false;

        // 20 in/s across: the lead may be 20 x 0.5 s x 15 % = 1.5 in. wrong, plus the timing part.
        ShotSolver slowSolver = new ShotSolver();
        ShotSolution slow = across(slowSolver, 20);
        assertTrue("miss " + slow.motionMissIn, slow.motionMissIn > 1.5 && slow.motionMissIn < 3);
        assertTrue(slow.steady);
        assertEquals(ShotSolver.Hold.NONE, slowSolver.hold());

        // 60 in/s across: 4.5 in. from the lead alone, over the 4 in. limit.
        ShotSolver fastSolver = new ShotSolver();
        ShotSolution fast = across(fastSolver, 60);
        assertTrue("miss " + fast.motionMissIn, fast.motionMissIn > 4.5);
        assertFalse(fast.steady);
        assertEquals(ShotSolver.Hold.MOVING, fastSolver.hold());
        assertNotNull(fastSolver.holdReason());
        // The aim itself is the same either way: the gate only says whether to fire.
        ShotSolver.MOTION_GATE = false;
        ShotSolution ungated = across(new ShotSolver(), 60);
        assertTrue(ungated.steady);
        assertEquals(fast.turretDeg, ungated.turretDeg, EPS);
        assertEquals(fast.motionMissIn, ungated.motionMissIn, EPS);
        ShotSolver.MOTION_GATE = true;

        // Without LEAD nothing makes up for the motion, so the whole lead is the miss: 20 x 0.5 = 10 in.
        ShotSolver.LEAD = false;
        ShotSolution noLead = across(new ShotSolver(), 20);
        assertTrue("miss " + noLead.motionMissIn, noLead.motionMissIn > 10);
        assertFalse(noLead.steady);
    }

    @Test
    public void onceHeldTheGateLetsGoALittleUnderTheLimit() {
        ShotSolver.LEAD = true;
        ShotSolver.PREDICT = true;
        ShotSolver.USE_ACCEL = false;
        // A speed whose miss is between 80 % of the limit and the limit.
        double speed = 0;
        for (double v = 20; v < 60; v += 0.5) {
            double miss = across(new ShotSolver(), v).motionMissIn;
            if (miss > 3.5 && miss < 3.9) speed = v;
        }
        assertTrue("found a speed just under the limit", speed > 0);

        // Coming up to it from slower, it fires. Coming down to it from a held pass, it still holds.
        assertTrue(across(new ShotSolver(), speed).steady);
        ShotSolver solver = new ShotSolver();
        assertFalse(across(solver, 60).steady);
        assertFalse(across(solver, speed).steady);
        // Well under, it lets go.
        assertTrue(across(solver, 20).steady);
        assertTrue(across(solver, speed).steady);
    }

    @Test
    public void theGateHoldsWhileTheRpmChangesFasterThanTheWheelFollows() {
        ShotSolver.LEAD = true;
        ShotSolver.PREDICT = true;
        ShotSolver.USE_ACCEL = false;
        Pose robot = new Pose(60, 20, 0);
        Pose target = new Pose(60, 100, 0);
        // Straight at the target at 60 in/s: nothing across the shot line, so no sideways miss.
        // But SHOT_RPM here is 20 RPM per inch, and 0.15 s x 60 in/s is 9 in.: 180 RPM, over WHEEL_BEHIND_RPM (150).
        ShotSolver solver = new ShotSolver();
        ShotSolution closing = solver.solve(robot, new Velocity(0, 60, 0), target, 0);
        assertEquals(0, closing.motionMissIn, 1e-6);
        assertFalse(closing.steady);
        assertEquals(ShotSolver.Hold.WHEEL, solver.hold());

        // Where the table is flat (as ours is from 42 to 68 in.) the same drive is fine.
        ShotTables.SHOT_RPM = new double[][]{{20, 3200}, {120, 3200}};
        assertTrue(new ShotSolver().solve(robot, new Velocity(0, 60, 0), target, 0).steady);
    }

    @Test
    public void theSticksSeeABrakeBeforeTheVelocityDoes() {
        ShotSolver.LEAD = true;
        ShotSolver.PREDICT = true;
        ShotSolver solver = new ShotSolver();
        DrivePredictor sticks = new DrivePredictor();
        // Driving straight at the target (heading 0, along x), so the lead is how much nearer the
        // virtual goal is than the target: the velocity at release x the flight time.
        Pose robot = new Pose(20, 0, 0);
        Pose target = new Pose(100, 0, 0);
        // The robot really does 60 in/s at full stick; the model thinks 85. At a steady stick that doesn't matter.
        Velocity measured = new Velocity(60, 0, 0);
        ShotSolution s = null;
        for (int i = 0; i < 400; i++) {
            sticks.update(new DrivePowers(1, 0, 0), 0, DT);
            s = solver.solve(robot, measured, target, sticks, i * DT);
        }
        assertEquals(60 * FLIGHT_TIME, s.targetDistance - s.distance, 1e-6);

        // The driver lets go. The velocity still reads 60 this loop, but the sticks say it is about
        // to drop: by release (0.03 s) the model's 85 in/s has lost 1 - e^(-0.03 / 0.25) of itself.
        sticks.update(DrivePowers.zero(), 0, DT);
        ShotSolution braking = solver.solve(robot, measured, target, sticks, 400 * DT);
        double model = 85 * Math.exp(-DT / 0.25);
        double atRelease = 60 - model * (1 - Math.exp(-0.03 / 0.25));
        assertEquals(atRelease * FLIGHT_TIME, braking.targetDistance - braking.distance, 1e-6);
        assertTrue(atRelease < 52);

        // Without the sticks (auto), the same readings give no change yet: the velocity hasn't moved.
        ShotSolver auto = new ShotSolver();
        ShotSolution blind = null;
        for (int i = 0; i <= 101; i++) blind = auto.solve(robot, measured, target, i * DT);
        assertEquals(60 * FLIGHT_TIME, blind.targetDistance - blind.distance, EPS);
    }
}
