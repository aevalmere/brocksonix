package org.firstinspires.ftc.teamcode.sim;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.RobotState;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.Angles;
import org.junit.Test;

/**
 * Robot.turretLockDeg on a whole Robot (RobotSim's fakes), as the turretcooked TeleOp uses it: the
 * turret stays at the lock angle whatever the aim, and aimHeadingErrorDeg() says how far the robot
 * has to turn instead. The pose stays untrusted, so nothing here is saved to RobotState.
 */
public class TurretLockSimTest {
    private static final double X = 70;
    private static final double Y = 110;

    private static Robot robot(RobotSim sim) {
        return new Robot(sim.hardwareMap, SimFollower.create(sim.hardwareMap));
    }

    /** Stands the robot at (X, Y) with this heading and runs one loop. */
    private static void standAt(Robot robot, double headingDeg) {
        robot.setPose(new Pose(X, Y, Math.toRadians(headingDeg)), false);
        robot.update();
    }

    /** The heading that points the robot's back at the cell it aims at from (X, Y), degrees. */
    private static double backAtTheCellDeg(Robot robot) {
        standAt(robot, 0);
        Pose cell = Field.cellTarget(RobotState.alliance, RobotState.targetCell);
        return Math.toDegrees(Math.atan2(cell.y() - Y, cell.x() - X)) + 180;
    }

    @Test
    public void withoutALockThereIsNoHeadingError() {
        Robot robot = robot(new RobotSim());
        standAt(robot, 0);
        assertFalse(robot.turretLocked());
        assertTrue(Double.isNaN(robot.aimHeadingErrorDeg()));
    }

    @Test
    public void theTurretStaysAtTheLockAngleWhateverTheAim() {
        Robot robot = robot(new RobotSim());
        robot.turretLockDeg = 180;
        for (double headingDeg : new double[]{0, 90, 200, 300}) {
            standAt(robot, headingDeg);
            assertEquals(180, robot.turret.commandDeg(), 1e-9);
        }
        // The trim doesn't move a locked turret either.
        robot.turret.addTrim(5);
        standAt(robot, 45);
        assertEquals(180, robot.turret.commandDeg(), 1e-9);
    }

    @Test
    public void backAtTheCellIsNearlyOnTheAimAndTurningAwayShowsAsTheSameAngleBack() {
        Robot robot = robot(new RobotSim());
        robot.turretLockDeg = 180;
        double back = backAtTheCellDeg(robot);
        standAt(robot, back);
        double off = robot.aimHeadingErrorDeg();
        // The aim point is shifted across the cell's opening, so not exactly 0.
        assertTrue("back at the cell should be close to the aim, got " + off, Math.abs(off) < 20);

        // Turned 30° counter-clockwise past it: 30° to turn back clockwise (negative). The fake Pinpoint
        // rounds the heading a little, hence the loose tolerance.
        standAt(robot, back + 30);
        assertEquals(Angles.wrapDegrees(off - 30), robot.aimHeadingErrorDeg(), 1e-3);
        standAt(robot, back - 30);
        assertEquals(Angles.wrapDegrees(off + 30), robot.aimHeadingErrorDeg(), 1e-3);
    }

    @Test
    public void theTurretTrimMovesTheHeadingTheLockAimsFor() {
        Robot robot = robot(new RobotSim());
        robot.turretLockDeg = 180;
        double back = backAtTheCellDeg(robot);
        standAt(robot, back);
        double off = robot.aimHeadingErrorDeg();
        robot.turret.addTrim(5);
        standAt(robot, back);
        assertEquals(off + 5, robot.aimHeadingErrorDeg(), 1e-3);
    }

    @Test
    public void nothingIsAimedWhileTheHeadingIsOff() {
        Robot robot = robot(new RobotSim());
        robot.turretLockDeg = 180;
        standAt(robot, backAtTheCellDeg(robot) + 90);
        assertFalse(robot.isAimed());
    }

    @Test
    public void theLockAngleOnlyPlacesTheServoAndTheBackStillDoesTheAiming() {
        // turretcooked on the robot: the back is servo position 0.1, which the calibration calls about 10°, not 180.
        Robot robot = robot(new RobotSim());
        double lock = Turret.angleFor(0.1);
        robot.turretLockDeg = lock;
        robot.turretLockFacesDeg = 180;
        standAt(robot, backAtTheCellDeg(robot));
        double off = robot.aimHeadingErrorDeg();
        assertTrue("back at the cell should be close to the aim, got " + off, Math.abs(off) < 20);
        // The servos go to exactly that position, not to the same direction a whole turn on (about 0.84).
        assertEquals(lock, robot.turret.commandDeg(), 1e-9);
        assertEquals(0.1, Turret.positionFor(robot.turret.commandDeg()), 1e-9);

        // Front at the cell is half a turn off the aim.
        standAt(robot, backAtTheCellDeg(robot) + 180);
        assertTrue("front at the cell should be half a turn off, got " + robot.aimHeadingErrorDeg(),
                Math.abs(robot.aimHeadingErrorDeg()) > 160);
    }

    @Test
    public void forceFeedFeedsWithNothingAimedAndUnjamBeatsIt() {
        Robot robot = robot(new RobotSim());
        robot.turretLockDeg = 180;
        standAt(robot, 0);
        assertFalse(robot.isFeeding());
        robot.forceFeed = true;
        robot.update();
        // Untrusted pose, turret not on target, nothing aimed: transfer2 still runs toward the shooter.
        assertTrue("transfer2 " + robot.transfer.power2(), robot.transfer.power2() > 0.5);
        robot.unjamHeld = true;
        robot.update();
        assertTrue("transfer2 " + robot.transfer.power2(), robot.transfer.power2() <= 0);
        robot.unjamHeld = false;
        robot.stop();
        assertFalse(robot.forceFeed);
    }

    /** Stands the robot at a pose, trusted or not, and runs a few loops so the turret's estimate is settled. */
    private static void standAt(Robot robot, Pose pose) {
        robot.setPose(pose, false);
        for (int i = 0; i < 3; i++) robot.update();
    }

    @Test
    public void aLookSpotTooCloseToShootStillGetsALookHeadingWithTheBackOnTheCell() {
        // The hive camera's look spots: (58, 23.58) under the AUDIENCE cell and (58, 117.92) under the FAR cell,
        // 30.7 in. from the cell, under SHOT_MIN_DISTANCE. No shot from there, but the camera must still be turned onto the cell.
        Robot robot = robot(new RobotSim());
        robot.turretLockDeg = 180;
        for (double y : new double[]{23.58, 117.92}) {
            double x = Field.cellTarget(RobotState.alliance, org.firstinspires.ftc.teamcode.field.Cell.FAR).x();
            Pose spot = new Pose(x, y, Math.toRadians(180));
            standAt(robot, spot);
            assertTrue("no shot from the look spot", Double.isNaN(robot.lockedHeadingAt(spot)));
            double look = robot.lockedLookHeadingAt(spot);
            assertFalse("no look heading at y " + y, Double.isNaN(look));
            // The back points at the cell on that half: straight along the field's y, since the spot is head-on.
            double backDeg = Math.toDegrees(look) + 180;
            double wantDeg = y < Field.SIZE / 2 ? 90 : 270;
            assertEquals("back at y " + y, 0, Angles.wrapDegrees(backDeg - wantDeg), 3);

            // At the file's heading the camera is not on the cell; at the look heading it is.
            assertFalse(robot.pointsAtAim() && Math.abs(Angles.wrapDegrees(180 - Math.toDegrees(look))) > 10);
            standAt(robot, new Pose(x, y, look));
            assertEquals(0, robot.aimHeadingErrorDeg(), 1.0);
        }
    }

    @Test
    public void aLockedLookOnlyCountsWhileTheRobotHasTurnedOntoTheCell() {
        // turretcooked's default: the turret is locked mechanically, no servo signal.
        Robot robot = robot(new RobotSim());
        robot.turretLockDeg = 180;
        robot.turretLockPowered = false;
        double x = Field.cellTarget(RobotState.alliance, org.firstinspires.ftc.teamcode.field.Cell.AUDIENCE).x();
        Pose spot = new Pose(x, 23.58, Math.toRadians(180));
        standAt(robot, spot);
        assertFalse("a quarter turn off the cell must not count as looking at it", robot.pointsAtAim());
        standAt(robot, new Pose(x, 23.58, robot.lockedLookHeadingAt(spot)));
        assertTrue("turned onto the cell: the camera is on it", robot.pointsAtAim());
    }
}
