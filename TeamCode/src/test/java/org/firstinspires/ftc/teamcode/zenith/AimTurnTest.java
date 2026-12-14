package org.firstinspires.ftc.teamcode.zenith;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.agateflow.Geofence;
import org.firstinspires.ftc.teamcode.agateflow.Zone;
import org.firstinspires.ftc.teamcode.util.Angles;
import org.junit.Test;

import java.util.List;

/** AimTurn: where a locked-turret robot turns onto its aim. The aim is made up: a fixed turn from the robot's heading. */
public class AimTurnTest {
    private static final double MARGIN = 1.5;
    private static final List<Zone> ZONES = Geofence.zones();

    /** The aim is always this far counter-clockwise from the heading the robot has at the spot. */
    private static AimTurn.HeadingAt turnBy(double deg) {
        return spot -> Angles.wrapRadians(spot.heading() + Math.toRadians(deg));
    }

    @Test
    public void openFloorTurnsWhereItStands() {
        Pose now = new Pose(25, 70, Math.toRadians(90));
        AimTurn.Plan plan = AimTurn.plan(now, turnBy(135), ZONES, MARGIN, 10);
        assertNotNull(plan);
        assertTrue(plan.clear);
        assertFalse(plan.moves(now));
        // Pose keeps headings in 0..2 pi, so compare the way round.
        assertEquals(0, Angles.wrapRadians(plan.aim.heading() - Math.toRadians(225)), 1e-9);
    }

    @Test
    public void aStopFlushOnAWallMovesOffItToTurn() {
        // The start pose: side flush on the audience wall, 180 degrees. A quarter turn swings a corner into the wall.
        Pose now = new Pose(41.45, 5.87, Math.PI);
        assertTrue("the test needs a turn that doesn't fit where the robot stands",
                Geofence.checkMove(now, new Pose(now.x(), now.y(), Math.PI - Math.PI / 2), 1, MARGIN, ZONES) != null);
        AimTurn.Plan plan = AimTurn.plan(now, turnBy(-90), ZONES, MARGIN, 10);
        assertNotNull(plan);
        assertTrue(plan.note, plan.clear);
        assertTrue(plan.moves(now));
        // It moved only as far as it needed: well under the limit, and away from the wall (y grows).
        assertTrue(plan.stage.y() > now.y());
        assertTrue("moved " + (plan.stage.y() - now.y()), Math.hypot(plan.stage.x() - now.x(), plan.stage.y() - now.y()) <= 6);
        // The move keeps the heading, the turn keeps the spot, and both keep the margin all the way.
        assertEquals(now.heading(), plan.stage.heading(), 1e-9);
        assertEquals(plan.stage.x(), plan.aim.x(), 1e-9);
        assertEquals(plan.stage.y(), plan.aim.y(), 1e-9);
        assertNull(Geofence.checkMove(now, plan.stage, 1, MARGIN, ZONES));
        assertNull(Geofence.checkMove(plan.stage, plan.aim, 1, MARGIN, ZONES));
    }

    @Test
    public void noShotFromHereMeansNoPlan() {
        assertNull(AimTurn.plan(new Pose(25, 70, 0), spot -> Double.NaN, ZONES, MARGIN, 10));
        assertNull(AimTurn.plan(new Pose(Double.NaN, 70, 0), turnBy(90), ZONES, MARGIN, 10));
    }

    @Test
    public void aSpotWithNoShotIsSkipped() {
        // A shot only from a spot at least 7 in. off the audience wall: the robot flush on it must go further than the turn needs.
        Pose now = new Pose(41.45, 5.87, Math.PI);
        AimTurn.HeadingAt picky = spot -> spot.y() >= 5.87 ? Angles.wrapRadians(spot.heading() - Math.PI / 2) : Double.NaN;
        AimTurn.Plan plan = AimTurn.plan(now, picky, ZONES, MARGIN, 10);
        assertNotNull(plan);
        assertTrue(plan.clear);
        assertTrue(plan.stage.y() >= 5.87);
    }

    @Test
    public void noRoomWithinTheLimitTurnsWhereItStands() {
        Pose now = new Pose(41.45, 5.87, Math.PI);
        AimTurn.Plan plan = AimTurn.plan(now, turnBy(-90), ZONES, MARGIN, 0.5);
        assertNotNull(plan);
        assertFalse(plan.clear);
        assertFalse(plan.moves(now));
        assertTrue(plan.note, plan.note.contains("no room"));
    }

    /** Every pose of a drive that turns from begin to finish of the way keeps the margin once the turn has started. */
    private static void assertDriveClear(Pose from, Pose to, double begin, double finish, double margin) {
        for (int i = 0; i <= 400; i++) {
            double f = i / 400.0;
            if (f < begin) continue;
            Pose at = new Pose(from.x() + f * (to.x() - from.x()), from.y() + f * (to.y() - from.y()),
                    AimTurn.headingAlong(from.heading(), to.heading(), begin, finish, f));
            assertNull("at " + f, Geofence.checkPose(at, margin, ZONES));
        }
    }

    @Test
    public void aLookDriveFromTheGardenCornerTurnsOnlyOnceItIsOffTheWalls() {
        // Smart Auto's drive to the AUDIENCE look spot: from the GARDEN corner (side on the audience wall, intake
        // front on the red wall) to (58, 23.58), ending with the back on the cell, 270.
        Pose from = new Pose(8.0, 5.87, Math.PI);
        Pose to = new Pose(58, 23.58, Math.toRadians(270));
        double begin = AimTurn.turnStart(from, to, 1.0, ZONES, 3.0);
        assertFalse("no clear turn", Double.isNaN(begin));
        assertTrue("it must drive off the wall before it turns, began at " + begin, begin > 0);
        assertDriveClear(from, to, begin, 1.0, 3.0);
        // Before the turn it keeps its heading, and it ends on the look's.
        assertEquals(from.heading(), AimTurn.headingAlong(from.heading(), to.heading(), begin, 1.0, begin / 2), 1e-9);
        assertEquals(0, Angles.wrapRadians(AimTurn.headingAlong(from.heading(), to.heading(), begin, 1.0, 1.0) - to.heading()), 1e-9);
    }

    @Test
    public void aLookDriveOverOpenFloorTurnsFromTheStart() {
        Pose from = new Pose(22, 47.3, Math.PI);
        Pose to = new Pose(58, 23.58, Math.toRadians(270));
        assertEquals(0, AimTurn.turnStart(from, to, 1.0, ZONES, 3.0), 1e-9);
        assertDriveClear(from, to, 0, 1.0, 3.0);
    }

    @Test
    public void aLookDriveWithNoRoomToTurnIsRefused() {
        // Along the audience wall, ending flush on it but turned a quarter: the outline would be in the wall.
        Pose from = new Pose(41.45, 5.87, Math.PI);
        assertTrue(Double.isNaN(AimTurn.turnStart(from, new Pose(60, 5.87, Math.toRadians(270)), 1.0, ZONES, 3.0)));
    }
}
