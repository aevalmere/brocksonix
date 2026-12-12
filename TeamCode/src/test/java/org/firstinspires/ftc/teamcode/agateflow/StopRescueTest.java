package org.firstinspires.ftc.teamcode.agateflow;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.FieldZones;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/**
 * A stop beside a wall, driven to from across the field: every way in drives at the
 * wall, and the predicted overshoot runs into it. AgateFlow then stops first at a
 * staging spot and comes in along the wall (AgateFlow.rescueLeg). Our park in the
 * red LOADING ZONE, from the far-wall FLOWER, is the case that found it (Dec 2026).
 */
public class StopRescueTest {
    private static final Pose PARK = new Pose(7.5, 105, Math.PI / 2);
    private static final Pose FAR_FLOWER_STOP = new Pose(47.3, 120.16, Math.PI / 2);

    private TestRobot.Saved saved;
    private AgateFlow agateFlow;

    @Before
    public void setUp() {
        saved = TestRobot.save();
        FieldMap map = new FieldMap();
        map.setZones("field", FieldZones.zones());
        agateFlow = new AgateFlow(map);
    }

    @After
    public void putBack() {
        saved.restore();
    }

    private Plan plan(Pose start, Pose stop) {
        return agateFlow.plan(start, new Velocity(0, 0, 0), new Route().to(stop), Alliance.RED, 12.5, DriveModel.capture(null));
    }

    @Test
    public void withoutTheRescueThereIsNoWay() {
        AgateFlow.STAGING_DISTANCE = 0;
        AgateFlow.MAX_STOP_NUDGE = 0;
        assertFalse(plan(FAR_FLOWER_STOP, PARK).ok());
    }

    @Test
    public void stopsAtAStagingSpotAndArrivesExactly() {
        Plan plan = plan(FAR_FLOWER_STOP, PARK);
        assertTrue(plan.toString(), plan.ok());
        assertEquals("a staging stop, then the park", 2, plan.legs.size());
        Pose end = plan.legs.get(1).end;
        assertEquals(PARK.x(), end.x(), 1e-6);
        assertEquals(PARK.y(), end.y(), 1e-6);
        assertTrue(plan.notes.toString(), plan.notes.toString().contains("stops at"));
    }

    @Test
    public void aStopItCanReachDirectlyGetsNoStaging() {
        Plan plan = plan(new Pose(34, 27, Math.PI), PARK);
        assertTrue(plan.toString(), plan.ok());
        assertEquals(1, plan.legs.size());
        assertTrue(plan.notes.toString(), plan.notes.isEmpty());
    }

    @Test
    public void tooCloseToTheWallTheStopMovesOutALittle() {
        Pose tight = new Pose(6.5, 105, Math.PI / 2);
        Plan plan = plan(new Pose(34, 27, Math.PI), tight);
        assertTrue(plan.toString(), plan.ok());
        Pose end = plan.legs.get(plan.legs.size() - 1).end;
        double moved = end.x() - tight.x();
        assertTrue("moved " + moved + " in.", moved > 0 && moved <= AgateFlow.MAX_STOP_NUDGE + 1e-6);
        assertEquals(tight.y(), end.y(), 1e-6);
    }
}
