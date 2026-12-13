package org.firstinspires.ftc.teamcode.agateflow;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.FieldZones;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/**
 * The Reset auto's drive: AgateFlow finds a way back to Solo Auto's and Smart Auto's start
 * pose, side on the audience wall, from the places those autos end.
 */
public class ResetPlanTest {
    /** autos/solo-auto.auto.json's start, in our field frame. */
    private static final Pose START = new Pose(41.45, 5.87, Math.PI);

    private static final Pose[] ENDS = {
            new Pose(12.9, 90.7, Math.PI / 2),   // parked in the LOADING ZONE
            new Pose(30, 132.5, Math.PI / 2),    // the far shot stop
            new Pose(30, 6.37, Math.PI),         // the last shot, on the audience wall
            new Pose(47.3, 117.16, Math.PI / 2), // the far FLOWER's line
            new Pose(15, 13, Math.PI),           // pulled out of the red corner
            new Pose(58, 23.58, Math.PI),        // Smart Auto's AUDIENCE look spot
            new Pose(59.5, 112, Math.PI / 2),    // the far-side sweep
    };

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

    @Test
    public void plansBackToTheStartFromWhereTheAutosEnd() {
        for (Pose end : ENDS) {
            Plan plan = agateFlow.plan(end, new Velocity(0, 0, 0), new Route().to(START), Alliance.RED, 12.5, DriveModel.capture(null));
            assertTrue("from " + end + ": " + plan, plan.ok());
            Pose stop = plan.legs.get(plan.legs.size() - 1).end;
            System.out.println("reset from " + end + ": " + plan.legs.size() + " legs, " + plan.seconds() + " s, ends " + stop + " " + plan.notes);
            assertEquals("from " + end, START.x(), stop.x(), AgateFlow.MAX_STOP_NUDGE + 1e-6);
            assertEquals("from " + end, START.y(), stop.y(), AgateFlow.MAX_STOP_NUDGE + 1e-6);
        }
    }
}
