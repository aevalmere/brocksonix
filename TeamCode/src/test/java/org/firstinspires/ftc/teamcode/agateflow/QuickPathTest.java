package org.firstinspires.ftc.teamcode.agateflow;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.FieldZones;
import org.firstinspires.ftc.teamcode.robot.RobotState;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.List;

/**
 * QuickPath, the park's Bezier: from everywhere the Solo autos can be when the park
 * starts, it finds a curve that clears the walls and zones and ends exactly on the
 * park spot (the red LOADING ZONE, beside the red wall), and Pedro's Foresight on the
 * simulated robot drives it there. ParkGuard with QUICK_PARK parks in time.
 */
public class QuickPathTest {
    private static final Pose PARK = new Pose(12.9, 90.7, Math.PI / 2);
    /** Where the Solo autos can be: the start, the GARDEN, both FLOWERS, the shot stops, the sweep, mid-field. */
    private static final Pose[] FROM = {
            new Pose(55.16, 5.87, Math.PI), new Pose(8.99, 6.37, Math.PI), new Pose(30, 6.37, Math.PI),
            new Pose(34, 27, Math.PI), new Pose(25.34, 47.3, Math.PI), new Pose(13.34, 47.3, Math.PI),
            new Pose(47.3, 120.16, Math.PI / 2), new Pose(47.3, 128.16, Math.PI / 2), new Pose(59.5, 133, Math.PI / 2),
            new Pose(32, 135.13, Math.PI), new Pose(8.99, 135.13, Math.PI), new Pose(58.76, 6.37, 0),
            new Pose(60, 125, Math.PI / 2), new Pose(60, 70, 0), new Pose(30, 90, -Math.PI / 2),
    };

    private TestRobot.Saved saved;
    private List<Zone> zones;

    @Before
    public void setUp() {
        saved = TestRobot.save();
        RobotState.alliance = Alliance.RED;
        FieldMap map = new FieldMap();
        map.setZones("field", FieldZones.zones());
        zones = map.snapshot().zones;
    }

    @After
    public void putBack() {
        saved.restore();
    }

    @Test
    public void findsAClearCurveToTheParkFromEverywhere() {
        for (Pose from : FROM) {
            long began = System.nanoTime();
            QuickPath.Result result = QuickPath.plan(from, 0, 0, PARK, zones);
            System.out.println(String.format("QUICK from %s: %.2f s, %.1f in., room %.2f, %.1f ms", from, result.seconds, result.length,
                    result.worstRoom, (System.nanoTime() - began) / 1e6));
            assertTrue("from " + from + ": " + result.note, result.clear());
            Pose end = result.path.endPose();
            assertEquals(PARK.x(), end.x(), 1e-6);
            assertEquals(PARK.y(), end.y(), 1e-6);
            assertTrue("from " + from + " takes " + result.seconds, result.seconds > 0.3 && result.seconds < 5);
        }
    }

    @Test
    public void foresightDrivesItToThePark() {
        for (Pose from : FROM) {
            TestRobot robot = new TestRobot();
            robot.useVirtualClock();
            robot.place(from);
            QuickPath.Result result = QuickPath.plan(from, 0, 0, PARK, zones);
            robot.follower.follow(result.path);
            double began = robot.seconds(), worst = Double.POSITIVE_INFINITY;
            for (int i = 0; i < 800 && (robot.follower.following() || robot.speed() > 1); i++) {
                robot.loop();
                Pose p = robot.pose();
                // Starting against a wall is fine; from 6 in. out it counts.
                if (Math.hypot(p.x() - from.x(), p.y() - from.y()) < 6) continue;
                for (Zone zone : zones) {
                    if (!zone.wall) continue;
                    worst = Math.min(worst, zone.outlineDistance(p.x(), p.y(), p.heading(),
                            AgateFlow.ROBOT_FRONT, AgateFlow.ROBOT_BACK, AgateFlow.ROBOT_HALF_WIDTH));
                }
            }
            for (int i = 0; i < 100; i++) robot.loop();
            Pose end = robot.pose();
            System.out.println("DRIVE " + String.format("from %s: %.2f s (estimate %.2f s), closest to a wall %.2f in.", from, robot.seconds() - began, result.seconds, worst));
            String where = String.format("from %s: ended at %s after %.2f s (estimate %.2f s), closest to a wall %.2f in.",
                    from, end, robot.seconds() - began, result.seconds, worst);
            assertTrue(where, Math.hypot(end.x() - PARK.x(), end.y() - PARK.y()) < 1.5);
            // The park never touches a wall, on the way or at the end.
            assertTrue(where, worst > 0.5);
        }
    }

    @Test
    public void parkGuardParksInTimeFromTheFarSide() {
        ParkGuard.QUICK_PARK = true;
        TestRobot robot = new TestRobot();
        robot.useVirtualClock();
        robot.place(FROM[6]);
        Object driveSubsystem = new Object(), shooter = new Object();
        AgateFlowCommands agateFlow = new AgateFlowCommands(robot.follower, () -> TestRobot.VOLTS, driveSubsystem);
        Command auto = Command.build().requiring(driveSubsystem, shooter);
        Scheduler.schedule(auto);
        double start = robot.seconds();
        ParkGuard park = new ParkGuard(agateFlow, new Route().to(PARK), () -> 8 - (robot.seconds() - start), shooter);
        for (int i = 0; i < 1000 && robot.seconds() - start < 8; i++) {
            park.update();
            robot.loop();
        }
        assertEquals(ParkGuard.State.PARKING, park.state());
        Pose end = robot.pose();
        assertTrue(park.describe() + " ended at " + end, Math.hypot(end.x() - PARK.x(), end.y() - PARK.y()) < ParkGuard.PARKED_INCHES);
    }
}
