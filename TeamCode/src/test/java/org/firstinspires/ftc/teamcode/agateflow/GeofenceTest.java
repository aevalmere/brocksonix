package org.firstinspires.ftc.teamcode.agateflow;

import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Corner;
import org.firstinspires.ftc.teamcode.field.Field;
import org.junit.Test;

import java.util.List;

/** Remote Tune's geofence: where the laptop may and may not send the robot. */
public class GeofenceTest {
    private static final double MARGIN = 6;
    private final List<Zone> zones = Geofence.zones();

    @Test
    public void openFloorIsAllowed() {
        assertNull(Geofence.checkPose(new Pose(30, 120, 0), MARGIN, zones));
        assertNull(Geofence.checkMove(new Pose(30, 120, 0), new Pose(30, 100, Math.PI / 2), 0.8, MARGIN, zones));
    }

    @Test
    public void nearAWallIsRefused() {
        // The back is 5.72 in. behind the center: 4.3 in. from the red wall.
        String why = Geofence.checkPose(new Pose(10, 100, 0), MARGIN, zones);
        assertNotNull(why);
        assertTrue(why, why.contains("wall"));
    }

    @Test
    public void nearOrInAFlowerIsRefused() {
        // Clear of the red wall by 6.8 in., but 1.9 in. from the red-wall FLOWER (x 0 to 4.9).
        String near = Geofence.checkPose(new Pose(12.5, 47.3, 0), MARGIN, zones);
        assertNotNull(near);
        assertTrue(near, near.contains("FLOWER"));
        assertNotNull(Geofence.checkPose(new Pose(3, 47.3, 0), MARGIN, zones));
    }

    @Test
    public void insideTheHiveFrameIsRefused() {
        String why = Geofence.checkPose(new Pose(48, 70, 0), MARGIN, zones);
        assertNotNull(why);
        assertTrue(why, why.contains("HIVE"));
    }

    @Test
    public void aStraightLineThroughAZoneIsRefused() {
        Pose from = new Pose(25, 70, 0);
        Pose to = new Pose(Field.SIZE / 2, 70, 0);
        // Both ends are fine on their own; the way between them crosses the red end of the HIVE frame.
        assertNull(Geofence.checkPose(from, MARGIN, zones));
        assertNull(Geofence.checkPose(to, MARGIN, zones));
        String why = Geofence.checkMove(from, to, 0.8, MARGIN, zones);
        assertNotNull(why);
        assertTrue(why, why.contains("HIVE"));
    }

    @Test
    public void aTurnThatSwingsACornerIntoAWallIsRefused() {
        // Facing along the wall, 6.4 in. off it side-on: turning to face the wall puts the front 2 in. from it.
        Pose from = new Pose(70, 12.3, 0);
        assertNull(Geofence.checkPose(from, MARGIN, zones));
        assertNotNull(Geofence.checkMove(from, new Pose(70, 12.3, -Math.PI / 2), 1, MARGIN, zones));
    }

    @Test
    public void aSpinOnTheSpot() {
        assertNull(Geofence.checkSpin(new Pose(30, 120, 0), MARGIN, zones));
        // Facing along the wall 6.4 in. off it is fine standing still, but a spin swings the front into the margin.
        Pose byTheWall = new Pose(70, 12.3, 0);
        assertNull(Geofence.checkPose(byTheWall, MARGIN, zones));
        String why = Geofence.checkSpin(byTheWall, MARGIN, zones);
        assertNotNull(why);
        assertTrue(why, why.contains("wall"));
        // Just relocalized in a corner: any spin comes closer to a wall.
        assertNotNull(Geofence.checkSpin(Field.cornerPose(Alliance.RED, Corner.NEAR_RIGHT), MARGIN, zones));
        assertNotNull(Geofence.checkSpin(new Pose(30, 120, Double.NaN), MARGIN, zones));
    }

    @Test
    public void aNaNIsRefused() {
        assertNotNull(Geofence.checkPose(new Pose(Double.NaN, 60, 0), MARGIN, zones));
        assertNotNull(Geofence.checkPose(new Pose(30, 120, Double.NaN), MARGIN, zones));
        assertNotNull(Geofence.checkMove(new Pose(Double.NaN, 120, 0), new Pose(30, 120, 0), 0.8, MARGIN, zones));
    }

    @Test
    public void aRobotInACornerMayDriveOutButNotCloser() {
        // Just relocalized: touching two walls. Driving out is fine; along the wall it is not.
        Pose corner = Field.cornerPose(Alliance.RED, Corner.NEAR_RIGHT);
        assertNull(Geofence.checkMove(corner, new Pose(30, 30, corner.heading()), 0.8, MARGIN, zones));
        assertNotNull(Geofence.checkMove(corner, new Pose(corner.x(), corner.y() - 1, corner.heading()), 0.8, MARGIN, zones));
    }
}
