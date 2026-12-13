package org.firstinspires.ftc.teamcode.zenith;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;

import org.horizon36596.zenith.AutoFile;
import org.horizon36596.zenith.AutoSource;
import org.junit.Test;

import java.io.File;
import java.io.IOException;
import java.util.Arrays;

/**
 * The heading a path ends on, which is the heading the robot shoots from at the stop after
 * it, and Smart Auto's hive camera looks as aim stops (the turret is pre-aimed at the cell on
 * the drive in) that never count as shots. The rest of the walk is checked by the headless sim.
 */
public class ShotStopsTest {
    private static final double EPS = 1e-9;
    private static final Pose FROM = new Pose(0, 0, 0);
    /** An end point whose own heading (1) is not what any of the modes below end on. */
    private static final Pose TO = new Pose(0, 10, 1);

    private static AutoFile.Heading heading(String mode, double headingRad, double fromRad, double toRad) {
        return new AutoFile.Heading(mode, headingRad, fromRad, toRad, 0, 0);
    }

    @Test
    public void constantEndsOnItsHeadingNotTheEndPoints() {
        // Solo Auto's last drive backs out at 180 to a point written with 90.
        assertEquals(Math.PI, ShotStops.endHeading(heading("constant", Math.PI, 0, 0), FROM, TO), EPS);
    }

    @Test
    public void linearEndsOnItsLastHeading() {
        assertEquals(2, ShotStops.endHeading(heading("linear", 0, 0.5, 2), FROM, TO), EPS);
    }

    @Test
    public void tangentEndsAlongTheLastStretch() {
        assertEquals(Math.PI / 2, ShotStops.endHeading(heading("tangent", 0, 0, 0), FROM, TO), EPS);
        // Nothing to take the direction from: the end point's own heading.
        assertEquals(1, ShotStops.endHeading(heading("tangent", 0, 0, 0), null, TO), EPS);
    }

    @Test
    public void piecewiseEndsOnItsLastRange() {
        AutoFile.Heading piecewise = new AutoFile.Heading("piecewise", 0, 0, 0, 0, 0, Arrays.asList(
                new AutoFile.HeadingRange(0, 0.5, heading("constant", 3, 0, 0)),
                new AutoFile.HeadingRange(0.5, 1, heading("linear", 0, 1.2, 1.5))));
        assertEquals(1.5, ShotStops.endHeading(piecewise, FROM, TO), EPS);
    }

    @Test
    public void anUnknownModeFallsBackToTheEndPoint() {
        assertEquals(1, ShotStops.endHeading(heading("somethingNew", 0, 0, 0), FROM, TO), EPS);
        assertEquals(1, ShotStops.endHeading(null, FROM, TO), EPS);
        assertTrue(Double.isNaN(ShotStops.endHeading(null, FROM, new Pose(0, 10, Double.NaN))));
    }

    @Test
    public void branchSidesEndingAtTheSameSpotKeepIt() {
        assertTrue(ShotStops.samePlace(new Pose(1, 2, 3), new Pose(1.001, 2, 3)));
        assertFalse(ShotStops.samePlace(new Pose(1, 2, 3), new Pose(1, 2.5, 3)));
        assertFalse(ShotStops.samePlace(new Pose(1, 2, 3), null));
    }

    @Test
    public void smartAutoPreAimsEachLookAndFollowsTheBranches() throws IOException {
        AutoFile smart = AutoFile.load(AutoSource.directory(new File(repoRoot(), "autos")), "smart-auto");
        ShotStops stops = ShotStops.of(smart.startPose, smart.steps);

        // After the preload the next aim stop is the GARDEN's look at the AUDIENCE look spot, never a shot.
        assertTrue(stops.isAimStop("lookAfterGarden"));
        assertFalse(stops.isShot("lookAfterGarden"));
        assertPose(58, 23.58, stops.poseAfter("shootPreload"));

        // Before afterGarden the next shot is on one side or the other: unknown, so it aims live.
        assertNull(stops.poseAfter("lookAfterGarden"));

        // Either GARDEN shot is followed by the FAR look, not by the other side's shot.
        assertPose(58, 117.92, stops.poseAfter("shootGardenAudience"));
        assertPose(58, 117.92, stops.poseAfter("shootGarden"));
        // Either far FLOWER shot is followed by the AUDIENCE look.
        assertPose(58, 23.58, stops.poseAfter("shootFarFlowerAudience"));
        assertPose(58, 23.58, stops.poseAfter("shootFarFlower"));

        // Looks don't keep the wheel on, and a last shot on either side turns it off.
        assertTrue(stops.anyAfter("lookAfterAllianceFlower"));
        assertFalse(stops.anyAfter("shootAllianceFlowerFar"));
        assertFalse(stops.anyAfter("shootAllianceFlower"));
    }

    @Test
    public void mercuryAutoPreAimsTheAudienceLookAfterEitherPreload() throws IOException {
        AutoFile mercury = AutoFile.load(AutoSource.directory(new File(repoRoot(), "autos")), "mercury-auto");
        ShotStops stops = ShotStops.of(mercury.startPose, mercury.steps);

        assertTrue(stops.isAimStop("waitForFarCell"));
        assertTrue(stops.isAimStop("lookAfterAllianceFlower"));
        // Either preload is followed, through the alliance FLOWER, by the AUDIENCE look spot.
        assertPose(58, 23.58, stops.poseAfter("shootPreload"));
        assertPose(58, 23.58, stops.poseAfter("shootPreloadAudience"));

        // Right after the start wait the next stop is unknown (the two sides shoot in different places) ...
        assertNull(stops.poseAfter("waitForFarCell"));
        // ... but each side's first drive knows where it is going, so the turret turns once the side is decided.
        assertPose(58, 133.51, stops.poseAfterPath("lookToShootStop"));
        assertPose(58, 5.87, stops.poseAfterPath("laneToAudienceStopPreload"));
    }

    /** A pose in the file's frame, given in our field frame (inches). */
    private static void assertPose(double fieldX, double fieldY, Pose pose) {
        assertNotNull(pose);
        assertEquals(fieldX - 70.75, pose.x(), 0.01);
        assertEquals(fieldY - 70.75, pose.y(), 0.01);
    }

    /** The folder with zenith.json, from wherever Gradle runs the tests. */
    private static File repoRoot() {
        File dir = new File(System.getProperty("user.dir")).getAbsoluteFile();
        while (dir != null && !new File(dir, "zenith.json").isFile()) dir = dir.getParentFile();
        if (dir == null) throw new IllegalStateException("zenith.json not found above " + System.getProperty("user.dir"));
        return dir;
    }
}
