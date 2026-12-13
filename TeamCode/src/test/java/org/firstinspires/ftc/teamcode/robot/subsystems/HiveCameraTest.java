package org.firstinspires.ftc.teamcode.robot.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Cell;
import org.junit.Test;

/** HiveCamera's rules: which cell a tag is under, seen means up, looked-at-but-unseen means down, the confirm time and tip count. */
public class HiveCameraTest {
    private static HiveCamera camera() {
        return new HiveCamera((com.qualcomm.hardware.limelightvision.Limelight3A) null);
    }

    /** A camera that has already read some HIVE tag this OpMode, so it may infer. */
    private static HiveCamera provenCamera() {
        HiveCamera camera = camera();
        camera.provenWorking = true;
        return camera;
    }

    @Test
    public void tagIdsMapToOurCells() {
        assertEquals(Cell.FAR, HiveCamera.cellOf(Alliance.RED, 30));
        assertEquals(Cell.FAR, HiveCamera.cellOf(Alliance.RED, 33));
        assertEquals(Cell.AUDIENCE, HiveCamera.cellOf(Alliance.RED, 34));
        assertEquals(Cell.AUDIENCE, HiveCamera.cellOf(Alliance.BLUE, 41));
        assertEquals(Cell.FAR, HiveCamera.cellOf(Alliance.BLUE, 42));
        // The other alliance's HIVE, other tags and no alliance say nothing.
        assertNull(HiveCamera.cellOf(Alliance.BLUE, 30));
        assertNull(HiveCamera.cellOf(Alliance.RED, 45));
        assertNull(HiveCamera.cellOf(Alliance.RED, 29));
        assertNull(HiveCamera.cellOf(Alliance.RED, 46));
        assertNull(HiveCamera.cellOf(null, 30));
    }

    @Test
    public void seenAnswerMustHoldAndTipsAreCounted() {
        HiveCamera camera = camera();
        double hold = HiveCamera.CONFIRM_MS;
        camera.frame(Cell.FAR, true, 0);
        assertNull(camera.upCell());
        // A flicker to the other cell starts the wait over.
        camera.frame(Cell.AUDIENCE, true, hold / 2);
        camera.frame(Cell.FAR, true, hold);
        assertNull(camera.upCell());
        camera.frame(Cell.FAR, true, 2 * hold);
        assertEquals(Cell.FAR, camera.upCell());
        assertFalse(camera.upCellInferred());
        // The first answer is not a tip.
        assertEquals(0, camera.tips());

        // No tag in view keeps the answer.
        camera.frame(null, true, 3 * hold);
        assertEquals(Cell.FAR, camera.upCell());

        camera.frame(Cell.AUDIENCE, true, 4 * hold);
        camera.frame(Cell.AUDIENCE, true, 5 * hold);
        assertEquals(Cell.AUDIENCE, camera.upCell());
        assertEquals(1, camera.tips());
    }

    @Test
    public void lookingWithoutSeeingCallsTheCellDown() {
        HiveCamera camera = provenCamera();
        double look = HiveCamera.LOOK_MS;
        camera.frame(null, true, 0);
        // Not long enough yet: nothing decided.
        assertFalse(camera.inferDown(Cell.FAR, look / 2));
        assertNull(camera.upCell());
        camera.frame(null, true, look);
        assertTrue(camera.inferDown(Cell.FAR, look));
        assertEquals(Cell.AUDIENCE, camera.upCell());
        assertTrue(camera.upCellInferred());
        assertEquals(0, camera.tips());
    }

    @Test
    public void aSightingOrABadFrameRestartsTheLook() {
        HiveCamera camera = provenCamera();
        double look = HiveCamera.LOOK_MS;
        camera.frame(null, true, 0);
        // A stale frame: the camera can't vouch for the time before it.
        camera.frame(null, false, look / 2);
        assertFalse(camera.inferDown(Cell.FAR, look));
        // A sighting of the cell restarts it too.
        camera.frame(Cell.FAR, true, 2 * look);
        assertFalse(camera.inferDown(Cell.FAR, 2.5 * look));
        // The other cell's tags don't count as seeing this one.
        camera.frame(Cell.AUDIENCE, true, 2.5 * look);
        assertTrue(camera.inferDown(Cell.FAR, 3 * look));
        assertEquals(Cell.AUDIENCE, camera.upCell());
    }

    @Test
    public void aSightingOverridesAnInference() {
        HiveCamera camera = provenCamera();
        camera.frame(null, true, 0);
        camera.inferDown(Cell.FAR, HiveCamera.LOOK_MS);
        assertEquals(Cell.AUDIENCE, camera.upCell());
        double t = 2 * HiveCamera.LOOK_MS;
        camera.frame(Cell.FAR, true, t);
        camera.frame(Cell.FAR, true, t + HiveCamera.CONFIRM_MS);
        assertEquals(Cell.FAR, camera.upCell());
        assertFalse(camera.upCellInferred());
        assertEquals(1, camera.tips());
    }

    @Test
    public void noInferenceBeforeAnyHiveTagWasRead() {
        // A wrong pipeline or tag size sees nothing anywhere: that must not call cells down.
        HiveCamera camera = camera();
        double look = HiveCamera.LOOK_MS;
        camera.frame(null, true, 0);
        camera.frame(null, true, 3 * look);
        assertFalse(camera.inferDown(Cell.FAR, 3 * look));
        assertNull(camera.upCell());
        // One sighting proves the camera reads HIVE tags; from then on looking without seeing counts.
        camera.frame(Cell.FAR, true, 4 * look);
        camera.frame(null, true, 4 * look);
        assertTrue(camera.inferDown(Cell.FAR, 5 * look));
        assertEquals(Cell.AUDIENCE, camera.upCell());
    }

    @Test
    public void inferencesCanFlipBackAndForth() {
        // We shoot the inferred-up cell and tip it: the next look must be free to call it down too.
        HiveCamera camera = provenCamera();
        double look = HiveCamera.LOOK_MS;
        camera.frame(null, true, 0);
        assertTrue(camera.inferDown(Cell.AUDIENCE, look));
        assertEquals(Cell.FAR, camera.upCell());
        camera.lookingAt(Cell.FAR, 10 * look);
        camera.frame(null, true, 11 * look);
        assertTrue(camera.inferDown(Cell.FAR, 11 * look));
        assertEquals(Cell.AUDIENCE, camera.upCell());
        assertEquals(1, camera.tips());
    }

    @Test
    public void forgettingTheAnswerLeavesNoStaleUpCell() {
        HiveCamera camera = camera();
        double hold = HiveCamera.CONFIRM_MS;
        camera.frame(Cell.AUDIENCE, true, 0);
        camera.frame(Cell.AUDIENCE, true, 2 * hold);
        assertEquals(Cell.AUDIENCE, camera.upCell());
        // A look starts: the old sighting is gone, nothing seen since means no answer.
        camera.forgetAnswer();
        assertNull(camera.upCell());
        camera.frame(null, true, 3 * hold);
        assertNull(camera.upCell());
        // What it sees afterwards counts as the first answer, not a tip.
        camera.frame(Cell.FAR, true, 4 * hold);
        camera.frame(Cell.FAR, true, 6 * hold);
        assertEquals(Cell.FAR, camera.upCell());
        assertEquals(0, camera.tips());
    }

    @Test
    public void tagsSayWhichAllianceTheHiveIs() {
        assertEquals(Alliance.RED, HiveCamera.allianceOfIds(new int[] {30, 36}, 2));
        assertEquals(Alliance.RED, HiveCamera.allianceOfIds(new int[] {37}, 1));
        assertEquals(Alliance.BLUE, HiveCamera.allianceOfIds(new int[] {38, 45}, 2));
        // Nothing, other tags, or both alliances' tags in one frame say nothing.
        assertNull(HiveCamera.allianceOfIds(new int[] {}, 0));
        assertNull(HiveCamera.allianceOfIds(new int[] {5, 29, 46}, 3));
        assertNull(HiveCamera.allianceOfIds(new int[] {31, 42}, 2));
    }
}
