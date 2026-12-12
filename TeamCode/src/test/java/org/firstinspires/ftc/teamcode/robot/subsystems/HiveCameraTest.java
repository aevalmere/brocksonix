package org.firstinspires.ftc.teamcode.robot.subsystems;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Cell;
import org.junit.Test;

/** HiveCamera's rules: which cell a tag is under, what its height says, and the confirm time and tip count. */
public class HiveCameraTest {
    private static final double HIGH = HiveCamera.UP_ABOVE_HEIGHT_IN + 6;
    private static final double LOW = HiveCamera.UP_ABOVE_HEIGHT_IN - 6;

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
    public void highTagIsItsOwnCellLowTagIsTheOther() {
        assertEquals(Cell.FAR, HiveCamera.vote(Cell.FAR, HIGH));
        assertEquals(Cell.AUDIENCE, HiveCamera.vote(Cell.FAR, LOW));
        assertEquals(Cell.FAR, HiveCamera.vote(Cell.AUDIENCE, LOW));
        // Mid-tip, a tag we don't own, and a bad height: no vote.
        assertNull(HiveCamera.vote(Cell.FAR, HiveCamera.UP_ABOVE_HEIGHT_IN));
        assertNull(HiveCamera.vote(null, HIGH));
        assertNull(HiveCamera.vote(Cell.FAR, Double.NaN));
    }

    @Test
    public void answerMustHoldAndTipsAreCounted() {
        HiveCamera camera = new HiveCamera((com.qualcomm.hardware.limelightvision.Limelight3A) null);
        double hold = HiveCamera.CONFIRM_MS;
        camera.accept(Cell.FAR, 0);
        assertNull(camera.upCell());
        // A flicker to the other cell starts the wait over.
        camera.accept(Cell.AUDIENCE, hold / 2);
        camera.accept(Cell.FAR, hold);
        assertNull(camera.upCell());
        camera.accept(Cell.FAR, 2 * hold);
        assertEquals(Cell.FAR, camera.upCell());
        // The first answer is not a tip.
        assertEquals(0, camera.tips());

        // No tag in view keeps the answer.
        camera.accept(null, 3 * hold);
        assertEquals(Cell.FAR, camera.upCell());

        camera.accept(Cell.AUDIENCE, 4 * hold);
        camera.accept(Cell.AUDIENCE, 5 * hold);
        assertEquals(Cell.AUDIENCE, camera.upCell());
        assertEquals(1, camera.tips());
    }
}
