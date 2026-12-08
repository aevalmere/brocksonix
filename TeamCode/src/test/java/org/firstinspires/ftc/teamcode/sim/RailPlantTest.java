package org.firstinspires.ftc.teamcode.sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

/** transfer2 is the gate: a ball leaves slot 1 for the wheel only while it runs forward. */
public class RailPlantTest {
    private static final double DT = 0.01;
    private static final double FULL = RailPlant.BALL_SPEED;
    /** transfer2's idle reverse, as ball speed. */
    private static final double IDLE = -0.3 * RailPlant.BALL_SPEED;

    private static void run(RailPlant rail, int ticks, double gate, double transfer, double intake, boolean wheelReady) {
        for (int i = 0; i < ticks; i++) rail.update(DT, gate, transfer, intake, wheelReady);
    }

    @Test
    public void transfer2BackwardHoldsTheBallAtSlot1WhileTheTransferPushes() {
        RailPlant rail = new RailPlant();
        rail.load(3);
        run(rail, 200, IDLE, FULL, FULL, true);
        assertEquals(0, rail.launched());
        assertEquals(3, rail.held());
        assertTrue(rail.blocked(RailPlant.SLOT_1));
    }

    @Test
    public void transfer2StoppedStillHoldsTheBall() {
        RailPlant rail = new RailPlant();
        rail.load(1);
        run(rail, 200, 0, FULL, FULL, true);
        assertEquals(0, rail.launched());
        assertTrue(rail.blocked(RailPlant.SLOT_1));
    }

    @Test
    public void transfer2ForwardFeedsEveryBallToTheWheel() {
        RailPlant rail = new RailPlant();
        rail.load(4);
        run(rail, 200, FULL, FULL, FULL, true);
        assertEquals(4, rail.launched());
        assertEquals(0, rail.held());
    }

    @Test
    public void aBallPastSlot1GoesBackWhenTransfer2Reverses() {
        RailPlant rail = new RailPlant();
        rail.load(1);
        // A short feed with the wheel not ready yet: the ball leaves slot 1 but isn't launched.
        run(rail, 4, FULL, FULL, FULL, false);
        assertEquals(0, rail.launched());
        // Then transfer2 goes back to its idle reverse: the ball comes back to slot 1 and stays.
        run(rail, 100, IDLE, 0, 0, true);
        assertEquals(0, rail.launched());
        assertEquals(1, rail.held());
        assertTrue(rail.blocked(RailPlant.SLOT_1));
    }
}
