package org.firstinspires.ftc.teamcode.driver;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.junit.Test;

/** AllianceVote: an alliance is picked only after the HIVE tags said the same one for HOLD_MS. */
public class AllianceVoteTest {
    @Test
    public void picksAfterTheSameAnswerHolds() {
        AllianceVote vote = new AllianceVote();
        assertNull(vote.update(Alliance.RED, 0));
        assertNull(vote.update(Alliance.RED, AllianceVote.HOLD_MS - 1));
        assertEquals(Alliance.RED, vote.update(Alliance.RED, AllianceVote.HOLD_MS));
    }

    @Test
    public void aGapOrAMixStartsTheWaitOver() {
        AllianceVote vote = new AllianceVote();
        vote.update(Alliance.BLUE, 0);
        // A frame with nothing, or tags of both alliances, is null.
        assertNull(vote.update(null, 300));
        assertNull(vote.update(Alliance.BLUE, 400));
        assertNull(vote.update(Alliance.BLUE, 400 + AllianceVote.HOLD_MS - 1));
        assertEquals(Alliance.BLUE, vote.update(Alliance.BLUE, 400 + AllianceVote.HOLD_MS));
    }

    @Test
    public void theOtherAllianceMustHoldTooBeforeItReplaces() {
        AllianceVote vote = new AllianceVote();
        vote.update(Alliance.RED, 0);
        assertEquals(Alliance.RED, vote.update(Alliance.RED, 600));
        assertNull(vote.update(Alliance.BLUE, 700));
        assertEquals(Alliance.BLUE, vote.update(Alliance.BLUE, 700 + AllianceVote.HOLD_MS));
    }
}
