package org.firstinspires.ftc.teamcode.robot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Corner;
import org.firstinspires.ftc.teamcode.field.Field;
import org.junit.Test;

/** RobotState never saves a pose the robot can't be at, like the (0, 0, 0) of a reset Pinpoint. */
public class RobotStateTest {
    @Test
    public void aZeroPoseIsNotSavedAndTheLastGoodOneStays() {
        Pose good = new Pose(40, 50, 1);
        RobotState.savePose(good, true);
        int refused = RobotState.refusedPoses();

        RobotState.savePose(new Pose(0, 0, 0), true);
        RobotState.savePose(new Pose(Double.NaN, 50, 0), true);
        RobotState.savePose(new Pose(40, Field.SIZE + 5, 0), false);

        assertEquals(good, RobotState.lastPose());
        assertTrue(RobotState.lastPoseTrusted());
        assertEquals(refused + 3, RobotState.refusedPoses());
    }

    @Test
    public void everyRelocalizeCornerIsPossible() {
        for (Alliance alliance : Alliance.values()) {
            for (Corner corner : Corner.values()) {
                assertTrue(alliance + " " + corner, RobotState.possible(Field.cornerPose(alliance, corner)));
            }
        }
        assertFalse(RobotState.possible(null));
        assertFalse(RobotState.possible(new Pose(0, 0, 0)));
    }
}
