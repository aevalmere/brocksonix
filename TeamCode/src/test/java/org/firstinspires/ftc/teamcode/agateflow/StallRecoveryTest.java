package org.firstinspires.ftc.teamcode.agateflow;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.behaviors.EndCondition;
import com.pedropathing.ivy.pedro.PedroCommands;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.AtomicPath;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.curves.Line;

import org.firstinspires.ftc.teamcode.robot.commands.StallRecovery;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.function.DoubleSupplier;

/**
 * StallRecovery on Pedro's real follower and the simulated drivetrain. A "ball" blocks the
 * robot partway along a sweep beside the audience wall (the robot is put back each step,
 * like a wall would); it frees once the robot backs away. The recovery must back off the
 * wall, spin, and finish the sweep at its end.
 */
public class StallRecoveryTest {
    private static final Pose START = new Pose(30, 9, 0);
    private static final Pose END = new Pose(80, 9, 0);
    private static final double BALL_X = 50;

    private TestRobot.Saved saved;
    private DoubleSupplier savedNow;

    @Before
    public void setUp() {
        saved = TestRobot.save();
        savedNow = StallRecovery.NOW;
    }

    @After
    public void putBack() {
        StallRecovery.NOW = savedNow;
        saved.restore();
    }

    private static class Run {
        int recoveries;
        Pose end;
        double seconds, mostTurned, farthestFromWall;
    }

    private Run drive(boolean ball) {
        TestRobot robot = new TestRobot();
        robot.useVirtualClock();
        robot.place(START);
        StallRecovery.NOW = robot::seconds;
        Path path = new AtomicPath(new Line(new Pose(START.x(), START.y()), new Pose(END.x(), END.y()))).constant(0);
        Command follow = PedroCommands.follow(robot.follower, path);
        StallRecovery recovery = new StallRecovery(follow, robot.follower, null, 6);
        Run run = new Run();
        boolean blocked = ball;
        double turned = 0, last = START.heading();
        recovery.start();
        for (int i = 0; i < 1500 && !recovery.done(); i++) {
            recovery.execute();
            robot.step();
            Pose p = robot.pose();
            // The wedged ball: the robot can't get past it until it has backed off the wall.
            if (blocked && p.x() > BALL_X) robot.place(new Pose(BALL_X, p.y(), p.heading()));
            if (blocked && p.y() > START.y() + 2) blocked = false;
            turned += Math.abs(org.firstinspires.ftc.teamcode.util.Angles.wrapRadians(robot.pose().heading() - last));
            last = robot.pose().heading();
            run.mostTurned = Math.max(run.mostTurned, turned);
            run.farthestFromWall = Math.max(run.farthestFromWall, robot.pose().y());
        }
        recovery.end(EndCondition.NATURALLY);
        for (int i = 0; i < 100; i++) robot.step();
        run.recoveries = recovery.recoveries();
        run.end = robot.pose();
        run.seconds = robot.seconds();
        System.out.println(String.format("STALL ball=%s: %d recoveries, turned %.0f deg, off the wall to y %.1f, ended at %s after %.2f s",
                ball, run.recoveries, Math.toDegrees(run.mostTurned), run.farthestFromWall, run.end, run.seconds));
        return run;
    }

    @Test
    public void aClearSweepIsLeftAlone() {
        Run run = drive(false);
        assertEquals(0, run.recoveries);
        assertEquals(END.x(), run.end.x(), 1.5);
    }

    @Test
    public void aStuckSweepBacksOffSpinsAndFinishes() {
        Run run = drive(true);
        assertEquals(1, run.recoveries);
        // Off the wall far enough to spin its corners clear, then a full turn.
        assertTrue("backed off to y " + run.farthestFromWall, run.farthestFromWall >= StallRecovery.BACKOFF_TO_IN - 0.5);
        assertTrue("turned " + Math.toDegrees(run.mostTurned), run.mostTurned >= Math.toRadians(StallRecovery.SPIN_DEG) - 0.2);
        // And the sweep still ends where it was going.
        assertEquals(END.x(), run.end.x(), 2);
        assertEquals(END.y(), run.end.y(), 2);
    }
}
