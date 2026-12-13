package org.firstinspires.ftc.teamcode.robot.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/**
 * DrivePredictor: a steady stick adds nothing to the measured velocity, letting go predicts
 * slowing down and never backing up, the powers are turned into the field's frame, and Pedro's
 * wheel scaling is copied.
 */
public class DrivePredictorTest {
    private static final double EPS = 1e-9;
    private static final double DT = 0.02;

    private double forward, strafe, tau, turnRate, turnTau;

    @Before
    public void remember() {
        forward = DrivePredictor.MAX_FORWARD_SPEED;
        strafe = DrivePredictor.MAX_STRAFE_SPEED;
        tau = DrivePredictor.TIME_CONSTANT_SEC;
        turnRate = TurnPredictor.MAX_TURN_RATE_DEG_PER_SEC;
        turnTau = TurnPredictor.TURN_TIME_CONSTANT_SEC;
        DrivePredictor.MAX_FORWARD_SPEED = 80;
        DrivePredictor.MAX_STRAFE_SPEED = 60;
        DrivePredictor.TIME_CONSTANT_SEC = 0.2;
        TurnPredictor.MAX_TURN_RATE_DEG_PER_SEC = 360;
        TurnPredictor.TURN_TIME_CONSTANT_SEC = 0.1;
    }

    @After
    public void putBack() {
        DrivePredictor.MAX_FORWARD_SPEED = forward;
        DrivePredictor.MAX_STRAFE_SPEED = strafe;
        DrivePredictor.TIME_CONSTANT_SEC = tau;
        TurnPredictor.MAX_TURN_RATE_DEG_PER_SEC = turnRate;
        TurnPredictor.TURN_TIME_CONSTANT_SEC = turnTau;
    }

    /** A predictor that has seen this stick long enough for its model to catch up. */
    private static DrivePredictor after(DrivePowers sent, double heading) {
        DrivePredictor p = new DrivePredictor();
        for (int i = 0; i < 300; i++) p.update(sent, heading, DT);
        return p;
    }

    @Test
    public void powersAreTurnedIntoTheFieldFrame() {
        // Facing +y (90 deg): forward is +y, and the robot's left is -x.
        DrivePredictor ahead = after(new DrivePowers(1, 0, 0), Math.PI / 2);
        assertEquals(0, ahead.askedVx(), 1e-9);
        assertEquals(80, ahead.askedVy(), 1e-9);
        DrivePredictor left = after(new DrivePowers(0, 0.5, 0), Math.PI / 2);
        assertEquals(-30, left.askedVx(), 1e-9);
        assertEquals(0, left.askedVy(), 1e-9);
    }

    @Test
    public void wheelScalingMatchesPedro() {
        assertEquals(1, DrivePredictor.wheelScale(new DrivePowers(0.5, 0.2, 0.1)), EPS);
        assertEquals(0.5, DrivePredictor.wheelScale(new DrivePowers(1, 0, 1)), EPS);
        // Full forward with full turn: every wheel halved, so half the forward speed is asked for.
        assertEquals(40, after(new DrivePowers(1, 0, 1), 0).askedVx(), 1e-9);
    }

    @Test
    public void aSteadyStickAddsNothingWhateverTheTopSpeedSays() {
        // The model thinks 80 in/s; the robot really does 55. Nothing more is asked, so nothing changes.
        DrivePredictor p = after(new DrivePowers(1, 0, 0), 0);
        MotionPredictor.Prediction later = p.predict(new Pose(10, 20, 0), new Velocity(55, 0, 0), 0.1);
        assertEquals(55, later.velocity.vx, 1e-6);
        assertEquals(10 + 5.5, later.pose.x(), 1e-6);
        assertEquals(20, later.pose.y(), 1e-6);
    }

    @Test
    public void lettingGoPredictsSlowingButNeverBackingUp() {
        DrivePredictor p = after(new DrivePowers(1, 0, 0), 0);
        p.update(DrivePowers.zero(), 0, DT);
        double model = 80 * Math.exp(-DT / 0.2);

        // 0.05 s on, the model has lost 1 - e^(-0.05 / 0.2) of its speed; the robot loses the same amount.
        double lost = model * (1 - Math.exp(-0.05 / 0.2));
        MotionPredictor.Prediction soon = p.predict(new Pose(0, 0, 0), new Velocity(55, 0, 0), 0.05);
        assertEquals(55 - lost, soon.velocity.vx, 1e-9);
        // It covers less ground than at a steady 55 in/s, and more than if it had lost all of that at once.
        assertTrue(soon.pose.x() < 55 * 0.05);
        assertTrue(soon.pose.x() > (55 - lost) * 0.05);

        // A robot already nearly stopped stops: it doesn't run on backward.
        MotionPredictor.Prediction slow = p.predict(new Pose(0, 0, 0), new Velocity(5, 0, 0), 0.2);
        assertEquals(0, slow.velocity.vx, EPS);
        assertTrue(slow.pose.x() >= 0 && slow.pose.x() <= 5 * 0.2);

        // Pinned against a wall with the stick held, then let go: it was never moving.
        MotionPredictor.Prediction pinned = p.predict(new Pose(3, 4, 0), new Velocity(0, 0, 0), 0.2);
        assertEquals(0, pinned.velocity.vx, EPS);
        assertEquals(3, pinned.pose.x(), EPS);
    }

    @Test
    public void aNewStickPredictsSpeedingUpTowardIt() {
        DrivePredictor p = new DrivePredictor();
        p.update(new DrivePowers(1, 0, 0), 0, DT);
        // From rest, toward 80 in/s: the model has 80 x e^(-0.02 / 0.2) still to go.
        double toGo = 80 * Math.exp(-DT / 0.2);
        MotionPredictor.Prediction soon = p.predict(new Pose(0, 0, 0), new Velocity(2, 0, 0), 0.05);
        assertEquals(2 + toGo * (1 - Math.exp(-0.05 / 0.2)), soon.velocity.vx, 1e-9);
        // Reversing: the velocity may cross 0, since that is what the stick asks for.
        DrivePredictor back = after(new DrivePowers(1, 0, 0), 0);
        back.update(new DrivePowers(-1, 0, 0), 0, DT);
        assertTrue(back.predict(new Pose(0, 0, 0), new Velocity(10, 0, 0), 0.2).velocity.vx < 0);
    }

    @Test
    public void turningUsesTurnPredictorsNumbers() {
        DrivePredictor p = new DrivePredictor();
        p.update(new DrivePowers(0, 0, 1), 0, DT);
        double toGo = Math.toRadians(360) * Math.exp(-DT / 0.1);
        MotionPredictor.Prediction soon = p.predict(new Pose(0, 0, 1), new Velocity(0, 0, 0), 0.08);
        assertEquals(toGo * (1 - Math.exp(-0.08 / 0.1)), soon.velocity.omega, 1e-9);
        assertTrue(soon.pose.heading() > 1);
    }

    @Test
    public void aNaNDoesNotStayInTheModel() {
        DrivePredictor p = new DrivePredictor();
        p.update(new DrivePowers(1, 0, 0), Double.NaN, DT);
        p.update(DrivePowers.zero(), 0, DT);
        MotionPredictor.Prediction later = p.predict(new Pose(1, 2, 0), new Velocity(0, 0, 0), 0.1);
        assertEquals(1, later.pose.x(), EPS);
        assertEquals(0, later.velocity.vx, EPS);
    }
}
