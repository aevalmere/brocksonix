package org.firstinspires.ftc.teamcode.robot.shot;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

/**
 * Predicts where the robot is about to be from what the driver's sticks just asked for, for
 * ShotSolver's PREDICT layer in TeleOp. The sticks know a brake, a launch or a turn the loop the
 * driver asks for it; the measured acceleration (MotionPredictor, used in auto) only sees it a few
 * loops later, and those few loops are about as long as the time PREDICT looks ahead.
 *
 * The model, the same shape as TurnPredictor's: full power drives at MAX_FORWARD_SPEED (forward)
 * or MAX_STRAFE_SPEED (sideways), and the robot gets to a new speed the way a first-order system
 * does, closing 63% of the gap every TIME_CONSTANT_SEC. Turning uses TurnPredictor's two numbers.
 *
 * Only the change comes from the model. A prediction starts from the measured velocity and adds
 * the part of the model's change that is still to come: (asked - model) x how much of it happens
 * in that time. At a steady stick the model has caught up with what is asked, so nothing is
 * added and a wrong top speed here can't bend a steady shot. The change never carries the
 * velocity past what the sticks ask: letting go predicts slowing to a stop, not backing up.
 *
 * Being shoved isn't in the model. The next loop's measured velocity catches that.
 */
@Configurable
public class DrivePredictor {
    /** Off: PREDICT uses the measured acceleration in TeleOp too, as in auto. */
    public static boolean ENABLED = true;
    // TODO(11): Main TeleOp or Drive Test: drive straight forward at full stick and read the speed once it is steady. Constants' Foresight tunes measured 80.5 in/s at 11.8 V to 91 at 13.6 V.
    /** How fast the robot drives forward at full power, in/s. */
    public static double MAX_FORWARD_SPEED = 85;
    // TODO(11): The same, strafing. The Foresight tunes measured 67 to 73 in/s.
    /** How fast it strafes at full power, in/s. */
    public static double MAX_STRAFE_SPEED = 70;
    // TODO(11): Move Shot Tune, then tools/sotm_tune.py (the log has the stick powers). By eye: drive past the HIVE, let go and fire as it slows. Balls land behind the cell (against the way it drove) = it slows slower than this says, raise it; ahead = lower it.
    /** Seconds for the robot to close 63% of the gap to a new speed. Not measured: a guess from the Dec 10 2026 drill logs, where Pedro's own stops took 0.3 to 0.5 s. */
    public static double TIME_CONSTANT_SEC = 0.25;
    // Guards against dividing by 0 if Panels sets a time constant to 0.
    private static final double MIN_TIME_CONSTANT = 1e-3;

    // What the sticks ask for, and where the model is on its way there. Field frame, in/s and rad/s.
    private double askedVx = 0;
    private double askedVy = 0;
    private double askedTurn = 0;
    private double modelVx = 0;
    private double modelVy = 0;
    private double modelTurn = 0;

    /**
     * Call once per loop with the robot-centric powers sent to the wheels this loop (zero while
     * the sticks are let go), the robot's heading in radians, and the seconds since the last call.
     */
    public void update(DrivePowers sent, double headingRad, double dt) {
        // Pedro scales all four wheels down together when one would pass 1 (see TurnPredictor.effectiveTurn).
        double scale = wheelScale(sent);
        double forward = sent.forward() * scale * MAX_FORWARD_SPEED;
        double left = sent.strafe() * scale * MAX_STRAFE_SPEED;
        double vx = forward * Math.cos(headingRad) - left * Math.sin(headingRad);
        double vy = forward * Math.sin(headingRad) + left * Math.cos(headingRad);
        double turn = Math.toRadians(sent.turn() * scale * TurnPredictor.MAX_TURN_RATE_DEG_PER_SEC);
        // A NaN (a pose glitch, or one typed into Panels) would stay in the model for good.
        askedVx = Double.isNaN(vx) ? 0 : vx;
        askedVy = Double.isNaN(vy) ? 0 : vy;
        askedTurn = Double.isNaN(turn) ? 0 : turn;

        double seconds = Math.max(dt, 0);
        double keepDrive = Math.exp(-seconds / driveTau());
        double keepTurn = Math.exp(-seconds / turnTau());
        modelVx = askedVx + (modelVx - askedVx) * keepDrive;
        modelVy = askedVy + (modelVy - askedVy) * keepDrive;
        modelTurn = askedTurn + (modelTurn - askedTurn) * keepTurn;
    }

    /**
     * Where the robot will be `seconds` from now and its velocity then: the measured velocity,
     * plus the change the sticks have asked for that is still to come.
     */
    public MotionPredictor.Prediction predict(Pose pose, Velocity measured, double seconds) {
        double t = seconds > 0 ? seconds : 0;
        double[] x = toward(pose.x(), measured.vx, askedVx, modelVx, driveTau(), t);
        double[] y = toward(pose.y(), measured.vy, askedVy, modelVy, driveTau(), t);
        double[] heading = toward(pose.heading(), measured.omega, askedTurn, modelTurn, turnTau(), t);
        return new MotionPredictor.Prediction(new Pose(x[0], y[0], heading[0]), new Velocity(x[1], y[1], heading[1]));
    }

    /** The field velocity the sticks ask for, in/s. For telemetry and the tests. */
    public double askedVx() {
        return askedVx;
    }

    public double askedVy() {
        return askedVy;
    }

    /**
     * One axis after `seconds`. Returns {position, velocity}. The velocity starts at measured and
     * changes by (asked - model) x the share of a first-order change that happens in that time,
     * but never past asked.
     */
    static double[] toward(double position, double measured, double asked, double model, double tau, double seconds) {
        double share = 1 - Math.exp(-seconds / tau);
        double change = (asked - model) * share;
        double end = measured + change;
        // Not past what is asked. A robot already past it (pinned on a wall with the stick
        // held, or slower than the model thinks) doesn't change at all.
        if (change > 0) end = Math.min(end, Math.max(measured, asked));
        else end = Math.max(end, Math.min(measured, asked));
        // The distance the change adds, cut down by as much as the change itself was.
        double kept = change != 0 ? (end - measured) / change : 0;
        double extra = (asked - model) * (seconds - tau * share) * kept;
        return new double[]{position + measured * seconds + extra, end};
    }

    /** What Pedro's Mecanum multiplies every power by so no wheel goes past 1. */
    static double wheelScale(DrivePowers p) {
        double fl = p.forward() - p.strafe() - p.turn();
        double fr = p.forward() + p.strafe() + p.turn();
        double bl = p.forward() + p.strafe() - p.turn();
        double br = p.forward() - p.strafe() + p.turn();
        double most = Math.max(1, Math.max(Math.max(Math.abs(fl), Math.abs(fr)), Math.max(Math.abs(bl), Math.abs(br))));
        return 1 / most;
    }

    private static double driveTau() {
        return Math.max(TIME_CONSTANT_SEC, MIN_TIME_CONSTANT);
    }

    private static double turnTau() {
        return Math.max(TurnPredictor.TURN_TIME_CONSTANT_SEC, MIN_TIME_CONSTANT);
    }
}
