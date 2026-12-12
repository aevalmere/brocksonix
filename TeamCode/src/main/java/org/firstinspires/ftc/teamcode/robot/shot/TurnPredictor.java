package org.firstinspires.ftc.teamcode.robot.shot;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.drivetrain.DrivePowers;

import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.Angles;

/**
 * Predicts how the robot is about to turn from the turn power sent to the wheels, so
 * the turret can turn the other way at the same moment instead of waiting for the
 * Pinpoint to see the heading change.
 *
 * The model: full turn power spins the robot at MAX_TURN_RATE_DEG_PER_SEC, and the robot
 * gets to a new turn rate the way a first-order system does, closing 63% of the gap every
 * TURN_TIME_CONSTANT_SEC (it has to speed up and slow down, so it doesn't follow the stick
 * at once). Let go of the stick and the model keeps turning for a moment, like the robot.
 *
 * The output is headingAheadDeg(): how far the robot will have turned LEAD_SEC from now
 * (the turret's own delay: loop time, servo travel). Aim at the goal from the heading plus
 * this, and the turret is already there when the robot is.
 *
 * Only the lead comes from the model. The aim itself is still worked out
 * every loop from the real Pinpoint pose, so a wrong model number makes it lag or lead a
 * little while turning, never aim at the wrong spot when still. Being shoved isn't in the
 * model: the next loop's aim catches that.
 *
 * Pedro's Mecanum scales all four wheel powers down together when one would go past 1, so
 * turning while driving at full stick turns slower. effectiveTurn() does the same.
 */
@Configurable
public class TurnPredictor {
    /** Off: no lead from the stick (the turret just goes to the aim). */
    public static boolean ENABLED = true;
    // TODO(11): Continuous Test, robot on the field: hold the turn stick fully (no drive stick, slow mode off) and read "Yaw rate measured" once it is steady.
    /** How fast the robot turns at full turn power, deg/s. */
    // Measured Dec 10 2026 (Remote Tune turnmodel drill, tools/sotm_tune.py A4): 633 deg/s, fit explains 98%.
    public static double MAX_TURN_RATE_DEG_PER_SEC = 633;
    // TODO(11): Continuous Test: snap the turn stick fully and back. "Yaw rate predicted" should rise and fall with "Yaw rate measured": raise this if predicted gets there first, lower it if measured does.
    /** Seconds for the robot to close 63% of the gap to a new turn rate. */
    // Measured in the same drill: 0.128 s.
    public static double TURN_TIME_CONSTANT_SEC = 0.128;
    // TODO(11): Continuous Test, tracking on: turn in place. Raise until the orange turret line stops trailing the yellow line, lower if it runs ahead.
    /** How far ahead to predict, seconds: the turret's own delay (servo travel included). */
    public static double LEAD_SEC = 0.08;
    // Guards against dividing by 0 if Panels sets the time constant to 0.
    private static final double MIN_TIME_CONSTANT = 1e-3;

    private double rateDegPerSec = 0;
    private double commandedDegPerSec = 0;

    /** Call once per loop with the robot-centric powers sent to the wheels this loop, and the seconds since the last call. */
    public void update(DrivePowers sent, double dt) {
        commandedDegPerSec = effectiveTurn(sent) * MAX_TURN_RATE_DEG_PER_SEC;
        if (Double.isNaN(commandedDegPerSec)) commandedDegPerSec = 0;
        double tau = Math.max(TURN_TIME_CONSTANT_SEC, MIN_TIME_CONSTANT);
        rateDegPerSec = commandedDegPerSec + (rateDegPerSec - commandedDegPerSec) * Math.exp(-Math.max(dt, 0) / tau);
    }

    /** The model's turn rate now, deg/s, counter-clockwise positive. */
    public double rateDegPerSec() {
        return rateDegPerSec;
    }

    /** How fast the robot will be turning LEAD_SEC from now, deg/s. 0 while off. */
    public double rateAheadDegPerSec() {
        if (!ENABLED) return 0;
        double tau = Math.max(TURN_TIME_CONSTANT_SEC, MIN_TIME_CONSTANT);
        return commandedDegPerSec + (rateDegPerSec - commandedDegPerSec) * Math.exp(-Math.max(LEAD_SEC, 0) / tau);
    }

    /** How many degrees the robot will turn in the next LEAD_SEC (the rate above, added up over that time). 0 while off. */
    public double headingAheadDeg() {
        if (!ENABLED) return 0;
        double tau = Math.max(TURN_TIME_CONSTANT_SEC, MIN_TIME_CONSTANT);
        double lead = Math.max(LEAD_SEC, 0);
        return commandedDegPerSec * lead + (rateDegPerSec - commandedDegPerSec) * tau * (1 - Math.exp(-lead / tau));
    }

    /**
     * Points the turret at turretDeg (the aim worked out from the real pose, robot-relative)
     * with the stick's prediction on top: the target leads by headingAheadDeg(). Main TeleOp
     * (through Robot) and Continuous Test both aim through here.
     *
     * @param leadHeading false when the aim already came from a predicted heading
     *                    (ShotSolver.PREDICT), so the turn isn't led twice.
     */
    public void aim(Turret turret, double turretDeg, boolean leadHeading) {
        // The robot turns one way, so the target (robot-relative) turns the other.
        double lead = leadHeading ? headingAheadDeg() : 0;
        turret.setTargetDeg(Angles.wrapDegrees(turretDeg - lead));
    }

    /** The turn power the wheels really get: Pedro's Mecanum scales every wheel down together so none goes past 1. */
    static double effectiveTurn(DrivePowers p) {
        double fl = p.forward() - p.strafe() - p.turn();
        double fr = p.forward() + p.strafe() + p.turn();
        double bl = p.forward() + p.strafe() - p.turn();
        double br = p.forward() - p.strafe() + p.turn();
        double most = Math.max(1, Math.max(Math.max(Math.abs(fl), Math.abs(fr)), Math.max(Math.abs(bl), Math.abs(br))));
        return p.turn() / most;
    }
}
