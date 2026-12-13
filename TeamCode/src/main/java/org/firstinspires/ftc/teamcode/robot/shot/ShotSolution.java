package org.firstinspires.ftc.teamcode.robot.shot;

/** Everything the turret, shooter and rail need for one shot. */
public class ShotSolution {
    /** Robot-relative turret angle in degrees (0 = robot front, counter-clockwise positive). */
    public final double turretDeg;
    /** Inches from the turret to the point it aims at (the led target when moving). Feed power and valid use this. */
    public final double distance;
    /** Inches from the turret to the target itself. Same as distance unless LEAD moved the aim point. Only for telemetry. */
    public final double targetDistance;
    public final double rpm;
    public final double feedPower;
    /**
     * False when the aim distance is outside the allowed range: ShotTables.SHOT_MIN_DISTANCE to
     * SHOT_MAX_DISTANCE for shots, PASS_RPM's distances for passes (G405).
     */
    public final boolean valid;
    /**
     * Inches the shot may miss by across the cell's opening because the robot is moving
     * (ShotSolver's motion gate). 0 standing still, and always 0 for a pass.
     */
    public final double motionMissIn;
    /**
     * False while the robot moves too hard for the shot to score (ShotSolver.MOTION_GATE):
     * Robot holds fire until it is true again. Always true for a pass and for a standing robot.
     */
    public final boolean steady;

    /** A shot or pass that motion doesn't hold back. */
    public ShotSolution(double turretDeg, double distance, double targetDistance,
                        double rpm, double feedPower, boolean valid) {
        this(turretDeg, distance, targetDistance, rpm, feedPower, valid, 0, true);
    }

    public ShotSolution(double turretDeg, double distance, double targetDistance,
                        double rpm, double feedPower, boolean valid, double motionMissIn, boolean steady) {
        this.motionMissIn = motionMissIn;
        this.steady = steady;
        this.turretDeg = turretDeg;
        this.distance = distance;
        this.targetDistance = targetDistance;
        this.rpm = rpm;
        this.feedPower = feedPower;
        this.valid = valid;
    }
}
