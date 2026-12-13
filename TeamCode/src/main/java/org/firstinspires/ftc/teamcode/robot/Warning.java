package org.firstinspires.ftc.teamcode.robot;

/**
 * Problems the drivers must know about. Robot.warnings() says which are active,
 * the telemetry shows each one's text, and Feedback buzzes the gamepad.
 * The order here is the order the lines show up on the screen.
 */
public enum Warning {
    NO_ALLIANCE("!! NO ALLIANCE: restart the OpMode and pick one in init"),
    // TeleOp guesses the heading until then, so field-centric driving can be off too.
    POSE_UNKNOWN("!! POSE UNKNOWN: relocalize in a corner before shooting. Driving assumes the intake faced you at start"),
    POSE_NAN("!! POSE IS NaN: odometry glitch, not aiming"),
    OUT_OF_RANGE("!! Target out of range"),
    // The turret doesn't spin forever: past Turret.minDeg() / maxDeg() it can't point at the target.
    TURRET_LIMIT("!! Turret can't turn that far: turn the robot toward the target"),
    // Turret.TURRET1_ON / TURRET2_ON: left off after Turret Test, or the robot is playing on one servo.
    TURRET_SERVO_OFF("!! Turret servo switched OFF (Turret.TURRET1_ON / TURRET2_ON)"),
    // It has cut its own power, and stays off until the OpMode restarts.
    SHOOTER_OFF("!! SHOOTER OFF (watchdog): check the encoder, then restart the OpMode"),
    // A Panels edit put a shot table's distances out of order, so aiming would use wrong numbers.
    SHOT_TABLE_ORDER("!! SHOT TABLE OUT OF ORDER: distances must increase (fix in Panels, ShotTables)");

    /** The line the drivers see. */
    public final String text;

    Warning(String text) {
        this.text = text;
    }
}
