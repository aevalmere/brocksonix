package org.firstinspires.ftc.teamcode.robot.hardware;

/**
 * Device names in the Control Hub's robot configuration. These must match
 * the configuration on the Driver Station exactly. Port for each is in ROBOT.md.
 */
public final class HardwareNames {
    private HardwareNames() {}

    // TODO(1): Make the robot configuration on the Driver Station with these names. Write each port in ROBOT.md.
    // Pedro takes these five names from pedro/Constants (drivetrainConfig, localizerConfig),
    // not from here, so a rename must be made there too.
    public static final String FRONT_LEFT = "frontLeft";
    public static final String FRONT_RIGHT = "frontRight";
    public static final String BACK_LEFT = "backLeft";
    public static final String BACK_RIGHT = "backRight";
    public static final String PINPOINT = "pinpoint";

    public static final String INTAKE_MOTOR = "intake";
    public static final String TRANSFER_MOTOR = "transfer";
    // The second transfer motor: same rail, runs with "transfer" at the same power.
    public static final String TRANSFER_2_MOTOR = "transfer2";
    public static final String SHOOTER_MOTOR = "shooter";

    // Two positional servos that turn the turret together, the same direction.
    public static final String TURRET_1 = "turret";
    public static final String TURRET_2 = "turret2";
    /** The turret's absolute encoder (analog input), on the turret itself. */
    public static final String TURRET_ENCODER = "turretEncoder";
    public static final String DOOR_SERVO = "door";
    public static final String FLOWER_LEFT_SERVO = "flowerLeft";
    public static final String FLOWER_RIGHT_SERVO = "flowerRight";

    public static final String BEAM_SLOT_1 = "beamSlot1";
    public static final String BEAM_SLOT_3 = "beamSlot3";
    public static final String BEAM_FULL = "beamFull";
}
