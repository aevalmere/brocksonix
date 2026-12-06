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
    public static final String SHOOTER_LEFT = "shooterLeft";
    public static final String SHOOTER_RIGHT = "shooterRight";

    public static final String TURRET_SERVO = "turret";
    public static final String TURRET_ENCODER = "turretEncoder";
    public static final String DOOR_SERVO = "door";
    public static final String FLOWER_LEFT_SERVO = "flowerLeft";
    public static final String FLOWER_RIGHT_SERVO = "flowerRight";
    // TODO(16): Add a "Continuous Rotation Servo" with this name to the configuration and write its port in ROBOT.md.
    // The coax hood: CR servo that turns the hood's coax shaft through the turret. The robot runs without it.
    public static final String COAX_SERVO = "coax";
    // TODO(16): Add an "Analog Input" with this name for the hood's absolute encoder and write its port in ROBOT.md.
    // The coax hood needs this and COAX_SERVO both (CoaxHood.isConfigured).
    public static final String HOOD_ENCODER = "hoodEncoder";

    public static final String BEAM_SLOT_1 = "beamSlot1";
    public static final String BEAM_SLOT_3 = "beamSlot3";
    public static final String BEAM_FULL = "beamFull";
}
