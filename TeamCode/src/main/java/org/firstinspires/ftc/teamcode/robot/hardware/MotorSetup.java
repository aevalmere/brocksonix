package org.firstinspires.ftc.teamcode.robot.hardware;

import com.qualcomm.robotcore.hardware.DcMotor;

/**
 * Sets a motor's zero-power behavior and run mode only when they differ from what the hub has.
 * A mode change can make the hub tick the motor, and that tick during INIT is robot movement
 * (G304.H). After the first OpMode since power-up the settings already match, so nothing is sent.
 */
public final class MotorSetup {
    private MotorSetup() {}

    public static void configure(DcMotor motor, DcMotor.ZeroPowerBehavior behavior, DcMotor.RunMode mode) {
        if (motor.getZeroPowerBehavior() != behavior) motor.setZeroPowerBehavior(behavior);
        if (motor.getMode() != mode) motor.setMode(mode);
    }
}
