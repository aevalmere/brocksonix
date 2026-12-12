package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.robot.hardware.CachedServo;
import org.firstinspires.ftc.teamcode.robot.hardware.HardwareNames;

/**
 * Two mirrored servos that lower an arm into a FLOWER's Retrieval Opening.
 * The right servo is reversed, so both take the same position number.
 *
 * It is up at Start, then moves only when told: LB in Main TeleOp, the commands
 * in auto (RobotCommands). Full storage doesn't raise it. A Zenith auto already
 * sends it up in INIT (TeamZenithRobot.init), so it is up before the robot moves.
 */
@Configurable
public class FlowerIntake {
    public static double UP_POSITION = 0.04;
    public static double DOWN_POSITION = 0.4  ;
    public static boolean RIGHT_REVERSED = true;

    private final CachedServo left, right;
    private boolean down = false;

    public FlowerIntake(HardwareMap hardwareMap) {
        left = new CachedServo(hardwareMap.get(Servo.class, HardwareNames.FLOWER_LEFT_SERVO));
        // Stays FORWARD. RIGHT_REVERSED is applied in update() so it works live in Panels.
        right = new CachedServo(hardwareMap.get(Servo.class, HardwareNames.FLOWER_RIGHT_SERVO));
    }

    public void toggle() {
        down = !down;
    }

    public void setDown(boolean down) {
        this.down = down;
    }

    public boolean isDown() {
        return down;
    }

    public void update() {
        double position = down ? DOWN_POSITION : UP_POSITION;
        left.setPosition(position);
        // A reversed servo mirrors the position around the middle, so send 1 - position.
        right.setPosition(RIGHT_REVERSED ? 1 - position : position);
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Flower intake", down ? "down" : "up");
    }
}
