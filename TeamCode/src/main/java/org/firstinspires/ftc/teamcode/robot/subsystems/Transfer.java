package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.robot.hardware.CachedMotor;
import org.firstinspires.ftc.teamcode.robot.hardware.HardwareNames;

/**
 * The two transfer motors ("transfer" and "transfer2"). They drive the door end of the
 * rail (slots 1-2) together, always at the same power; Intake drives the intake end.
 * Positive power moves balls toward the door.
 *
 * No update(): each method writes the motor right away.
 */
@Configurable
public class Transfer {
    // TODO(3): Storage Test, Cross on: the door end must move balls toward the door.
    public static boolean REVERSED = false;
    // transfer2 runs forward, the same as transfer (checked on the robot).
    public static boolean REVERSED_2 = false;

    // TODO(3): Lower it if balls jam or bounce.
    /** Collecting power. Feeding a shot uses ShotTables.SHOT_FEED_POWER / PASS_FEED_POWER instead (1.0). */
    public static double COLLECT_POWER = 0.5;
    // TODO(3): Lowest power that keeps a ball seated on the closed door without the motor straining.
    /** Once a ball sits against the closed door, push gently so the motor doesn't stall. */
    public static double HOLD_POWER = 0.15;
    // TODO(3): Storage Test, hold Circle with balls loaded: lower it (toward 0) along with Intake.REVERSE_POWER if balls fly out of the intake.
    /** Unjam power, negative: balls move away from the door. */
    public static double REVERSE_POWER = -1.0;

    private final CachedMotor motor;
    private final CachedMotor motor2;
    private String state = "stopped";

    public Transfer(HardwareMap hardwareMap) {
        motor = new CachedMotor(motor(hardwareMap, HardwareNames.TRANSFER_MOTOR));
        motor2 = new CachedMotor(motor(hardwareMap, HardwareNames.TRANSFER_2_MOTOR));
    }

    private static DcMotorEx motor(HardwareMap hardwareMap, String name) {
        DcMotorEx m = hardwareMap.get(DcMotorEx.class, name);
        m.setDirection(DcMotorSimple.Direction.FORWARD);
        // Float: at 0 power the transfer coasts to a stop instead of braking.
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        return m;
    }

    /** Both motors stay FORWARD. The REVERSED flags are applied here, so flipping one in Panels works live. */
    private void setPower(double power) {
        motor.setPower(REVERSED ? -power : power);
        motor2.setPower(REVERSED_2 ? -power : power);
    }

    /** Normal collecting: pull balls toward the door, and hold the front ball against it. */
    public void collect(boolean slot1Occupied) {
        setPower(slot1Occupied ? HOLD_POWER : COLLECT_POWER);
        state = slot1Occupied ? "holding" : "collecting";
    }

    /** Push balls through the open door into the shooter. */
    public void feed(double power) {
        setPower(power);
        state = "feeding";
    }

    public void reverse() {
        setPower(REVERSE_POWER);
        state = "reversing";
    }

    public void stop() {
        setPower(0);
        state = "stopped";
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Transfer", state);
    }
}
