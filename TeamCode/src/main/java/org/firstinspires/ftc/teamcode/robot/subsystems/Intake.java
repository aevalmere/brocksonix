package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.robot.hardware.CachedMotor;
import org.firstinspires.ftc.teamcode.robot.hardware.HardwareNames;

/**
 * The intake motor. It drives the intake end of the rail (slots 3-4); Transfer
 * drives the shooter end. Positive power moves balls toward the shooter.
 *
 * No update(): each method writes the motor right away.
 */
@Configurable
public class Intake {
    /** Flipped on the robot: with this setting, balls move in, toward the shooter. */
    public static boolean REVERSED = true;

    // TODO(3): Lower it if balls jam or bounce.
    public static double COLLECT_POWER = 1.0;
    // TODO(3): Storage Test, hold Circle with balls loaded: they must back out without flying out of the intake. Lower it (toward 0) if they do.
    /** Unjam power, negative: balls move away from the shooter. */
    public static double REVERSE_POWER = -1.0;
    /** No power above this, either way, whatever the caller asks for (collect, feed or reverse). */
    public static double MAX_POWER = 0.8;

    private final CachedMotor motor;
    private String state = "stopped";

    public Intake(HardwareMap hardwareMap) {
        DcMotorEx intakeMotor = hardwareMap.get(DcMotorEx.class, HardwareNames.INTAKE_MOTOR);
        intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor = new CachedMotor(intakeMotor);
    }

    /** The motor stays FORWARD. REVERSED and MAX_POWER are applied here, so Panels edits work live. */
    private void setPower(double power) {
        power = Range.clip(power, -MAX_POWER, MAX_POWER);
        motor.setPower(REVERSED ? -power : power);
    }

    /** Normal collecting: pull balls in until storage is full. */
    public void collect(boolean full) {
        setPower(full ? 0 : COLLECT_POWER);
        state = full ? "full" : "collecting";
    }

    /** Push balls toward the shooter while a shot feeds. */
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
        telemetry.addData("Intake", state);
    }
}
