package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.robot.hardware.MotorSetup;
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
    /** Collecting with slot 1 still empty. */
    public static double COLLECT_POWER = 0.8;
    // TODO(3): Lower it if balls jam or bounce once the first ball is in.
    /** Collecting once a ball sits at slot 1, until storage is full. */
    public static double LOADED_POWER = 1.0;
    // TODO(3): Storage Test, hold Circle with balls loaded: they must back out without flying out of the intake. Lower it (toward 0) if they do.
    /** Unjam power, negative: balls move away from the shooter. */
    public static double REVERSE_POWER = -0.8;

    private final CachedMotor motor;
    private String state = "stopped";

    public Intake(HardwareMap hardwareMap) {
        DcMotorEx intakeMotor = hardwareMap.get(DcMotorEx.class, HardwareNames.INTAKE_MOTOR);
        intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        MotorSetup.configure(intakeMotor, DcMotor.ZeroPowerBehavior.BRAKE, DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor = new CachedMotor(intakeMotor);
    }

    /** The motor stays FORWARD. REVERSED is applied here, so Panels edits work live. */
    private void setPower(double power) {
        motor.setPower(REVERSED ? -power : power);
    }

    /** Collecting without the slot 1 beam: COLLECT_POWER until storage is full. */
    public void collect(boolean full) {
        collect(false, full);
    }

    /** Normal collecting: COLLECT_POWER, LOADED_POWER once a ball sits at slot 1, 0 when full. */
    public void collect(boolean slot1Occupied, boolean full) {
        setPower(full ? 0 : slot1Occupied ? LOADED_POWER : COLLECT_POWER);
        state = full ? "full" : slot1Occupied ? "collecting, loaded" : "collecting";
    }

    /** Push balls toward the shooter while a shot feeds. */
    public void feed(double power) {
        setPower(power);
        state = "feeding";
    }

    /** Any power for a moment (Robot's compression pulse). Positive moves balls toward the shooter. */
    public void run(double power) {
        setPower(power);
        state = "compressing";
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
