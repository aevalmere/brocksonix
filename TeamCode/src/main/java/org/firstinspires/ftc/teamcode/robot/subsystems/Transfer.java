package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.robot.hardware.MotorSetup;
import org.firstinspires.ftc.teamcode.robot.hardware.CachedMotor;
import org.firstinspires.ftc.teamcode.robot.hardware.HardwareNames;

/**
 * The two transfer motors, which do different jobs.
 *
 * "transfer" drives the shooter end of the rail (slots 1-2); Intake drives the intake end.
 * Positive power moves balls toward the shooter. Collecting, it runs until a ball reaches
 * slot 1, keeps going SEAT_MS to seat it, then sits at 0 (no holding or backward power).
 *
 * "transfer2" is the gate between slot 1 and the shooter. It runs
 * forward at TRANSFER2_SHOOT_POWER only while feeding a shot (feed()). Every other time
 * after Start (collect, reverse, stop) it runs backward at TRANSFER2_IDLE_POWER, so a
 * ball at slot 1 can't creep into the wheel. off() stops both, for the end of the OpMode.
 *
 * No update(): each method writes the motors right away. Nothing writes during INIT.
 */
@Configurable
public class Transfer {
    // TODO(3): Storage Test, Cross on: the transfer must move balls toward the shooter.
    public static boolean REVERSED = false;
    // transfer2 is mounted the other way: reversed (checked on the robot, Dec 2026).
    public static boolean REVERSED_2 = true;

    // TODO(3): Lower it if balls jam or bounce.
    /** Collecting power. Feeding a shot uses ShotTables.SHOT_FEED_POWER / PASS_FEED_POWER instead (0.6). */
    public static double COLLECT_POWER = 0.5;
    // TODO(3): Storage Test: the shortest time that leaves the first ball seated at slot 1. Lower it if the ball gets pushed into transfer2.
    /** After the slot 1 beam first sees a ball, the transfer keeps collecting this long (ms), then holds 0. */
    // 0 since Dec 11 2026: the transfer stops the loop the slot 1 beam sees the ball.
    public static double SEAT_MS = 0;
    // TODO(3): Storage Test, hold Circle with balls loaded: lower it (toward 0) along with Intake.REVERSE_POWER if balls fly out of the intake.
    /** Unjam power, negative: balls move away from the shooter. */
    public static double REVERSE_POWER = -1.0;

    // TODO(3): Shooter Test, wheel on, hold RB with balls loaded: every ball must go into the wheel. Lower it only if balls bounce off the wheel.
    /** transfer2 while feeding a shot: pushes the ball at slot 1 into the shooter. 0.8 since Dec 12 2026, was 1.0 (the user's call). */
    public static double TRANSFER2_SHOOT_POWER = 0.8;
    // TODO(3): Storage Test, balls loaded, not shooting: the least backward power (toward 0) that keeps the ball at slot 1 out of the wheel without fighting the transfer.
    /** transfer2 at every other time after Start, negative: holds balls back from the shooter. */
    public static double TRANSFER2_IDLE_POWER = -0.3;

    private final CachedMotor motor;
    private final CachedMotor motor2;
    private String state = "stopped";
    private boolean shooting = false;
    /** Time since the slot 1 beam first saw the ball that is there now. */
    private final ElapsedTime sinceSlot1 = new ElapsedTime();
    private boolean slot1Seen = false;

    public Transfer(HardwareMap hardwareMap) {
        motor = new CachedMotor(motor(hardwareMap, HardwareNames.TRANSFER_MOTOR));
        motor2 = new CachedMotor(motor(hardwareMap, HardwareNames.TRANSFER_2_MOTOR));
    }

    private static DcMotorEx motor(HardwareMap hardwareMap, String name) {
        DcMotorEx m = hardwareMap.get(DcMotorEx.class, name);
        m.setDirection(DcMotorSimple.Direction.FORWARD);
        // Float: at 0 power the transfer coasts to a stop instead of braking.
        MotorSetup.configure(m, DcMotor.ZeroPowerBehavior.FLOAT, DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        return m;
    }

    /** Both motors stay FORWARD. The REVERSED flags are applied here, so flipping one in Panels works live. */
    private void setPowers(double power, double power2) {
        motor.setPower(REVERSED ? -power : power);
        motor2.setPower(REVERSED_2 ? -power2 : power2);
    }

    /**
     * Collecting: COLLECT_POWER until the slot 1 beam sees a ball and for SEAT_MS after, then 0.
     * The intake packs the other balls in behind it. transfer2 holds them back.
     */
    public void collect(boolean slot1Occupied) {
        if (!slot1Occupied) {
            slot1Seen = false;
        } else if (!slot1Seen) {
            slot1Seen = true;
            sinceSlot1.reset();
        }
        boolean seating = slot1Occupied && sinceSlot1.milliseconds() < SEAT_MS;
        setPowers(collectPower(slot1Occupied, seating), TRANSFER2_IDLE_POWER);
        state = !slot1Occupied ? "collecting" : seating ? "seating the first ball" : "ball at slot 1, stopped";
        shooting = false;
    }

    static double collectPower(boolean slot1Occupied, boolean seating) {
        return !slot1Occupied || seating ? COLLECT_POWER : 0;
    }

    /** Feed a shot: the transfer at this power, transfer2 forward at TRANSFER2_SHOOT_POWER into the shooter. */
    public void feed(double power) {
        setPowers(power, TRANSFER2_SHOOT_POWER);
        // The ball left at slot 1 afterwards gets seated again.
        slot1Seen = false;
        state = "feeding";
        shooting = true;
    }

    /** Unjam: the transfer backward at REVERSE_POWER, transfer2 at its idle reverse. */
    public void reverse() {
        setPowers(REVERSE_POWER, TRANSFER2_IDLE_POWER);
        slot1Seen = false;
        state = "reversing";
        shooting = false;
    }

    /** The transfer stops; transfer2 keeps its idle reverse so no ball creeps into the wheel. */
    public void stop() {
        setPowers(0, TRANSFER2_IDLE_POWER);
        state = "stopped";
        shooting = false;
    }

    /** Both motors at 0. Only for the end of the OpMode (Robot.stop()). */
    public void off() {
        setPowers(0, 0);
        state = "off";
        shooting = false;
    }

    public void addTelemetry(Telemetry telemetry) {
        String gate = shooting ? "shooting" : "off".equals(state) ? "off" : "holding back";
        telemetry.addData("Transfer", "%s, transfer2 %s", state, gate);
    }
}
