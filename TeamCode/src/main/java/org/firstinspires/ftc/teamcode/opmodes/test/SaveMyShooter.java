package org.firstinspires.ftc.teamcode.opmodes.test;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.robot.hardware.BulkReads;
import org.firstinspires.ftc.teamcode.robot.hardware.VoltageCache;
import org.firstinspires.ftc.teamcode.robot.subsystems.Door;
import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.robot.subsystems.Transfer;

/**
 * Shooter Test with no turret, no drive, no pose and no gamepad: everything is a Panels
 * variable (page "SaveMyShooter"). Needs only shooter, intake, transfer, transfer2 and the
 * door (USE_DOOR).
 *
 * WHEEL_ON: wheel on at TARGET_RPM and continuous fire: the door opens and, once it is fully
 * open, intake and transfer feed together at FEED_POWER. Wheel off: the door closes, the
 * intake keeps running at FEED_POWER too (not Intake.COLLECT_POWER), and the transfer holds
 * balls against the door at Transfer.HOLD_POWER (USE_DOOR off: it stops).
 * Intake.MAX_POWER still caps the intake.
 *
 * MOTOR_TEST (wheel off): the shooter motor runs open loop at MOTOR_TEST_POWER, for checking
 * Shooter.REVERSED and ENCODER_REVERSED. DOOR_TEST_OPEN (wheel off): the door opens with the
 * rail stopped, for setting Door.OPEN_POSITION / CLOSED_POSITION.
 *
 * Gentle slow-down: Shooter may push the wheel down at full reverse power (Shooter.MIN_POWER -1),
 * which brakes hard. Here the target goes up at once but comes down at most
 * RAMP_DOWN_RPM_PER_SEC, so the controller only brakes a little. Turning WHEEL_ON off coasts
 * (power 0), and turning it back on starts the slide from the speed the wheel is at. This test
 * only: Shooter itself is unchanged.
 *
 * WHEEL_ON, MOTOR_TEST and DOOR_TEST_OPEN go back to false at every Init, so nothing spins
 * at Start: turn them on in Panels after Start.
 */
@Configurable
@TeleOp(name = "save my fucking shooter", group = "Test")
public class SaveMyShooter extends LinearOpMode {
    /** Wheel on and firing nonstop. Set false at every Init. */
    public static boolean WHEEL_ON = false;
    /** Wheel target while WHEEL_ON. */
    public static double TARGET_RPM = 2200;
    /** The wheel's target drops at most this fast, RPM per second. Lower = gentler. */
    public static double RAMP_DOWN_RPM_PER_SEC = 500;
    /** Intake and transfer power while feeding, and the intake's power while the wheel is off. */
    public static double FEED_POWER = 1.0;
    /** Wheel off only: run the shooter motor open loop at MOTOR_TEST_POWER. Set false at every Init. */
    public static boolean MOTOR_TEST = false;
    /** Power for the open-loop motor check. Keep it low. */
    public static double MOTOR_TEST_POWER = 0.2;
    /** Wheel off only: door open, rail stopped. Set false at every Init. */
    public static boolean DOOR_TEST_OPEN = false;
    /** Off: the door servo is never built or written, and it feeds as if the door were open. Read at Init. */
    public static boolean USE_DOOR = true;

    @Override
    public void runOpMode() {
        WHEEL_ON = false;
        MOTOR_TEST = false;
        DOOR_TEST_OPEN = false;

        Telemetry screen = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);
        BulkReads bulkReads = new BulkReads(hardwareMap);
        VoltageCache voltage = new VoltageCache(hardwareMap);
        Shooter shooter = new Shooter(hardwareMap, voltage);
        Door door = USE_DOOR ? new Door(hardwareMap) : null;
        Intake intake = new Intake(hardwareMap);
        Transfer transfer = new Transfer(hardwareMap);

        screen.addLine("No gamepad: set WHEEL_ON, TARGET_RPM and FEED_POWER in Panels after Start.");
        screen.update();

        // The target actually sent to Shooter, sliding down toward TARGET_RPM.
        double commandedRpm = 0;
        ElapsedTime loopTimer = new ElapsedTime();

        waitForStart();
        loopTimer.reset();
        while (opModeIsActive()) {
            double dt = Math.min(loopTimer.seconds(), 0.1);
            loopTimer.reset();
            bulkReads.clear();
            shooter.readSensors();

            boolean fire = WHEEL_ON;
            if (TARGET_RPM < 0) TARGET_RPM = 0;
            if (!fire) {
                // Coasting: follow the wheel, so turning it back on doesn't brake from a coasting speed.
                commandedRpm = Math.max(shooter.rpm(), 0);
            } else if (TARGET_RPM >= commandedRpm) {
                commandedRpm = TARGET_RPM;
            } else {
                commandedRpm = Math.max(TARGET_RPM, commandedRpm - RAMP_DOWN_RPM_PER_SEC * dt);
            }
            boolean doorTest = DOOR_TEST_OPEN && !fire && door != null;

            if (!fire && MOTOR_TEST) {
                shooter.setTestPower(MOTOR_TEST_POWER);
            } else {
                shooter.setTargetRpm(fire ? commandedRpm : 0);
            }
            shooter.setBoost(fire);
            if (door != null) {
                if (fire || doorTest) door.open();
                else door.close();
            }
            boolean doorFullyOpen = door == null || door.isFullyOpen();

            if (doorTest) {
                // The rail stays still, so balls don't roll into the wheel.
                intake.stop();
                transfer.stop();
            } else if (fire && doorFullyOpen) {
                intake.feed(FEED_POWER);
                transfer.feed(FEED_POWER);
            } else if (fire) {
                intake.stop();
                transfer.stop();
            } else if (door == null) {
                // No door to hold against: the transfer stops, so balls don't creep into the wheel.
                intake.feed(FEED_POWER);
                transfer.stop();
            } else {
                intake.feed(FEED_POWER);
                transfer.collect(true);
            }

            shooter.update();
            if (door != null) door.update();

            screen.addData("Wheel (WHEEL_ON)", fire ? "on, firing nonstop" : "off");
            screen.addData("Target RPM (TARGET_RPM)", "%.0f, sent %.0f (slides down at RAMP_DOWN_RPM_PER_SEC %.0f)",
                    TARGET_RPM, fire ? commandedRpm : 0, RAMP_DOWN_RPM_PER_SEC);
            screen.addData("Feed power, intake + transfer (FEED_POWER)", "%.2f", FEED_POWER);
            screen.addData("Motor check (MOTOR_TEST, wheel off)", MOTOR_TEST && !fire
                    ? String.format("on, %.2f power", MOTOR_TEST_POWER) : "off");
            if (door != null) {
                screen.addData("Door test (DOOR_TEST_OPEN, wheel off)", doorTest ? "door OPEN, rail stopped" : "off");
                screen.addData("Door positions (Panels, Door)", "open %.3f  closed %.3f",
                        Door.OPEN_POSITION, Door.CLOSED_POSITION);
                door.addTelemetry(screen);
            } else {
                screen.addData("Door", "off (USE_DOOR), not moved");
            }
            screen.addData("At speed", shooter.atSpeed());
            shooter.addTelemetry(screen);
            intake.addTelemetry(screen);
            transfer.addTelemetry(screen);
            screen.addData("Battery", "%.2f V", voltage.get());
            screen.update();
        }
        intake.stop();
        transfer.stop();
    }
}
