package org.firstinspires.ftc.teamcode.opmodes.test;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.robot.hardware.BulkReads;
import org.firstinspires.ftc.teamcode.robot.hardware.HardwareNames;
import org.firstinspires.ftc.teamcode.robot.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.robot.subsystems.Storage;

/**
 * Shows the break beams and every encoder, live, for feeding balls through by hand, turning
 * things by hand, and checking wiring, polarity and direction. Nothing is powered: it never
 * writes a motor or servo. Every device is optional and shows "not configured" when missing.
 *
 * Per beam, in the order a ball passes them (slot 4, 3, 1): BLOCKED or clear with the raw
 * level, how long it has been that way, how many times it was blocked since Start, and how
 * long the last and the shortest block lasted, so a quick pass the eye misses still shows.
 * A block shorter than Storage.DEBOUNCE_MS is one the ball count never sees.
 * Blocked uses Storage.isBlocked, the same rule and flag (BLOCKED_READS_LOW) the count uses.
 *
 * Encoders: each motor port's ticks since Start (or Cross) and ticks per second, as the hub
 * reads them (no direction flag applied), the shooter also as RPM with Shooter.ENCODER_REVERSED
 * like the match code reads it, and the Pinpoint's two pod counts, pose and status. A motor
 * with no encoder cable stays at 0. The Pinpoint is only read, never reset.
 *
 * Cross: zero the counts.
 */
@TeleOp(name = "Breakbeam + Encoder Test", group = "Test")
public class BreakbeamTest extends LinearOpMode {

    /** One beam's live state and its pass history. */
    private static class BeamWatch {
        final DigitalChannel beam;
        boolean blocked;
        double changedAtMs;
        int blocks;
        double lastBlockMs = -1;     // -1: no finished block yet
        double shortestBlockMs = -1;

        BeamWatch(DigitalChannel beam) {
            this.beam = beam;
        }

        /** Takes the beam as it is now, without counting it as a pass. */
        void reset(double nowMs) {
            if (beam != null) blocked = Storage.isBlocked(beam);
            changedAtMs = nowMs;
            blocks = 0;
            lastBlockMs = -1;
            shortestBlockMs = -1;
        }

        void update(double nowMs) {
            if (beam == null) return;
            boolean now = Storage.isBlocked(beam);
            if (now == blocked) return;
            if (now) {
                blocks++; // rising edge: a ball just came in
            } else {
                lastBlockMs = nowMs - changedAtMs;
                if (shortestBlockMs < 0 || lastBlockMs < shortestBlockMs) shortestBlockMs = lastBlockMs;
            }
            blocked = now;
            changedAtMs = nowMs;
        }
    }

    /** Every motor port, in the order shown: the shooter first, then the ball path, then the drive. */
    private static final String[] MOTOR_NAMES = {
            HardwareNames.SHOOTER_MOTOR, HardwareNames.INTAKE_MOTOR, HardwareNames.TRANSFER_MOTOR,
            HardwareNames.TRANSFER_2_MOTOR, HardwareNames.FRONT_LEFT, HardwareNames.FRONT_RIGHT,
            HardwareNames.BACK_LEFT, HardwareNames.BACK_RIGHT};

    private final DcMotorEx[] motors = new DcMotorEx[MOTOR_NAMES.length];
    private final int[] zeroTicks = new int[MOTOR_NAMES.length];
    private GoBildaPinpointDriver pinpoint;
    private int zeroPodX, zeroPodY;

    @Override
    public void runOpMode() {
        Telemetry screen = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);
        // MANUAL bulk caching: the digital inputs only refresh when clear() is called.
        BulkReads bulkReads = new BulkReads(hardwareMap);
        DigitalChannel[] beams = TestBeams.find(hardwareMap);
        BeamWatch[] watches = new BeamWatch[beams.length];
        for (int i = 0; i < beams.length; i++) watches[i] = new BeamWatch(beams[i]);

        // tryGet only looks the device up: no mode, direction or power is written.
        for (int i = 0; i < motors.length; i++) motors[i] = hardwareMap.tryGet(DcMotorEx.class, MOTOR_NAMES[i]);
        pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, HardwareNames.PINPOINT);

        // Init only reads, so the live state is safe to show before Start.
        while (opModeInInit()) {
            bulkReads.clear();
            if (pinpoint != null) pinpoint.update();
            for (int i = 0; i < beams.length; i++) {
                screen.addData(TestBeams.label(i), beams[i] == null ? "not configured"
                        : "found, " + TestBeams.text(beams[i]));
            }
            addPolarityHint(screen);
            addEncoders(screen);
            screen.addLine("Nothing is powered. Press Start, then feed balls and turn things by hand.");
            screen.update();
        }

        waitForStart();
        // "WasPressed" remembers presses made during init, which would fire on the first loop.
        gamepad1.resetEdgeDetection();
        ElapsedTime clock = new ElapsedTime();
        ElapsedTime loopTimer = new ElapsedTime();
        bulkReads.clear();
        if (pinpoint != null) pinpoint.update();
        for (BeamWatch watch : watches) watch.reset(clock.milliseconds());
        zeroEncoders();

        while (opModeIsActive()) {
            double loopMs = loopTimer.milliseconds();
            loopTimer.reset();
            bulkReads.clear();
            if (pinpoint != null) pinpoint.update();
            double nowMs = clock.milliseconds();
            if (gamepad1.crossWasPressed()) {
                for (BeamWatch watch : watches) watch.reset(nowMs);
                zeroEncoders();
            }
            for (BeamWatch watch : watches) watch.update(nowMs);

            for (int i = 0; i < watches.length; i++) {
                BeamWatch watch = watches[i];
                if (watch.beam == null) {
                    screen.addData(TestBeams.label(i), "not configured");
                    continue;
                }
                screen.addData(TestBeams.label(i), "%s, %.1f s",
                        TestBeams.text(watch.beam), (nowMs - watch.changedAtMs) / 1000.0);
                screen.addData("  slot " + TestBeams.SLOTS[i] + " blocks", "%d, last %s, shortest %s",
                        watch.blocks, msText(watch.lastBlockMs), msText(watch.shortestBlockMs));
            }
            addPolarityHint(screen);
            addEncoders(screen);
            screen.addData("Loop", "%.0f ms (a block shorter than this can be missed)", loopMs);
            screen.addLine("Cross: zero the counts.");
            screen.update();
        }
    }

    /** Counts from here on: the hub's and the Pinpoint's own counts are left alone. */
    private void zeroEncoders() {
        for (int i = 0; i < motors.length; i++) {
            if (motors[i] != null) zeroTicks[i] = motors[i].getCurrentPosition();
        }
        if (pinpoint != null) {
            zeroPodX = pinpoint.getEncoderX();
            zeroPodY = pinpoint.getEncoderY();
        }
    }

    private void addEncoders(Telemetry screen) {
        screen.addLine("Encoders (ticks since Start or Cross, ticks/s)");
        for (int i = 0; i < motors.length; i++) {
            DcMotorEx motor = motors[i];
            if (motor == null) {
                screen.addData(MOTOR_NAMES[i], "not configured");
                continue;
            }
            double ticksPerSec = motor.getVelocity();
            int ticks = motor.getCurrentPosition() - zeroTicks[i];
            if (i == 0) {
                // The shooter's RPM as Shooter reads it (motor RPM, its direction flag applied).
                double rpm = (Shooter.ENCODER_REVERSED ? -ticksPerSec : ticksPerSec) * 60 / Shooter.TICKS_PER_REV;
                screen.addData(MOTOR_NAMES[i], "%d ticks, %.0f ticks/s, %.0f RPM", ticks, ticksPerSec, rpm);
            } else {
                screen.addData(MOTOR_NAMES[i], "%d ticks, %.0f ticks/s", ticks, ticksPerSec);
            }
        }
        if (pinpoint == null) {
            screen.addData(HardwareNames.PINPOINT, "not configured");
            return;
        }
        screen.addData("Pinpoint pods", "x %d, y %d ticks", pinpoint.getEncoderX() - zeroPodX,
                pinpoint.getEncoderY() - zeroPodY);
        screen.addData("Pinpoint pose (its own, not reset)", "x %.1f, y %.1f in, %.1f deg",
                pinpoint.getPosX(DistanceUnit.INCH), pinpoint.getPosY(DistanceUnit.INCH),
                pinpoint.getHeading(AngleUnit.DEGREES));
        screen.addData("Pinpoint status", "%s", pinpoint.getDeviceStatus());
    }

    private static void addPolarityHint(Telemetry screen) {
        screen.addData("Storage.BLOCKED_READS_LOW", "%b (Panels page Storage)", Storage.BLOCKED_READS_LOW);
        screen.addLine("BLOCKED with nothing in the beam: that flag is wrong, flip it.");
    }

    private static String msText(double ms) {
        return ms < 0 ? "-" : String.format("%.0f ms", ms);
    }
}
