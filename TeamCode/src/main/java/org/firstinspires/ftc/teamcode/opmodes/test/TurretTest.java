package org.firstinspires.ftc.teamcode.opmodes.test;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.robot.hardware.BulkReads;
import org.firstinspires.ftc.teamcode.robot.hardware.HubPower;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.Angles;

/**
 * Turret setup (two positional servos, turret and turret2; no sensor on the turret, so angles are
 * measured by eye or with a protractor). Change the turret's numbers live in Panels (page
 * "Turret") and this test's (page "TurretTest").
 *
 * Cross: switch between raw and aiming. It starts in raw.
 * Raw: both servos go to RAW_POSITION (turret2 mirrored if Turret.TURRET2_REVERSED, plus Turret.TURRET2_OFFSET). Left stick X
 *   moves it slowly, bumpers by 0.01. Find Turret.CENTER_POSITION (shooter straight out the
 *   front), then the positions at each quarter turn counter-clockwise (90, 180, 270, 360): they
 *   should step evenly, and DEG_PER_POSITION = 90 / the step. "Raw position means" shows the angle the code thinks that position is: it must
 *   match what you measure. Neither servo goes past Turret.MIN_SERVO_POSITION /
 *   MAX_SERVO_POSITION: the stick stops at the safe range, and a Panels value past it is
 *   clipped (the Turret line says so).
 * Turret.TURRET1_ON / TURRET2_ON (Panels page "Turret", any mode, and they work in every other
 *   OpMode too): false cuts that servo's signal (it lets go if it is set to release on signal loss), so the
 *   turret turns on the other one alone. For TURRET2_OFFSET: turret only at a position, note the
 *   angle; then turret2 only, and move Turret.TURRET2_OFFSET until the angle matches.
 *   With both false the turret turns by hand: a tight spot then is mechanical.
 * "Hub power" (any mode): each hub's battery current, the current of its servo ports and 5 V reading, a few times a second. Raw
 *   mode only ever sends each servo one fixed position, so a turret that stops short of it is held
 *   back by something physical, and the current says what. Holding still, it must be about the same
 *   with both servos on as with one alone: clearly more with both on means the two servos push
 *   against each other (TURRET2_OFFSET, TURRET2_REVERSED, or two servo types on the ports:
 *   "Turret pulses" shows each port's range). A current that jumps up and stays up at some
 *   positions means the turret is tight there (a wire, a gear). "LOW" means the hub's 5 V supply
 *   is giving all it can. TUNING_GUIDE step 5 has the checks in order.
 * Aiming:
 *   TARGET_DEG (Panels) is the target. D-pad sets it to 0 (up), 90 (left), -90 (right),
 *   180 (down); bumpers nudge it ±10°.
 *   Square: step test. The target jumps between TARGET_DEG and TARGET_DEG + STEP_DEG every
 *     STEP_MS. Film it to time a step for Turret.TURRET_DEG_PER_SEC: "On target" must not
 *     show before the turret really stops (the angle is an estimate at that speed).
 *   Triangle: sweep. The target turns at SWEEP_DEG_PER_SEC, like the robot turning under
 *     the turret. Past the limits the turret waits at the nearest one ("past the limits"), but only with
 *     less than a full turn of travel: with more it swings a full turn the other way instead.
 */
@Configurable
@TeleOp(name = "Turret Test", group = "Test")
public class TurretTest extends LinearOpMode {
    /** The aiming target, degrees: 0 = straight out the front, counter-clockwise positive. */
    public static double TARGET_DEG = 0;
    /** Raw mode: the servo position sent to both servos. */
    public static double RAW_POSITION = 0.5;
    /** Step test: how far the target jumps, and how long it stays at each end. */
    public static double STEP_DEG = 90;
    public static double STEP_MS = 1500;
    /** Sweep: how fast the target turns. Negative turns clockwise. */
    public static double SWEEP_DEG_PER_SEC = 180;
    // Raw mode, full stick: servo position per second.
    private static final double RAW_STICK_PER_SEC = 0.2;

    @Override
    public void runOpMode() {
        Telemetry screen = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);
        BulkReads bulkReads = new BulkReads(hardwareMap);
        Turret turret = new Turret(hardwareMap);
        HubPower hubPower = new HubPower(hardwareMap);
        TestPose testPose = new TestPose(hardwareMap, gamepad1, gamepad2);
        boolean raw = true;
        boolean stepping = false;
        boolean sweeping = false;
        ElapsedTime stepTimer = new ElapsedTime();
        ElapsedTime loopTimer = new ElapsedTime();

        waitForStart();
        // "WasPressed" remembers presses made during init, which would fire on the first loop.
        gamepad1.resetEdgeDetection();
        testPose.start();
        stepTimer.reset();
        loopTimer.reset();
        while (opModeIsActive()) {
            double dt = loopTimer.seconds();
            loopTimer.reset();
            bulkReads.clear();
            turret.readSensors();
            testPose.update();

            if (gamepad1.crossWasPressed()) raw = !raw;
            if (raw) {
                double before = RAW_POSITION;
                if (gamepad1.leftBumperWasPressed()) RAW_POSITION += 0.01;
                if (gamepad1.rightBumperWasPressed()) RAW_POSITION -= 0.01;
                RAW_POSITION += -gamepad1.left_stick_x * RAW_STICK_PER_SEC * dt;
                // The stick and bumpers stop at the safe range; a Panels value stays as typed (Turret clips it).
                if (RAW_POSITION != before) RAW_POSITION = Range.clip(RAW_POSITION, Turret.minPosition(), Turret.maxPosition());
            } else {
                if (gamepad1.leftBumperWasPressed()) TARGET_DEG += 10;
                if (gamepad1.rightBumperWasPressed()) TARGET_DEG -= 10;
            }
            if (gamepad1.dpadUpWasPressed()) TARGET_DEG = 0;
            if (gamepad1.dpadLeftWasPressed()) TARGET_DEG = 90;
            if (gamepad1.dpadRightWasPressed()) TARGET_DEG = -90;
            if (gamepad1.dpadDownWasPressed()) TARGET_DEG = 180;
            if (gamepad1.squareWasPressed()) {
                stepping = !stepping;
                sweeping = false;
                stepTimer.reset();
            }
            if (gamepad1.triangleWasPressed()) {
                sweeping = !sweeping;
                stepping = false;
            }

            if (sweeping && !raw) TARGET_DEG += SWEEP_DEG_PER_SEC * dt;
            TARGET_DEG = Angles.wrapDegrees(TARGET_DEG);

            double target = TARGET_DEG;
            // Even half-periods sit at TARGET_DEG, odd ones at TARGET_DEG + STEP_DEG.
            if (stepping && (long) (stepTimer.milliseconds() / Math.max(STEP_MS, 100)) % 2 == 1) {
                target += STEP_DEG;
            }

            turret.setTestPosition(raw ? (Double) RAW_POSITION : null);
            turret.setTargetDeg(target);
            turret.update();

            String test = stepping ? "step (Square)" : sweeping ? "sweep (Triangle)" : "hold";
            screen.addData("Mode (Cross)", raw ? "raw servo position" : "aiming, " + test);
            turret.addTelemetry(screen);
            // A servo pushing against something draws current while nothing moves (see HubPower).
            screen.addData("Hub power", hubPower.status());
            // A plain number, for the Panels graph.
            screen.addData("hub amps", hubPower.amps());
            screen.addData("servo amps", hubPower.servoAmps());
            if (raw) {
                screen.addData("Raw position means", "%.1f deg (Turret.angleFor)", Turret.angleFor(RAW_POSITION));
            } else {
                screen.addData("On target", turret.onTarget() ? "yes" : "no (moving, or past the limits)");
                // Plain numbers, for the Panels graph.
                screen.addData("target", turret.aimDeg());
                screen.addData("angle (estimate)", turret.angleDeg());
                screen.addData("error", turret.errorDeg());
            }
            testPose.addTelemetry(screen);
            screen.update();
        }
    }
}
