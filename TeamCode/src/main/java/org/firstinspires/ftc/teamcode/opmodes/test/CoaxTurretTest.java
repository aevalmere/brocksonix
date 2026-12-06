package org.firstinspires.ftc.teamcode.opmodes.test;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.robot.hardware.BulkReads;
import org.firstinspires.ftc.teamcode.robot.hardware.VoltageCache;
import org.firstinspires.ftc.teamcode.robot.subsystems.CoaxHood;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.Angles;

/**
 * Coax turret on the sticks, for setting it up. Two CR servos: the turret servo ("turret")
 * turns the turret ring, the coax servo ("coax") turns a shaft through the turret that
 * drives the hood. The hood only moves when the coax turns against the turret, so:
 *   - both servos spin together: the turret turns and the hood stays where it is.
 *   - only the coax servo spins: the hood moves and the turret stays where it is.
 * CoaxHood does the mixing, the same as in every other OpMode.
 *
 * Controls (gamepad 1):
 *   Left stick X: turret. Both servos, the coax one at CoaxHood.COAX_FOLLOW_RATIO times the turret's power.
 *   Right stick Y: hood. Coax servo only, up to HOOD_MAX_POWER.
 *   Power follows the stick, up to full power either way, and keeps spinning while the stick is held.
 *   Both at once: the turret keeps its power, and the hood gets what is left of the coax's full power.
 *
 * Setup, in this order. The flags and the ratio are on Panels page "CoaxHood" (live):
 *   1. Right stick up: the hood must open. If not, flip HOOD_REVERSED. "Hood angle" must go up
 *      as it opens; if not, flip HoodEncoder.REVERSED. Fully closed to fully open is
 *      CoaxHood.TRAVEL_DEG on "Hood angle".
 *   2. Left stick left: the turret must turn counter-clockwise (Turret.SERVO_REVERSED, page "Turret").
 *   3. Left stick only, slow full turns: watch the hood. If it tilts up or down as the turret
 *      turns, change COAX_FOLLOW_RATIO until it stays still (a bigger ratio pushes the coax harder).
 *      If the hood moves the wrong way and the ratio would have to go below 0, flip COAX_REVERSED instead.
 * Manual only: no aiming here, and the turret's watchdogs don't run while a stick drives it.
 */
@Configurable
@TeleOp(name = "Coax Turret Test", group = "Test")
public class CoaxTurretTest extends LinearOpMode {
    /** Coax power at full right stick. */
    public static double HOOD_MAX_POWER = 1.0;

    @Override
    public void runOpMode() {
        Telemetry screen = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);
        BulkReads bulkReads = new BulkReads(hardwareMap);
        Turret turret = new Turret(hardwareMap, new VoltageCache(hardwareMap));
        CoaxHood hood = new CoaxHood(hardwareMap);
        TestPose testPose = new TestPose(hardwareMap, gamepad1, gamepad2);

        screen.addLine(testPose.startDescription());
        screen.addLine("Start with the hood fully closed.");
        screen.update();

        waitForStart();
        // "WasPressed" remembers presses made during init, which would fire on the first loop.
        gamepad1.resetEdgeDetection();
        testPose.start();
        while (opModeIsActive()) {
            bulkReads.clear();
            turret.readSensors();
            hood.readSensors(turret.angleDeg());
            testPose.update();

            // Stick left reads -1, and left must turn counter-clockwise (positive), like Turret Test.
            // Full stick is full power, either way, for as long as it is held: both servos spin forever.
            turret.setTestPower((double) -gamepad1.left_stick_x);
            // Stick up reads -1, and up must open the hood.
            hood.setTestHoodPower(-gamepad1.right_stick_y * HOOD_MAX_POWER);

            turret.update();
            hood.update(turret.power());

            screen.addData("Turret power (left stick X)", "%.2f", turret.power());
            screen.addData("Turret angle", "%.1f deg", turret.angleDeg());
            screen.addData("Turret raw encoder deg", "%.1f", Angles.wrapDegrees(turret.rawEncoderDeg()));
            hood.addTelemetry(screen);
            // Plain numbers, for the Panels graph.
            screen.addData("hoodDeg", hood.angleDeg());
            screen.addData("turretDeg", turret.angleDeg());
            testPose.addTelemetry(screen);
            screen.update();
        }
        turret.setTestPower(0.0);
        turret.update();
        hood.stop();
    }
}
