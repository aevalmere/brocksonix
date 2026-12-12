package org.firstinspires.ftc.teamcode.opmodes.test;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.hardware.BulkReads;
import org.firstinspires.ftc.teamcode.robot.hardware.VoltageCache;
import org.firstinspires.ftc.teamcode.robot.subsystems.Drive;
import org.firstinspires.ftc.teamcode.util.Angles;

/**
 * Main TeleOp's driving and nothing else: Pedro's Follower (Constants.create()) through
 * the real Drive subsystem, so it drives exactly like a match. Needs the drive motors and
 * the Pinpoint; no mechanism moves.
 *
 * - Sticks: Main TeleOp's, field-centric (stick up = away from the driver), with the same
 *   curve (Drive.DRIVE_CUBIC, TURN_CUBIC). No slow mode, like Main TeleOp.
 * - Sticks let go: holds its pose once under Drive.HOLD_BELOW_SPEED (Pedro's hold), or with
 *   Drive.PREDICTIVE_HOLD on, locks at once onto where it would have stopped. Push it and it
 *   drives back.
 * - Turn stick centered while driving: heading hold (Drive.HOLD_HEADING). Strafe and the
 *   heading should stay put.
 * The switches and gains are on the Panels page "Drive". Telemetry shows the follower's
 * mode, the held heading and the battery voltage the Foresight tunes were blended for.
 *
 * The pose comes from TestPose, through the Drive (the Follower owns the Pinpoint):
 * carried from the last OpMode, and driver 2 relocalizes with Main TeleOp's buttons.
 */
@TeleOp(name = "Locked Drive Test", group = "Test")
public class LockedDriveTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        Telemetry screen = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);
        BulkReads bulkReads = new BulkReads(hardwareMap);
        VoltageCache voltage = new VoltageCache(hardwareMap);
        // Builds the drivetrain and the Pinpoint and reads the battery. Nothing moves until a drive() call.
        Follower follower = Constants.create(hardwareMap);
        if (follower == null) {
            screen.addLine("!! Constants.create() returns null: Pedro isn't tuned yet.");
            screen.update();
            waitForStart();
            return;
        }
        Drive drive = new Drive(follower);
        TestPose testPose = new TestPose(drive, gamepad1, gamepad2);

        screen.addLine(testPose.startDescription());
        screen.addData("Foresight", "blended for %.2f V (tunes: %.1f, %.1f and %.1f V)",
                Constants.batteryVolts(), Constants.LOW_BATTERY.volts, Constants.FULL_BATTERY.volts, Constants.FRESH_BATTERY.volts);
        screen.addLine("Ready. Robot still during init (the Pinpoint calibrates).");
        screen.update();

        waitForStart();
        gamepad1.resetEdgeDetection();
        testPose.start();

        ElapsedTime loopTimer = new ElapsedTime();
        while (opModeIsActive()) {
            double loopMs = loopTimer.milliseconds();
            loopTimer.reset();
            bulkReads.clear();

            // Main TeleOp's order: buttons and sticks, then drive.update() (inside robot.update() there).
            Pose pose = testPose.update();
            drive.drive(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x, TestPose.alliance());
            drive.update();

            Velocity v = drive.velocity();
            testPose.addTelemetry(screen);
            if (Double.isNaN(pose.x()) || Double.isNaN(pose.heading())) {
                screen.addLine("!! Pose is NaN: the Pinpoint is not reading. Check its cable and pods.");
            }
            screen.addData("Pose", "x %.1f  y %.1f  heading %.1f deg",
                    pose.x(), pose.y(), Angles.wrapDegrees(Math.toDegrees(pose.heading())));
            screen.addData("Speed", "%.1f in/s, turning %.0f deg/s", Math.hypot(v.vx, v.vy), Math.toDegrees(v.omega));
            screen.addData("Follower mode", follower.mode());
            screen.addData("Pose hold (sticks let go)", !Drive.HOLD_WHEN_STOPPED ? "off"
                    : Drive.PREDICTIVE_HOLD ? "predictive: locks at once where it would stop"
                    : String.format("locks below %.1f in/s", Drive.HOLD_BELOW_SPEED));
            screen.addData("Heading hold", !Drive.HOLD_HEADING ? "off"
                    : Double.isNaN(drive.heldHeading()) ? "on, not holding"
                    : String.format("holding %.1f deg", Angles.wrapDegrees(Math.toDegrees(drive.heldHeading()))));
            screen.addData("Foresight blended for", "%.2f V", Constants.batteryVolts());
            screen.addData("Battery", "%.2f V", voltage.get());
            screen.addData("Loop", "%.1f ms", loopMs);
            screen.update();
        }
        drive.stop();
    }
}
