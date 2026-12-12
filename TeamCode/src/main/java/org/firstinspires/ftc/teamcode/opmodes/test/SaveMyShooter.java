package org.firstinspires.ftc.teamcode.opmodes.test;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.field.Cell;
import org.firstinspires.ftc.teamcode.field.Corner;
import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.robot.hardware.BulkReads;
import org.firstinspires.ftc.teamcode.robot.hardware.VoltageCache;
import org.firstinspires.ftc.teamcode.robot.shot.ShotTables;
import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.robot.subsystems.Transfer;

/**
 * Shooter Test with no turret and no drive: everything is a Panels variable (page
 * "SaveMyShooter"). Needs shooter, intake, transfer, transfer2 and the Pinpoint.
 *
 * Pose: the same start as Shooter Test (TestPose.startOr(NEAR_RIGHT,
 * ShooterTest.POSE_MAX_AGE_SEC)): the carried pose if recent, else the NEAR_RIGHT corner,
 * trusted. Push the robot to a spot; driver 2 can still relocalize with Main TeleOp's buttons.
 * The screen shows a "LUT row" line, {distance, TARGET_RPM}, in ShotTables.SHOT_RPM's form,
 * with the pose, cell and measured RPM after it as a comment: copy it once shots score there.
 * The cell is the one on the robot's half (Field.cellForSide, as Shooter Test's AUTO_CELL).
 *
 * WHEEL_ON: wheel on at TARGET_RPM and continuous fire: intake and transfer feed together at
 * FEED_POWER, and transfer2 runs forward at Transfer.TRANSFER2_SHOOT_POWER into the shooter.
 * Wheel off: the intake keeps running at FEED_POWER too (not Intake.COLLECT_POWER), the
 * transfer runs Transfer.SEAT_MS and then stops, and transfer2 runs backward
 * (Transfer.TRANSFER2_IDLE_POWER) to keep them out of the wheel.
 * Intake.MAX_POWER still caps the intake.
 *
 * MOTOR_TEST (wheel off): the shooter motor runs open loop at MOTOR_TEST_POWER, for checking
 * Shooter.REVERSED and ENCODER_REVERSED.
 *
 * Shooter itself does what this test used to do on its own, in every OpMode: no braking
 * (MIN_POWER 0), no boost, and a lowered target slides down at Shooter.RAMP_DOWN_RPM_PER_SEC
 * (Panels page "Shooter") while atSpeed() checks the true target. Turning WHEEL_ON off coasts
 * (power 0), and turning it back on starts the slide from the speed the wheel is at.
 *
 * WHEEL_ON and MOTOR_TEST go back to false at every Init, so nothing spins
 * at Start: turn them on in Panels after Start.
 */
@Configurable
@TeleOp(name = "save my fucking shooter", group = "Test")
public class SaveMyShooter extends LinearOpMode {
    /** Wheel on and firing nonstop. Set false at every Init. */
    public static boolean WHEEL_ON = false;
    /** Wheel target while WHEEL_ON. */
    public static double TARGET_RPM = 2200;
    /** Intake and transfer power while feeding, and the intake's power while the wheel is off. */
    public static double FEED_POWER = 1.0;
    /** Wheel off only: run the shooter motor open loop at MOTOR_TEST_POWER. Set false at every Init. */
    public static boolean MOTOR_TEST = false;
    /** Power for the open-loop motor check. Keep it low. */
    public static double MOTOR_TEST_POWER = 0.2;

    @Override
    public void runOpMode() {
        WHEEL_ON = false;
        MOTOR_TEST = false;

        Telemetry screen = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);
        BulkReads bulkReads = new BulkReads(hardwareMap);
        VoltageCache voltage = new VoltageCache(hardwareMap);
        Shooter shooter = new Shooter(hardwareMap, voltage);
        // The laptop reads and sets tuning values live (tools/tune_link.py); test OpModes only.
        TuneLink link = new TuneLink("save-my-shooter").start();
        link.setRowSource(new TuneLink.RowSource() {
            @Override
            public void appendRow(StringBuilder line) {
                shooter.appendStreamRow(line);
            }
        });
        Intake intake = new Intake(hardwareMap);
        Transfer transfer = new Transfer(hardwareMap);
        TestPose testPose = new TestPose(hardwareMap, gamepad1, gamepad2);
        Cell cellSide = Cell.FAR;

        screen.addLine(testPose.startOrDescription(Corner.NEAR_RIGHT, ShooterTest.POSE_MAX_AGE_SEC));
        screen.addLine("No gamepad: set WHEEL_ON, TARGET_RPM and FEED_POWER in Panels after Start.");
        screen.update();

        try {
            waitForStart();
            testPose.startOr(Corner.NEAR_RIGHT, ShooterTest.POSE_MAX_AGE_SEC);
            while (opModeIsActive()) {
                bulkReads.clear();
                shooter.readSensors();
                Pose pose = testPose.update();
                boolean poseOk = !Double.isNaN(pose.x()) && !Double.isNaN(pose.y()) && !Double.isNaN(pose.heading());
                if (poseOk) cellSide = Field.cellForSide(pose.y(), cellSide);
                Pose cell = Field.cellTarget(TestPose.alliance(), cellSide);

                boolean fire = WHEEL_ON;
                if (TARGET_RPM < 0) TARGET_RPM = 0;
                if (!fire && MOTOR_TEST) {
                    shooter.setTestPower(MOTOR_TEST_POWER);
                } else {
                    shooter.setTargetRpm(fire ? TARGET_RPM : 0);
                }

                shooter.setFeeding(fire);
                if (fire) {
                    intake.feed(FEED_POWER);
                    transfer.feed(FEED_POWER);
                } else {
                    intake.feed(FEED_POWER);
                    transfer.collect(true);
                }

                shooter.update();

                if (poseOk) {
                    // The same distance Shooter Test and the shot solver use: to the shifted aim point.
                    Pose aimPoint = ShotTables.shiftedAim(pose.x(), pose.y(), cell);
                    double distance = Math.hypot(aimPoint.x() - pose.x(), aimPoint.y() - pose.y());
                    screen.addData("LUT row", "{%.1f, %.0f},  // x %.1f y %.1f h %.0f, %s cell, wheel %.0f rpm",
                            distance, TARGET_RPM, pose.x(), pose.y(), Math.toDegrees(pose.heading()),
                            cellSide, shooter.rpm());
                    screen.addData("SHOT_RPM there now", "%.0f", ShotTables.shotRpm(distance));
                } else {
                    screen.addLine("!! Pose is NaN: the Pinpoint is not reading. Check its cable and pods.");
                }
                testPose.addTelemetry(screen);
                ShooterTest.drawField(poseOk ? pose : null, cell, null);
                screen.addData("Wheel (WHEEL_ON)", fire ? "on, firing nonstop" : "off");
                screen.addData("Target RPM (TARGET_RPM)", "%.0f, sent %.0f (slides down at Shooter.RAMP_DOWN_RPM_PER_SEC %.0f)",
                        TARGET_RPM, shooter.sentRpm(), Shooter.RAMP_DOWN_RPM_PER_SEC);
                screen.addData("Feed power, intake + transfer (FEED_POWER)", "%.2f", FEED_POWER);
                screen.addData("Motor check (MOTOR_TEST, wheel off)", MOTOR_TEST && !fire
                        ? String.format("on, %.2f power", MOTOR_TEST_POWER) : "off");
                screen.addData("At speed", shooter.atSpeed());
                screen.addData("Tune link", link.status());
                shooter.addTelemetry(screen);
                intake.addTelemetry(screen);
                transfer.addTelemetry(screen);
                screen.addData("Battery", "%.2f V", voltage.get());
                screen.update();
                link.update();
            }
        } finally {
            link.close();
        }
        intake.stop();
        transfer.off();
        shooter.stop();
        if (Shooter.LOG) {
            screen.addData("Shooter log", shooter.saveLog("savemyshooter"));
            screen.update();
        }
    }
}
