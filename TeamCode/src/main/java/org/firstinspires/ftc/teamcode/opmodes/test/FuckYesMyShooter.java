package org.firstinspires.ftc.teamcode.opmodes.test;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.field.Cell;
import org.firstinspires.ftc.teamcode.field.Corner;
import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.robot.hardware.BulkReads;
import org.firstinspires.ftc.teamcode.robot.hardware.VoltageCache;
import org.firstinspires.ftc.teamcode.robot.shot.ShotSolution;
import org.firstinspires.ftc.teamcode.robot.shot.ShotSolver;
import org.firstinspires.ftc.teamcode.robot.shot.ShotTables;
import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.robot.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;

/**
 * Filling ShotTables.SHOT_RPM while the shooter's gains can't be trusted (a weak printed part,
 * Dec 11 2026): the wheel is brought up slowly instead of jumping to its target.
 * Needs shooter, intake, transfer, transfer2, both turret servos and the Pinpoint. No drive
 * motors: push the robot by hand, the Pinpoint follows and the turret stays on the cell.
 *
 * Slow start: with the wheel on (Circle), the target given to Shooter climbs from the speed the
 * wheel is at toward TARGET_RPM at RAMP_UP_RPM_PER_SEC, and never runs more than
 * RAMP_MAX_LEAD_RPM ahead of the wheel, so kP can't add much power on the way up. Once it has
 * reached TARGET_RPM it stays there (a ball's dip gets the normal controller). A lower target
 * slides down as always (Shooter.RAMP_DOWN_RPM_PER_SEC), and wheel off coasts.
 *
 * Gamepad 1: Circle wheel on/off (off at every Start). Hold Cross to feed and fire nonstop
 * (intake and transfer at FEED_POWER, transfer2 forward); nothing feeds without it, or with the
 * wheel off. D-pad up/down and right/left step TARGET_RPM; Square sets it to the table's RPM
 * for this distance. Driver 2 relocalizes with Main TeleOp's buttons.
 *
 * The pose starts like Shooter Test's (TestPose.startOr(NEAR_RIGHT, ShooterTest.POSE_MAX_AGE_SEC)).
 * The screen's "LUT row" line is {distance, TARGET_RPM} in ShotTables.SHOT_RPM's form: copy it
 * once shots score from that spot.
 */
@Configurable
@TeleOp(name = "fuckyesmyshooter", group = "Test")
public class FuckYesMyShooter extends LinearOpMode {
    /** Wheel target once the slow start is done. Panels, or the D-pad. */
    public static double TARGET_RPM = 2200;
    /** How fast the target climbs while the wheel spins up, RPM per second. 0 or less: no slow start. */
    public static double RAMP_UP_RPM_PER_SEC = 400;
    /** While climbing, the target stays at most this far above the wheel's real RPM. */
    public static double RAMP_MAX_LEAD_RPM = 100;
    /** Intake and transfer power while Cross feeds. */
    public static double FEED_POWER = 1.0;
    /** D-pad up/down changes TARGET_RPM by this much. */
    public static double RPM_STEP_BIG = 100;
    /** D-pad right/left changes TARGET_RPM by this much. */
    public static double RPM_STEP_SMALL = 25;

    /** A long loop must not move the target far in one step. */
    private static final double MAX_RAMP_DT = 0.1;

    @Override
    public void runOpMode() {
        ShotSolver solver = new ShotSolver();
        Telemetry screen = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);
        BulkReads bulkReads = new BulkReads(hardwareMap);
        VoltageCache voltage = new VoltageCache(hardwareMap);
        Shooter shooter = new Shooter(hardwareMap, voltage);
        // The laptop reads and sets tuning values live (tools/tune_link.py); test OpModes only.
        TuneLink link = new TuneLink("fuckyesmyshooter").start();
        link.setRowSource(new TuneLink.RowSource() {
            @Override
            public void appendRow(StringBuilder line) {
                shooter.appendStreamRow(line);
            }
        });
        Intake intake = new Intake(hardwareMap);
        Transfer transfer = new Transfer(hardwareMap);
        Turret turret = new Turret(hardwareMap);
        TestPose testPose = new TestPose(hardwareMap, gamepad1, gamepad2);
        ElapsedTime rampTimer = new ElapsedTime();
        Cell cellSide = Cell.FAR;
        boolean on = false;
        // The target given to Shooter. 0 while the wheel is off.
        double ramped = 0;

        screen.addLine(testPose.startOrDescription(Corner.NEAR_RIGHT, ShooterTest.POSE_MAX_AGE_SEC));
        screen.addLine("Circle: wheel on/off (slow start). Hold Cross: feed and fire.");
        screen.update();

        try {
            waitForStart();
            // "WasPressed" remembers presses made during init: Circle would turn the wheel on at start.
            gamepad1.resetEdgeDetection();
            testPose.startOr(Corner.NEAR_RIGHT, ShooterTest.POSE_MAX_AGE_SEC);
            rampTimer.reset();
            while (opModeIsActive()) {
                bulkReads.clear();
                shooter.readSensors();
                turret.readSensors();
                Pose pose = testPose.update();
                boolean poseOk = !Double.isNaN(pose.x()) && !Double.isNaN(pose.y()) && !Double.isNaN(pose.heading());
                if (poseOk) cellSide = Field.cellForSide(pose.y(), cellSide);
                Pose cell = Field.cellTarget(TestPose.alliance(), cellSide);
                // The turret's aim: Main TeleOp's (shift across the opening), standing still.
                ShotSolution aim = poseOk ? solver.solveShot(pose, new Velocity(0, 0, 0), cell) : null;
                double distance = Double.NaN;
                if (poseOk) {
                    Pose aimPoint = ShotTables.shiftedAim(pose.x(), pose.y(), cell);
                    distance = Math.hypot(aimPoint.x() - pose.x(), aimPoint.y() - pose.y());
                }

                if (gamepad1.circleWasPressed()) on = !on;
                if (gamepad1.dpadUpWasPressed()) TARGET_RPM += RPM_STEP_BIG;
                if (gamepad1.dpadDownWasPressed()) TARGET_RPM -= RPM_STEP_BIG;
                if (gamepad1.dpadRightWasPressed()) TARGET_RPM += RPM_STEP_SMALL;
                if (gamepad1.dpadLeftWasPressed()) TARGET_RPM -= RPM_STEP_SMALL;
                if (gamepad1.squareWasPressed() && poseOk) TARGET_RPM = ShotTables.shotRpm(distance);
                if (TARGET_RPM < 0 || Double.isNaN(TARGET_RPM)) TARGET_RPM = 0;

                double dt = Math.min(rampTimer.seconds(), MAX_RAMP_DT);
                rampTimer.reset();
                ramped = on ? nextTarget(ramped, TARGET_RPM, shooter.rpm(), dt) : 0;
                boolean upToTarget = on && ramped >= TARGET_RPM;
                shooter.setTargetRpm(ramped);

                // Nothing feeds into a stopped wheel.
                boolean fire = on && gamepad1.cross;
                shooter.setFeeding(fire);
                if (fire) {
                    intake.feed(FEED_POWER);
                    transfer.feed(FEED_POWER);
                } else {
                    // No beams: the intake always collects, the transfer seats a ball and stops,
                    // and transfer2 runs backward to keep balls out of the wheel.
                    intake.collect(false);
                    transfer.collect(true);
                }

                shooter.update();
                // No pose, nothing to aim at: the target stays, so it holds its last angle.
                if (aim != null) turret.setTargetDeg(aim.turretDeg);
                turret.update();

                String tableProblem = ShotTables.orderProblem();
                if (tableProblem != null) screen.addLine("!! " + tableProblem + " (fix in Panels, ShotTables)");
                screen.addData("Wheel (Circle)", !on ? "off" : upToTarget
                        ? (shooter.atSpeed() ? "at speed" : "at target, settling")
                        : String.format("SLOW START, target now %.0f of %.0f", ramped, TARGET_RPM));
                screen.addData("Feed (hold Cross)", fire ? "FEEDING" : gamepad1.cross ? "wheel is off" : "off");
                if (fire && !(upToTarget && shooter.atSpeed())) screen.addLine("Wheel not at TARGET_RPM yet: these balls don't count.");
                if (fire && !turret.onTarget()) screen.addLine("Turret not there yet: these balls may miss.");
                screen.addData("Target RPM (Panels TARGET_RPM, D-pad, Square = table)", "%.0f", TARGET_RPM);
                if (poseOk) {
                    screen.addData("LUT row", "{%.1f, %.0f},  // x %.1f y %.1f h %.0f, %s cell, wheel %.0f rpm",
                            distance, TARGET_RPM, pose.x(), pose.y(), Math.toDegrees(pose.heading()),
                            cellSide, shooter.rpm());
                    screen.addData("SHOT_RPM there now", "%.0f (in range %.0f to %.0f in.)", ShotTables.shotRpm(distance),
                            ShotTables.SHOT_MIN_DISTANCE, ShotTables.SHOT_MAX_DISTANCE);
                } else {
                    screen.addLine("!! Pose is NaN: the Pinpoint is not reading. Check its cable and pods.");
                }
                screen.addData("Turret", "%s (%s)", aim != null ? "tracking the goal" : "holding, no pose",
                        turret.onTarget() ? "on target" : turret.canReach() ? "turning" : "past the limits");
                testPose.addTelemetry(screen);
                ShooterTest.drawField(poseOk ? pose : null, cell,
                        poseOk ? pose.heading() + Math.toRadians(turret.angleDeg()) : null);
                screen.addData("Tune link", link.status());
                shooter.addTelemetry(screen);
                intake.addTelemetry(screen);
                transfer.addTelemetry(screen);
                turret.addTelemetry(screen);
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
            screen.addData("Shooter log", shooter.saveLog("fuckyesmyshooter"));
            screen.update();
        }
    }

    /**
     * The next target to give Shooter. Climbing: from the wheel's own speed, at most
     * RAMP_UP_RPM_PER_SEC, and at most RAMP_MAX_LEAD_RPM above the wheel. At or above the goal:
     * the goal itself (Shooter slides down to a lower one by itself).
     */
    static double nextTarget(double ramped, double goal, double rpm, double dt) {
        if (goal <= 0) return 0;
        if (RAMP_UP_RPM_PER_SEC <= 0 || ramped >= goal) return goal;
        // Just turned on: start from the speed the wheel is coasting at.
        if (ramped <= 0) ramped = Math.max(rpm, 0);
        double next = ramped + RAMP_UP_RPM_PER_SEC * dt;
        next = Math.min(next, Math.max(rpm, 0) + Math.max(RAMP_MAX_LEAD_RPM, 0));
        // A target of exactly 0 means off to Shooter, so stay just above it while on.
        return Math.min(goal, Math.max(next, 1));
    }
}
