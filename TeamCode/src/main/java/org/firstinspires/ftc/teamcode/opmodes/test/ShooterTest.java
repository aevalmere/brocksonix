package org.firstinspires.ftc.teamcode.opmodes.test;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.field.FieldManager;
import com.bylazar.field.PanelsField;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.field.Cell;
import org.firstinspires.ftc.teamcode.field.Corner;
import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.field.ShootingZone;
import org.firstinspires.ftc.teamcode.pedro.Constants;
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
 * Flywheel tuning and filling the shot tables. The pose carries over from the last OpMode,
 * so stopping and starting this test keeps it. With no pose saved in the last
 * POSE_MAX_AGE_SEC, it starts at the NEAR_RIGHT corner (driver 2's Cross spot: intake flat on
 * our alliance wall, side flat on the side wall to the drivers' right: the audience wall on red,
 * the far wall on blue), trusted: put the robot there in init.
 * Then push it, or drive it, and the Pinpoint follows. Driver 2 can still relocalize with Main
 * TeleOp's buttons. Drive to a spot with the sticks (Drive Test's stick code, RT slow), and
 * the screen shows the pose and the distance to the cell; Panels' field page draws
 * the robot and the cell. Find the RPM that scores, and put the distance and RPM into
 * ShotTables.SHOT_RPM (also live in Panels). Tune KS/KV/KP live in Panels (Shooter). The cell belongs
 * to TestPose.alliance(): the alliance last picked, else blue (RobotState.DEFAULT_ALLIANCE).
 *
 * No break beams needed. Cross: wheel on/off. The target is TARGET_RPM (Panels);
 * D-pad up/down changes it by a big step, left/right by a small one.
 * Continuous fire, no button: while the wheel is on, intake and transfer feed together
 * nonstop at FEED_POWER, at any wheel speed, and transfer2 runs forward at
 * Transfer.TRANSFER2_SHOOT_POWER into the shooter. With the wheel off the intake keeps
 * collecting, the transfer runs Transfer.SEAT_MS and then stops, and transfer2 runs
 * backward (Transfer.TRANSFER2_IDLE_POWER) to keep them out of the wheel.
 *
 * Before the first spin, with the wheel off: hold Square to run the motor open loop at
 * low power. It must push the shooting direction; if not, flip Shooter.REVERSED in Panels
 * (works live). RPM must read positive, or flip ENCODER_REVERSED.
 *
 * Turret: tracks the goal from the pose (TRACK_GOAL, the same aim as Main TeleOp:
 * ShotSolver, with the aim shift across the opening), so the robot can be pushed anywhere and
 * the turret stays on the cell. The cell is the one on the robot's half of the field, like a
 * match (AUTO_CELL; off: FAR_CELL picks it). TRACK_GOAL off locks it at TURRET_DEG instead.
 * With a NaN pose it holds its last angle. Feeding runs whenever the wheel is on, as always;
 * the screen says when the turret is not there yet.
 */
@Configurable
@TeleOp(name = "Shooter Test", group = "Test")
public class ShooterTest extends LinearOpMode {
    /** Power for the open-loop motor check (Square). Keep it low. */
    public static double MOTOR_TEST_POWER = 0.2;
    /** D-pad up/down changes the target RPM by this much. */
    public static double RPM_STEP_BIG = 100;
    /** D-pad left/right changes the target RPM by this much. */
    public static double RPM_STEP_SMALL = 25;
    /** Rail power while feeding. Compare with ShotTables.SHOT_FEED_POWER. Continuous Test feeds at it too. */
    public static double FEED_POWER = 1.0;
    /**
     * Wheel target while it is on (Cross), in this test only. Type it in Panels, or step it
     * with the D-pad. 2200 scored from one field tile off the GARDEN at the AUDIENCE cell.
     */
    public static double TARGET_RPM = 2200;
    /** The cell on the robot's half of the field (Field.cellForSide), like a match. Off: FAR_CELL picks it. */
    public static boolean AUTO_CELL = true;
    /** With AUTO_CELL off, which cell: true = FAR cell, false = AUDIENCE cell. */
    public static boolean FAR_CELL = true;
    /** The pose from the last OpMode is used if it was saved at most this many seconds ago; otherwise it starts at the NEAR_RIGHT corner. */
    public static double POSE_MAX_AGE_SEC = 600;
    /** Turret aims at the goal from the pose. Off: it locks at TURRET_DEG. */
    public static boolean TRACK_GOAL = true;
    /** Turret angle it locks at, degrees (0 = straight ahead, counter-clockwise positive). */
    public static double TURRET_DEG = 0;

    /** Panels' PEDRO_PATHING picture is 144 across; ours is Field.SIZE (see PlanDrawing). Drawing only. */
    private static final double TO_PANELS = 144 / Field.SIZE;

    @Override
    public void runOpMode() {
        ShotSolver solver = new ShotSolver();
        Telemetry screen = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);
        BulkReads bulkReads = new BulkReads(hardwareMap);
        VoltageCache voltage = new VoltageCache(hardwareMap);
        Shooter shooter = new Shooter(hardwareMap, voltage);
        // The laptop reads and sets tuning values live (tools/tune_link.py); test OpModes only.
        TuneLink link = new TuneLink("shooter-test").start();
        link.setRowSource(new TuneLink.RowSource() {
            @Override
            public void appendRow(StringBuilder line) {
                shooter.appendStreamRow(line);
            }
        });
        Intake intake = new Intake(hardwareMap);
        Transfer transfer = new Transfer(hardwareMap);
        // Moves nothing in init: Mecanum only sets directions and float mode, the Pinpoint only reads.
        Mecanum drivetrain = new Mecanum(hardwareMap, Constants.drivetrainConfig);
        Turret turret = new Turret(hardwareMap);
        TestPose testPose = new TestPose(hardwareMap, gamepad1, gamepad2);
        boolean on = false;

        screen.addLine(testPose.startOrDescription(Corner.NEAR_RIGHT, POSE_MAX_AGE_SEC));
        screen.update();

        try {
            waitForStart();
            // "WasPressed" remembers presses made during init: Cross would turn the wheel on at start.
            gamepad1.resetEdgeDetection();
            testPose.startOr(Corner.NEAR_RIGHT, POSE_MAX_AGE_SEC);
            while (opModeIsActive()) {
                bulkReads.clear();
                shooter.readSensors();
                turret.readSensors();
                Pose pose = testPose.update();
                boolean poseOk = !Double.isNaN(pose.x()) && !Double.isNaN(pose.y()) && !Double.isNaN(pose.heading());
                if (AUTO_CELL && poseOk) FAR_CELL = Field.cellForSide(pose.y(), FAR_CELL ? Cell.FAR : Cell.AUDIENCE) == Cell.FAR;
                Pose cell = Field.cellTarget(TestPose.alliance(), FAR_CELL ? Cell.FAR : Cell.AUDIENCE);
                // The turret's aim: Main TeleOp's (shift across the opening), standing still.
                ShotSolution aim = poseOk ? solver.solveShot(pose, new Velocity(0, 0, 0), cell) : null;
                drivetrain.drive(DriveTest.stickPowers(gamepad1), true);

                if (gamepad1.crossWasPressed()) on = !on;
                if (gamepad1.dpadUpWasPressed()) TARGET_RPM += RPM_STEP_BIG;
                if (gamepad1.dpadDownWasPressed()) TARGET_RPM -= RPM_STEP_BIG;
                if (gamepad1.dpadRightWasPressed()) TARGET_RPM += RPM_STEP_SMALL;
                if (gamepad1.dpadLeftWasPressed()) TARGET_RPM -= RPM_STEP_SMALL;
                if (TARGET_RPM < 0) TARGET_RPM = 0;

                // Continuous fire: feeding whenever the wheel is on.
                boolean fire = on;
                // Open loop at low power. Only with the wheel off, so it can't fight the closed loop.
                if (!on && gamepad1.square) {
                    shooter.setTestPower(MOTOR_TEST_POWER);
                } else {
                    shooter.setTargetRpm(on ? TARGET_RPM : 0);
                }
                // Shown only: feeding runs with the wheel either way, like before.
                boolean locked = turret.onTarget();

                shooter.setFeeding(fire);
                if (fire) {
                    intake.feed(FEED_POWER);
                    transfer.feed(FEED_POWER);
                } else {
                    // No beams: the intake always collects, and the transfer holds gently against transfer2.
                    intake.collect(false);
                    transfer.collect(true);
                }

                shooter.update();
                // No pose, nothing to aim at: the target stays, so it holds its last angle.
                if (!TRACK_GOAL) turret.setTargetDeg(TURRET_DEG);
                else if (aim != null) turret.setTargetDeg(aim.turretDeg);
                turret.update();

                String tableProblem = ShotTables.orderProblem();
                if (tableProblem != null) screen.addLine("!! " + tableProblem + " (fix in Panels, ShotTables)");
                screen.addData("Wheel (Cross)", on ? "on, firing nonstop" : "off");
                screen.addData("Motor check (hold Square, wheel off)", "%.2f power", MOTOR_TEST_POWER);
                screen.addData("Target RPM (Panels TARGET_RPM, D-pad)", "%.0f", TARGET_RPM);
                screen.addData("Turret", "%s (%s)", TRACK_GOAL ? (aim != null ? "tracking the goal" : "holding, no pose")
                        : String.format("locked at %.0f deg", TURRET_DEG),
                        turret.onTarget() ? "on target" : turret.canReach() ? "turning" : "past the limits");
                if (on && !locked) screen.addLine("Turret not there yet: these balls may miss.");
                screen.addData("At speed", shooter.atSpeed());
                testPose.addTelemetry(screen);
                if (poseOk) {
                    Pose aimPoint = ShotTables.shiftedAim(pose.x(), pose.y(), cell);
                    double distance = Math.hypot(aimPoint.x() - pose.x(), aimPoint.y() - pose.y());
                    screen.addData("Pose", "x %.1f  y %.1f  heading %.0f deg",
                            pose.x(), pose.y(), Math.toDegrees(pose.heading()));
                    screen.addData("Distance to " + (FAR_CELL ? "FAR" : "AUDIENCE") + " cell",
                            "%.1f in., %.0f deg off the front. SHOT_RPM there: %.0f",
                            distance, ShotTables.angleOffFront(pose.x(), pose.y(), cell),
                            ShotTables.shotRpm(distance));
                } else {
                    screen.addLine("!! Pose is NaN: the Pinpoint is not reading. Check its cable and pods.");
                }
                drawField(poseOk ? pose : null, cell,
                        poseOk ? pose.heading() + Math.toRadians(turret.angleDeg()) : null);
                screen.addData("Tune link", link.status());
                shooter.addTelemetry(screen);
                intake.addTelemetry(screen);
                transfer.addTelemetry(screen);
                turret.addTelemetry(screen);
                screen.addData("Battery", "%.2f V", voltage.get());
                screen.addData("Slow mode (RT)", DriveTest.slowHeld(gamepad1) ? "on" : "off");
                screen.update();
                link.update();
            }
        } finally {
            link.close();
        }
        drivetrain.stop();
        intake.stop();
        transfer.off();
        shooter.stop();
        if (Shooter.LOG) {
            screen.addData("Shooter log", shooter.saveLog("shootertest"));
            screen.update();
        }
    }

    /**
     * Panels only: the robot's outline (null pose: not drawn), the cell, and a line between
     * them. Panels sends at most every 100 ms, so this does nothing between sends.
     */
    private static void drawField(Pose pose, Pose cell) {
        drawField(pose, cell, null);
    }

    /**
     * The same, plus (when turretFieldRad isn't null) an orange line where the turret really
     * points, as a field angle: robot heading + turret angle. Continuous Test uses it.
     */
    static void drawField(Pose pose, Pose cell, Double turretFieldRad) {
        FieldManager field = PanelsField.INSTANCE.getField();
        if (!field.getShouldUpdateCanvas()) return;
        field.setOffsets(PanelsField.INSTANCE.getPresets().getPEDRO_PATHING());
        field.setStyle("red", "red", 0.8 * TO_PANELS);
        field.moveCursor(cell.x() * TO_PANELS, cell.y() * TO_PANELS);
        field.circle(2 * TO_PANELS);
        if (pose != null) {
            double[][] outline = ShootingZone.robotOutline(pose);
            field.setStyle(PanelsField.INSTANCE.getTRANSPARENT(), "limegreen", 0.8 * TO_PANELS);
            for (int i = 0; i < 4; i++) {
                int next = (i + 1) % 4;
                field.moveCursor(outline[0][i] * TO_PANELS, outline[1][i] * TO_PANELS);
                field.line(outline[0][next] * TO_PANELS, outline[1][next] * TO_PANELS);
            }
            // The intake end: a short line from the center toward the front.
            field.moveCursor(pose.x() * TO_PANELS, pose.y() * TO_PANELS);
            field.line((pose.x() + 6 * Math.cos(pose.heading())) * TO_PANELS, (pose.y() + 6 * Math.sin(pose.heading())) * TO_PANELS);
            field.setStyle(PanelsField.INSTANCE.getTRANSPARENT(), "yellow", 0.5 * TO_PANELS);
            field.moveCursor(pose.x() * TO_PANELS, pose.y() * TO_PANELS);
            field.line(cell.x() * TO_PANELS, cell.y() * TO_PANELS);
            if (turretFieldRad != null) {
                field.setStyle(PanelsField.INSTANCE.getTRANSPARENT(), "orange", 0.8 * TO_PANELS);
                field.moveCursor(pose.x() * TO_PANELS, pose.y() * TO_PANELS);
                field.line((pose.x() + 18 * Math.cos(turretFieldRad)) * TO_PANELS, (pose.y() + 18 * Math.sin(turretFieldRad)) * TO_PANELS);
            }
        }
        field.update();
    }
}
