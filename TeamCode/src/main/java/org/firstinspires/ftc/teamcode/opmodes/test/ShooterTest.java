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
import org.firstinspires.ftc.teamcode.robot.shot.HoodSolver;
import org.firstinspires.ftc.teamcode.robot.shot.ShotSolution;
import org.firstinspires.ftc.teamcode.robot.shot.ShotSolver;
import org.firstinspires.ftc.teamcode.robot.shot.ShotTables;
import org.firstinspires.ftc.teamcode.robot.subsystems.CoaxHood;
import org.firstinspires.ftc.teamcode.robot.subsystems.Door;
import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.robot.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;

/**
 * Flywheel tuning and filling the shot tables. The pose carries over from the last OpMode,
 * so stopping and starting this test keeps it. With no pose saved in the last
 * POSE_MAX_AGE_SEC, it starts at the NEAR_RIGHT corner (driver 2's Cross spot: intake flat on
 * our alliance wall, side flat on the audience wall), trusted: put the robot there in init.
 * Then push it, or drive it, and the Pinpoint follows. Driver 2 can still relocalize with Main
 * TeleOp's buttons. Drive to a spot with the sticks (Drive Test's stick code, RT slow), and
 * the screen shows the pose and the distance to the cell; Panels' field page draws
 * the robot and the cell. Find the RPM that scores, and put the pose and RPM into the
 * nearest of ShotTables' three shot spots (also live in Panels). Tune KS/KV/KP live in Panels (Shooter). The cell belongs
 * to TestPose.alliance(): the alliance last picked, red if there is none.
 *
 * No break beams needed. Cross: wheel on/off. The target is TARGET_RPM (Panels);
 * D-pad up/down changes it by a big step, left/right by a small one.
 * Continuous fire, no button: while the wheel is on, the door opens and, once it
 * is fully open, intake and transfer feed together nonstop, at any wheel speed.
 * With the wheel off the door closes, the intake keeps collecting and the
 * transfer holds balls against the door at Transfer.HOLD_POWER.
 *
 * USE_DOOR off leaves the door out: then it feeds as soon as the wheel is on, the
 * transfer stops instead of holding with the wheel off, and Triangle does nothing.
 *
 * Door positions (USE_DOOR on): with the wheel off, Triangle swings the door open/closed with the
 * rail stopped, so no ball goes through. Edit Door.OPEN_POSITION and
 * Door.CLOSED_POSITION in Panels (page "Door"); the servo follows live. (With Door.USE_CR on,
 * the door runs on Door's times instead: start with it closed.)
 *
 * Before the first spin, with the wheel off: hold Square to run only the left
 * motor, Circle to run only the right one, at low power. Each must push the
 * shooting direction; if not, flip its REVERSED flag in Panels (works live).
 * With the left motor running, RPM must read positive, or flip ENCODER_REVERSED.
 *
 * Hood angle (with the coax hood on the robot): HOOD_DEG in Panels, or LB/RB to step it by
 * HOOD_STEP. The hood moves there and stays locked there (CoaxHood holds it).
 *
 * Turret: tracks the goal from the pose (TRACK_GOAL, the same aim as Main TeleOp:
 * ShotSolver, with the aim shift across the opening), so the robot can be pushed anywhere and
 * the turret stays on the cell. The cell is the one on the robot's half of the field, like a
 * match (AUTO_CELL; off: FAR_CELL picks it). TRACK_GOAL off locks it at TURRET_DEG instead.
 * With a NaN pose it stops. Feeding runs whenever the wheel is on, as always; the screen says
 * when the hood or turret is not there yet. The screen
 * prints the COAX_RPM and COAX_HOOD_DEG rows for where the robot is.
 */
@Configurable
@TeleOp(name = "Shooter Test", group = "Test")
public class ShooterTest extends LinearOpMode {
    /** Power for the one-motor check (Square / Circle). Keep it low. */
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
    /**
     * Off: this test and Continuous Test leave the door servo alone (never built, never
     * written), feed as if the door were open, and stop the transfer instead of holding balls
     * against it. Turret Test always runs the door. Read at init: change it, then Init again.
     */
    public static boolean USE_DOOR = true;
    /** Coax hood: the launch angle it moves to and holds, degrees above horizontal. LB/RB step it. */
    public static double HOOD_DEG = 32;
    /** LB/RB change HOOD_DEG by this much. */
    public static double HOOD_STEP = 1;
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
        // Null while USE_DOOR is off: the door servo isn't even looked up.
        Door door = USE_DOOR ? new Door(hardwareMap) : null;
        Intake intake = new Intake(hardwareMap);
        Transfer transfer = new Transfer(hardwareMap);
        // Moves nothing in init: Mecanum only sets directions and float mode, the Pinpoint only reads.
        Mecanum drivetrain = new Mecanum(hardwareMap, Constants.drivetrainConfig);
        Turret turret = new Turret(hardwareMap, voltage);
        TestPose testPose = new TestPose(hardwareMap, gamepad1, gamepad2);
        // Optional, like in Robot: null without the coax servo and hood encoder. Start with the hood closed.
        CoaxHood hood = CoaxHood.isConfigured(hardwareMap) ? new CoaxHood(hardwareMap) : null;
        boolean on = false;
        boolean doorTestOpen = false;

        screen.addLine(testPose.startOrDescription(Corner.NEAR_RIGHT, POSE_MAX_AGE_SEC));
        if (hood != null) screen.addLine("Start with the hood fully closed.");
        screen.update();

        waitForStart();
        // "WasPressed" remembers presses made during init: Cross would turn the wheel on at start.
        gamepad1.resetEdgeDetection();
        testPose.startOr(Corner.NEAR_RIGHT, POSE_MAX_AGE_SEC);
        while (opModeIsActive()) {
            bulkReads.clear();
            shooter.readSensors();
            turret.readSensors();
            if (hood != null) hood.readSensors(turret.angleDeg());
            Pose pose = testPose.update();
            boolean poseOk = !Double.isNaN(pose.x()) && !Double.isNaN(pose.y()) && !Double.isNaN(pose.heading());
            if (AUTO_CELL && poseOk) FAR_CELL = Field.cellForSide(pose.y(), FAR_CELL ? Cell.FAR : Cell.AUDIENCE) == Cell.FAR;
            Pose cell = Field.cellTarget(TestPose.alliance(), FAR_CELL ? Cell.FAR : Cell.AUDIENCE);
            // The turret's aim: Main TeleOp's (shift across the opening), standing still.
            ShotSolution aim = poseOk ? solver.solveShot(pose, new Velocity(0, 0, 0), cell) : null;
            drivetrain.drive(DriveTest.stickPowers(gamepad1), true);

            if (gamepad1.crossWasPressed()) on = !on;
            // Door test only with the wheel off; turning the wheel on ends it.
            if (gamepad1.triangleWasPressed() && !on && door != null) doorTestOpen = !doorTestOpen;
            if (on) doorTestOpen = false;
            if (gamepad1.dpadUpWasPressed()) TARGET_RPM += RPM_STEP_BIG;
            if (gamepad1.dpadDownWasPressed()) TARGET_RPM -= RPM_STEP_BIG;
            if (gamepad1.dpadRightWasPressed()) TARGET_RPM += RPM_STEP_SMALL;
            if (gamepad1.dpadLeftWasPressed()) TARGET_RPM -= RPM_STEP_SMALL;
            if (TARGET_RPM < 0) TARGET_RPM = 0;
            if (gamepad1.rightBumperWasPressed()) HOOD_DEG += HOOD_STEP;
            if (gamepad1.leftBumperWasPressed()) HOOD_DEG -= HOOD_STEP;
            HOOD_DEG = Math.max(CoaxHood.MIN_LAUNCH_DEG, Math.min(CoaxHood.MAX_LAUNCH_DEG, HOOD_DEG));

            // Continuous fire: feeding whenever the wheel is on.
            boolean fire = on;
            // One motor alone, open loop. Only with the wheel off, so it can't fight the closed loop.
            boolean testLeft = !on && gamepad1.square;
            boolean testRight = !on && gamepad1.circle;
            if (testLeft || testRight) {
                shooter.setTestPowers(testLeft ? MOTOR_TEST_POWER : 0, testRight ? MOTOR_TEST_POWER : 0);
            } else {
                shooter.setTargetRpm(on ? TARGET_RPM : 0);
            }
            shooter.setBoost(fire);
            if (door != null) {
                if (fire || doorTestOpen) door.open();
                else door.close();
            }
            // No door: nothing to wait for.
            boolean doorFullyOpen = door == null || door.isFullyOpen();
            // Shown only: feeding runs with the wheel either way, like before.
            boolean locked = (hood == null || hood.atTarget()) && turret.onTarget();

            if (doorTestOpen) {
                // Door test: the rail stays still, so balls don't roll into the wheel.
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
                intake.collect(false);
                transfer.stop();
            } else {
                // No beams: the intake always collects, and the transfer holds gently against the closed door.
                intake.collect(false);
                transfer.collect(true);
            }

            shooter.update();
            if (door != null) door.update();
            // Turret first, then the hood, so the coax follows this loop's turret power.
            if (!TRACK_GOAL) {
                turret.setTestPower(null);
                turret.setTargetDeg(TURRET_DEG);
            } else if (aim != null) {
                turret.setTestPower(null);
                turret.setTargetDeg(aim.turretDeg);
            } else {
                // No pose, nothing to aim at: stop where it is.
                turret.setTestPower(0.0);
            }
            turret.update();
            if (hood != null) {
                // Every loop, so a Panels edit to HOOD_DEG moves it live.
                hood.setTargetDeg(HOOD_DEG);
                hood.update(turret.power());
            }

            String tableProblem = ShotTables.orderProblem();
            if (tableProblem != null) screen.addLine("!! " + tableProblem + " (fix in Panels, ShotTables)");
            screen.addData("Wheel (Cross)", on ? "on, firing nonstop" : "off");
            screen.addData("One motor (hold, wheel off)", "Square = left, Circle = right, %.2f power", MOTOR_TEST_POWER);
            screen.addData("Target RPM (Panels TARGET_RPM, D-pad)", "%.0f", TARGET_RPM);
            if (hood != null) screen.addData("Hood angle (Panels HOOD_DEG, LB/RB)", "%.1f deg", HOOD_DEG);
            screen.addData("Turret", "%s (%s)", TRACK_GOAL ? (aim != null ? "tracking the goal" : "stopped, no pose")
                    : String.format("locked at %.0f deg", TURRET_DEG), turret.onTarget() ? "on target" : "turning");
            if (on && !locked) screen.addLine("Hood or turret not there yet: these balls may miss.");
            if (door != null) {
                screen.addData("Door test (Triangle, wheel off)", doorTestOpen ? "door OPEN, rail stopped" : "off");
                screen.addData("Door positions (Panels, Door)", "open %.3f  closed %.3f",
                        Door.OPEN_POSITION, Door.CLOSED_POSITION);
                door.addTelemetry(screen);
            } else {
                screen.addData("Door", "off (USE_DOOR), not moved");
            }
            screen.addData("At speed", shooter.atSpeed());
            testPose.addTelemetry(screen);
            if (poseOk) {
                double distance = Math.hypot(cell.x() - pose.x(), cell.y() - pose.y());
                screen.addData("Pose", "x %.1f  y %.1f  heading %.0f deg",
                        pose.x(), pose.y(), Math.toDegrees(pose.heading()));
                screen.addData("Distance to " + (FAR_CELL ? "FAR" : "AUDIENCE") + " cell",
                        "%.1f in., %.0f deg off the front. Static RPM there now: %.0f",
                        distance, ShotTables.angleOffFront(pose.x(), pose.y(), cell),
                        ShotTables.staticShotRpm(pose.x(), pose.y(), cell));
                if (hood != null) {
                    double physics = HoodSolver.launchDeg(distance, shooter.averageRpm(),
                            CoaxHood.MIN_LAUNCH_DEG, CoaxHood.MAX_LAUNCH_DEG);
                    screen.addData("Physics hood angle at this RPM", Double.isNaN(physics) ? "none scores" : String.format("%.1f deg", physics));
                    screen.addLine(String.format("When it scores, COAX_RPM row: {%.0f, %.0f}   COAX_HOOD_DEG row: {%.0f, %.1f}",
                            distance, TARGET_RPM, distance, HOOD_DEG));
                }
            } else {
                screen.addLine("!! Pose is NaN: the Pinpoint is not reading. Check its cable and pods.");
            }
            drawField(poseOk ? pose : null, cell,
                    poseOk ? pose.heading() + Math.toRadians(turret.angleDeg()) : null);
            shooter.addTelemetry(screen);
            intake.addTelemetry(screen);
            transfer.addTelemetry(screen);
            turret.addTelemetry(screen);
            if (hood != null) hood.addTelemetry(screen);
            screen.addData("Battery", "%.2f V", voltage.get());
            screen.addData("Slow mode (RT)", DriveTest.slowHeld(gamepad1) ? "on" : "off");
            screen.update();
        }
        drivetrain.stop();
        turret.setTestPower(0.0);
        turret.update();
        if (hood != null) hood.stop();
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
