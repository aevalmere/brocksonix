package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.field.FieldManager;
import com.bylazar.field.PanelsField;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.driver.AllianceSelector;
import org.firstinspires.ftc.teamcode.driver.Feedback;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Corner;
import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.field.ShootingZone;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.RobotState;
import org.firstinspires.ftc.teamcode.robot.Warning;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.Angles;
import org.firstinspires.ftc.teamcode.util.DriveCurve;

/**
 * Driver 1 (gamepad1) drives, fires, intakes and turns zone fire on and off.
 * RB fires anywhere: the robot shoots or passes by itself (Robot's class comment).
 * With zone fire on (Triangle), being in the shooting zone fires too, once the
 * shot is ready. Parked in the zone the rail keeps feeding, so balls picked up
 * there go straight through.
 *
 * Driver 2 (gamepad2) handles what is easy to watch from the side: which of our
 * HIVE's cells is up (LB = the cell on the driver's left, RB = right),
 * relocalizing, and aim trims on the sticks. For relocalizing, the left hand
 * covers the left corners and the right hand the right ones, and the button
 * points the way the intake faces: toward the driver, away, or at the side wall.
 *
 * The full button map is in TELEOP_PLAN.md.
 */
@Configurable
@TeleOp(name = "Main TeleOp")
public class MainTeleOp extends LinearOpMode {
    // TODO(10): Set to false before competition.
    /**
     * true: every value, every loop, so Panels shows live values while tuning, and the
     * shooting zone is drawn on the Panels field page.
     * false: only the warnings, the goal and zone fire lines and loop time, every
     * TELEMETRY_INTERVAL_MS. Autos use this too.
     */
    public static boolean FULL_TELEMETRY = true;
    // TODO(12): Watch Loop ms with everything running, goal under 15. Check again with FULL_TELEMETRY false.
    public static double TELEMETRY_INTERVAL_MS = 200;
    // TODO(12): Driver 2 practice: a typical miss should take about a second of full stick to fix. Raise it if fixing takes too long, lower it if the trim is hard to stop in the right place.
    /** Driver 2's left stick, full left or right: how fast the turret trim moves, degrees per second. */
    public static double TURRET_TRIM_RATE_DEG_PER_SEC = 4;
    /**
     * Keeps the turret in an arc around the robot's back, so the shooter never swings to the front
     * (the user's call, Dec 13 2026). An aim outside the arc sends the turret to the arc's edge and
     * shows the turret limit warning until the robot turns. Read every loop, so Panels edits apply live.
     */
    public static boolean TURRET_BACK_ONLY = true;
    /** The turret servo position that points straight back (the user, Dec 13 2026: 0.1). The arc is centered on it, whatever angle the calibration calls it. */
    public static double TURRET_BACK_POSITION = 0.1;
    /** How far either side of the back the turret may turn, degrees: 90 is the back's -90 to +90. */
    public static double TURRET_BACK_HALF_DEG = 90;
    // TODO(12): Same as the turret trim, for shots that land short or long.
    /** Driver 2's right stick, full up or down: how fast the RPM trim moves, RPM per second. */
    public static double RPM_TRIM_RATE_PER_SEC = 75;
    // TODO(12): Raise it if a resting stick still moves a trim; lower it if a small push does nothing.
    /** Driver 2's trim sticks count as 0 under this, so a resting stick never moves a trim. */
    public static double TRIM_STICK_DEADBAND = 0.15;
    // TODO(12): Raise it if a resting finger fires LT; lower it if a full pull doesn't register.
    /** How far a trigger (LT, unjam) must be pulled to count as pressed. Test OpModes use it too. */
    public static double TRIGGER_THRESHOLD = 0.5;

    /** A slow loop counts as at most this long for the trims, so one stalled loop can't jump a trim. */
    public static final double MAX_TRIM_LOOP_SEC = 0.1;
    /** Panels' PEDRO_PATHING picture is 144 across; ours is Field.SIZE (see PlanDrawing). Drawing only. */
    private static final double TO_PANELS = 144 / Field.SIZE;

    private Robot robot;
    private Feedback feedback;

    @Override
    public void runOpMode() {
        Telemetry screen = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);
        Scheduler.reset();
        robot = new Robot(hardwareMap);
        // TeleOp never reads the hive camera: stop its polling now, not at the end.
        robot.hiveCamera.stop();
        feedback = new Feedback(gamepad1, gamepad2);

        AllianceSelector allianceSelector = new AllianceSelector(gamepad1, gamepad2);
        Pose savedPose = RobotState.recentPose();
        Alliance savedAlliance = RobotState.alliance;

        while (opModeInInit()) {
            allianceSelector.update(screen);
            // The saved pose is in the old alliance's frame, so switching drops it.
            if (RobotState.alliance != savedAlliance) savedPose = null;
            // Without a saved pose, field-centric driving uses a guessed heading: intake facing the driver.
            screen.addData("Start pose", savedPose == null
                    ? "unknown: set the robot down with the intake facing you, and relocalize in a corner before shooting"
                    : "from the last OpMode " + savedPose);
            screen.update();
        }
        // "WasPressed" remembers presses made during init, which would fire on the first loop
        // (a relocalize, an intake toggle, zone fire). Start with none.
        gamepad1.resetEdgeDetection();
        gamepad2.resetEdgeDetection();

        startPose(robot, savedPose);

        ElapsedTime loopTimer = new ElapsedTime();
        ElapsedTime sinceTelemetry = new ElapsedTime();
        while (opModeIsActive()) {
            double loopMs = loopTimer.milliseconds();
            loopTimer.reset();

            // Same order as auto: buttons, then commands, then update applies both in this loop.
            applyTurretArc(robot);
            driverOne(robot, gamepad1);
            driverTwo(robot, feedback, gamepad2, Math.min(loopMs / 1000, MAX_TRIM_LOOP_SEC));
            Scheduler.execute();
            robot.update();
            feedback.update(robot.storage, robot.warnings());

            if (FULL_TELEMETRY || sinceTelemetry.milliseconds() >= TELEMETRY_INTERVAL_MS) {
                sinceTelemetry.reset();
                robot.addWarnings(screen);
                // Driver Station lines the drivers need in a match, so they show with FULL_TELEMETRY off too.
                screen.addData("Goal", robot.goalStatus());
                screen.addData("Zone fire", robot.zoneFireStatus());
                screen.addData("Move shot", robot.moveShotStatus());
                screen.addData("Loop", "%.1f ms", loopMs);
                if (FULL_TELEMETRY) {
                    robot.addTelemetry(screen);
                    drawShootingZone(robot);
                }
                screen.update();
            }
        }
        feedback.stop();
        robot.stop();
    }

    /** Sets or clears the turret's back-only arc. Move Shot Tune and Remote Tune call it too, so they match Main TeleOp. */
    public static void applyTurretArc(Robot robot) {
        if (TURRET_BACK_ONLY) {
            double back = Turret.angleFor(TURRET_BACK_POSITION);
            robot.turret.setArcLimit(back, TURRET_BACK_HALF_DEG);
            robot.idleTurretDeg = Angles.wrapDegrees(back);
        } else {
            robot.turret.setArcLimit(Double.NaN, 180);
            robot.idleTurretDeg = 0;
        }
    }

    /**
     * The pose after init: the saved one (trusted), or with none the near-right corner, not
     * trusted, so nothing fires until driver 2 relocalizes. Move Shot Tune starts the same way.
     */
    public static void startPose(Robot robot, Pose savedPose) {
        if (savedPose != null) {
            robot.setPose(savedPose, true);
        } else if (RobotState.alliance != null) {
            robot.setPose(Field.cornerPose(RobotState.alliance, Corner.NEAR_RIGHT), false);
        }
    }

    /** Driver 1's sticks and buttons. Static, so Move Shot Tune drives and fires with exactly the same code. */
    public static void driverOne(Robot robot, Gamepad pad) {
        // The alliance is never null now (RobotState.DEFAULT_ALLIANCE); the check stays as a cheap guard.
        robot.drive.drive(
                -pad.left_stick_y,
                -pad.left_stick_x,
                -pad.right_stick_x,
                RobotState.alliance != null ? RobotState.alliance : RobotState.DEFAULT_ALLIANCE);
        driverOneButtons(robot, pad);
    }

    /** Driver 1's buttons without the sticks: Remote Tune uses this while the laptop drives. */
    public static void driverOneButtons(Robot robot, Gamepad pad) {

        // These are set from the buttons every loop. A macro that sets one of them too
        // has to be OR-ed in here, or the button overwrites it on the next loop.
        // RB fires anywhere, zone fire or not. Robot picks shoot or pass.
        robot.shootHeld = pad.right_bumper;
        robot.unjamHeld = pad.left_trigger > TRIGGER_THRESHOLD;

        if (pad.leftBumperWasPressed()) robot.flowerIntake.toggle();
        if (pad.triangleWasPressed()) robot.zoneFire = !robot.zoneFire;
    }

    /** Driver 2's buttons: relocalize, trims. No up cell: the robot shoots at the cell on its own half. Move Shot Tune uses it too, and marks shots with buttons not used here. */
    public static void driverTwo(Robot robot, Feedback feedback, Gamepad pad, double loopSec) {
        // Relocalize, with the robot pushed into the corner (or its intake flat on the side wall).
        // Left hand, left side: D-pad down = near corner, up = far corner, left = heading only.
        // Right hand, right side: Cross = near corner, Triangle = far corner, Circle = heading only.
        // Both drivers feel one buzz when it happened.
        if (pad.dpadDownWasPressed() && robot.relocalize(Corner.NEAR_LEFT)) feedback.relocalized();
        if (pad.dpadUpWasPressed() && robot.relocalize(Corner.FAR_LEFT)) feedback.relocalized();
        if (pad.dpadLeftWasPressed() && robot.relocalizeHeading(true)) feedback.relocalized();
        if (pad.crossWasPressed() && robot.relocalize(Corner.NEAR_RIGHT)) feedback.relocalized();
        if (pad.triangleWasPressed() && robot.relocalize(Corner.FAR_RIGHT)) feedback.relocalized();
        if (pad.circleWasPressed() && robot.relocalizeHeading(false)) feedback.relocalized();

        // Trims: holding a stick moves the trim slowly, at a rate per second, so it is the
        // same at any loop speed. The SDK reads stick left and stick up as -1, hence the minus.
        // Left stick left: turret counter-clockwise (positive).
        double turretStick = DriveCurve.shape(-pad.left_stick_x, TRIM_STICK_DEADBAND, 0);
        robot.turret.addTrim(turretStick * TURRET_TRIM_RATE_DEG_PER_SEC * loopSec);
        // Right stick up: more RPM.
        double upStick = DriveCurve.shape(-pad.right_stick_y, TRIM_STICK_DEADBAND, 0);
        robot.shooter.addTrim(upStick * RPM_TRIM_RATE_PER_SEC * loopSec);
    }

    /**
     * Practice aid, Panels only: the shooting zone that counts now, and the robot's outline,
     * green while it is in the zone and red outside. Panels sends at most every 100 ms, so
     * this does nothing between sends. Nothing else draws on the field page in this OpMode.
     * turretcooked draws it too.
     */
    public static void drawShootingZone(Robot robot) {
        if (RobotState.alliance == null) return;
        FieldManager field = PanelsField.INSTANCE.getField();
        if (!field.getShouldUpdateCanvas()) return;
        field.setOffsets(PanelsField.INSTANCE.getPresets().getPEDRO_PATHING());
        drawShape(field, ShootingZone.corners(RobotState.alliance, robot.shootingZoneCell()), "yellow");
        if (!robot.warnings().contains(Warning.POSE_NAN)) {
            drawShape(field, ShootingZone.robotOutline(robot.drive.pose()), robot.inShootingZone() ? "limegreen" : "red");
        }
        field.update();
    }

    /** Draws a closed shape (x of each corner in [0], y in [1], field inches) in Panels inches. */
    private static void drawShape(FieldManager field, double[][] shape, String color) {
        double[] xs = shape[0];
        double[] ys = shape[1];
        field.setStyle(PanelsField.INSTANCE.getTRANSPARENT(), color, 0.8 * TO_PANELS);
        for (int i = 0; i < xs.length; i++) {
            int next = (i + 1) % xs.length;
            field.moveCursor(xs[i] * TO_PANELS, ys[i] * TO_PANELS);
            field.line(xs[next] * TO_PANELS, ys[next] * TO_PANELS);
        }
    }
}
