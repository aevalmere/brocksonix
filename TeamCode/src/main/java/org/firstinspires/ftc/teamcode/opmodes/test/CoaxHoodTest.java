package org.firstinspires.ftc.teamcode.opmodes.test;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Cell;
import org.firstinspires.ftc.teamcode.field.Field;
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
import org.firstinspires.ftc.teamcode.robot.subsystems.Storage;
import org.firstinspires.ftc.teamcode.robot.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;

import java.util.ArrayList;
import java.util.List;

/**
 * The coax turret aiming by itself: the turret and the hood always aim at the goal, from
 * the pose (TestPose: it carries over from the last OpMode, driver 2 relocalizes). Push
 * the robot around by hand; nothing drives. The hood is CoaxHood (CR servo "coax"
 * through the turret, tracked by "hoodEncoder"): start with the hood fully closed.
 * Coax Turret Test is the same hardware on the sticks, for setting it up first.
 *
 * Cross: switch between goal mode and angle mode. The turret aims at the goal in both.
 * D-pad left/right: goal, the cell on the driver's left/right.
 *
 * Goal mode, what Main TeleOp does. The wheel runs at COAX_RPM for the distance to the goal
 * plus an offset, D-pad up/down (±RPM_STEP). The hood follows COAX_HOOD_DEG for the distance
 * (ShotTables.COAX_USE_HOOD_TABLE, the default) or HoodSolver's angle for the RPM the wheel
 * really has. Right bumper (hold): once the hood is there and the turret is on target, the
 * door opens and the rail feeds. While RB stays held the door stays open, and the rail
 * pauses whenever either isn't ready. Letting go closes the door at once. Firing from one
 * spot at two or three offsets checks ShotTables.COAX_EXIT_SPEED.
 *
 * Angle mode, for mapping the table: you pick the RPM and the hood angle. Set MAP_RPM and
 * MAP_HOOD_DEG in Panels (page "CoaxHoodTest", live), like Shooter Test's TARGET_RPM.
 * D-pad up/down: hood ±ANGLE_STEP. Triangle: fully closed / fully open. Square: wheel on/off.
 * Right bumper (hold): fires like goal mode, once the wheel is at speed, the hood is there and
 * the turret is on the goal. When shots score, the screen prints the rows for the distance
 * the robot is at: copy them into ShotTables.COAX_RPM and COAX_HOOD_DEG. Fully closed and
 * fully open also check CoaxHood.MIN_LAUNCH_DEG and MAX_LAUNCH_DEG with a phone level.
 *
 * The seed table is GNCE Ditto's LutTuningSolver idea, with our own rule for
 * picking the RPM (HoodSolver.seedRpm):
 * https://github.com/GNCE/DECODEv2-Ditto/blob/c78b5268930d55c6d5a59c23922d9a8baf9f96e6/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/teleop/LutTuningSolver.java
 *
 * In init the screen shows the physics seeds for COAX_RPM, every 10 in. from 20 to
 * 130, written so the rows can be copied into ShotTables. Init again to recompute.
 */
@Configurable
@TeleOp(name = "Coax Hood Test", group = "Test")
public class CoaxHoodTest extends LinearOpMode {
    /** Highest RPM the seeds in init may use. */
    public static double SEED_MAX_RPM = 6000;
    /** Which cell to aim at: true = FAR cell, false = AUDIENCE cell. */
    public static boolean FAR_CELL = false;
    /** Angle mode: the hood angle, degrees above horizontal. D-pad up/down changes it too. */
    public static double MAP_HOOD_DEG = 32;
    /** Angle mode: the wheel speed while it is on (Square). */
    public static double MAP_RPM = 3700;
    /** Angle mode: D-pad up/down changes MAP_HOOD_DEG by this much. */
    public static double ANGLE_STEP = 1;
    /** Goal mode: D-pad up/down changes the RPM offset by this much. */
    public static double RPM_STEP = 100;
    /** Rail power while feeding (right bumper). Compare with ShotTables.SHOT_FEED_POWER. */
    public static double FEED_POWER = 1.0;

    @Override
    public void runOpMode() {
        Telemetry screen = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);
        BulkReads bulkReads = new BulkReads(hardwareMap);
        VoltageCache voltage = new VoltageCache(hardwareMap);
        Shooter shooter = new Shooter(hardwareMap, voltage);
        Door door = new Door(hardwareMap);
        Intake intake = new Intake(hardwareMap);
        Transfer transfer = new Transfer(hardwareMap);
        Storage storage = new Storage(hardwareMap);
        Turret turret = new Turret(hardwareMap, voltage);
        CoaxHood hood = new CoaxHood(hardwareMap);
        TestPose testPose = new TestPose(hardwareMap, gamepad1, gamepad2);
        ShotSolver solver = new ShotSolver();

        boolean goalMode = true;
        boolean mapWheelOn = false;
        double rpmOffset = 0;
        boolean doorWanted = false;

        screen.addLine(testPose.startDescription());
        screen.addLine("Start with the hood fully closed.");
        screen.addLine(String.format("Physics seeds for ShotTables.COAX_RPM (hood %.0f to %.0f deg, at most %.0f RPM):",
                CoaxHood.MIN_LAUNCH_DEG, CoaxHood.MAX_LAUNCH_DEG, SEED_MAX_RPM));
        for (String row : seedRows()) screen.addLine(row);
        screen.addLine("Seeds only: check every distance with real shots in goal mode.");
        screen.update();

        waitForStart();
        // "WasPressed" remembers presses made during init, which would fire on the first loop.
        gamepad1.resetEdgeDetection();
        testPose.start();
        Alliance alliance = TestPose.alliance();
        while (opModeIsActive()) {
            bulkReads.clear();
            shooter.readSensors();
            storage.update();
            turret.readSensors();
            hood.readSensors(turret.angleDeg());
            Pose pose = testPose.update();
            boolean poseOk = !Double.isNaN(pose.x()) && !Double.isNaN(pose.y()) && !Double.isNaN(pose.heading());

            if (gamepad1.crossWasPressed()) goalMode = !goalMode;
            // "WasPressed" means since the last time it was asked. Ask for every button every
            // loop, in both modes, so a press in one mode doesn't show up later in the other.
            boolean up = gamepad1.dpadUpWasPressed();
            boolean down = gamepad1.dpadDownWasPressed();
            boolean left = gamepad1.dpadLeftWasPressed();
            boolean right = gamepad1.dpadRightWasPressed();
            boolean triangle = gamepad1.triangleWasPressed();
            boolean square = gamepad1.squareWasPressed();
            if (left) FAR_CELL = Field.cellFromDriver(alliance, true) == Cell.FAR;
            if (right) FAR_CELL = Field.cellFromDriver(alliance, false) == Cell.FAR;

            // The goal, from the pose, at the RPM the wheel really has (the hood makes up for a dip).
            Pose cell = Field.cellTarget(alliance, FAR_CELL ? Cell.FAR : Cell.AUDIENCE);
            ShotSolution shot = poseOk
                    ? solver.solveCoaxShot(pose, new Velocity(0, 0, 0), cell, shooter.averageRpm())
                    : null;

            // Turret: at the goal in both modes. No pose: it stops where it is.
            if (shot != null) {
                turret.setTestPower(null);
                turret.setTargetDeg(shot.turretDeg);
            } else {
                turret.setTestPower(0.0);
            }

            if (goalMode) {
                if (up) rpmOffset += RPM_STEP;
                if (down) rpmOffset -= RPM_STEP;
                shooter.setTargetRpm(shot != null ? shot.rpm + rpmOffset : 0);
                // NaN (no angle scores at this RPM) is ignored: the hood keeps its last target.
                if (shot != null) hood.setTargetDeg(shot.launchDeg);
            } else {
                // Written into MAP_HOOD_DEG, so Panels shows the angle the D-pad picked.
                if (up) MAP_HOOD_DEG += ANGLE_STEP;
                if (down) MAP_HOOD_DEG -= ANGLE_STEP;
                if (triangle) {
                    // To whichever end is farther, so the move covers the whole travel.
                    double middle = (CoaxHood.MIN_LAUNCH_DEG + CoaxHood.MAX_LAUNCH_DEG) / 2;
                    MAP_HOOD_DEG = hood.commandedDeg() < middle ? CoaxHood.MAX_LAUNCH_DEG : CoaxHood.MIN_LAUNCH_DEG;
                }
                MAP_HOOD_DEG = Math.max(CoaxHood.MIN_LAUNCH_DEG, Math.min(CoaxHood.MAX_LAUNCH_DEG, MAP_HOOD_DEG));
                hood.setTargetDeg(MAP_HOOD_DEG);
                if (square) mapWheelOn = !mapWheelOn;
                shooter.setTargetRpm(mapWheelOn ? MAP_RPM : 0);
            }

            // Turret first, so the coax follows this loop's turret power (and the hood stays put).
            turret.update();
            hood.update(turret.power());

            // A ball only goes with the hood there and the turret on the goal. Goal mode: at the
            // solved angle. Angle mode: at your angle, with the wheel on and at speed.
            boolean ready = goalMode
                    ? shot != null && shot.valid && shot.hoodCanScore() && hood.atTarget() && turret.onTarget()
                    : shot != null && mapWheelOn && shooter.atSpeed() && hood.atTarget() && turret.onTarget();
            if (!gamepad1.right_bumper) doorWanted = false;
            else if (ready) doorWanted = true;

            shooter.setBoost(doorWanted);
            if (doorWanted) door.open();
            else door.close();

            if (doorWanted && ready && door.isFullyOpen()) {
                intake.feed(FEED_POWER);
                transfer.feed(FEED_POWER);
            } else if (doorWanted) {
                intake.stop();
                transfer.stop();
            } else {
                intake.collect(storage.isFull());
                transfer.collect(storage.slot1Occupied());
            }

            shooter.update();
            door.update();

            String tableProblem = ShotTables.orderProblem();
            if (tableProblem != null) screen.addLine("!! " + tableProblem + " (fix in Panels, ShotTables)");
            screen.addData("Mode (Cross)", goalMode ? "goal" : "angle");
            screen.addData("Goal (D-pad left/right)", FAR_CELL ? "FAR cell" : "AUDIENCE cell");
            if (shot == null) {
                screen.addLine("No pose: the turret stops and the wheel is off. Relocalize (driver 2).");
            } else {
                screen.addData("Distance", "%.0f in.%s", shot.distance, shot.valid ? "" : " (outside COAX_RPM's range)");
                screen.addData("Solved angle", shot.hoodCanScore()
                        ? String.format("%.1f deg at %.0f RPM", shot.launchDeg, shooter.averageRpm())
                        : "no shot at this RPM (hood keeps its target)");
            }
            if (goalMode) {
                double tableRpm = shot != null ? shot.rpm : 0;
                screen.addData("Target RPM (table + offset)", "%.0f + %.0f = %.0f (D-pad up/down)", tableRpm, rpmOffset, tableRpm + rpmOffset);
                screen.addData("Hood from", ShotTables.COAX_USE_HOOD_TABLE ? "COAX_HOOD_DEG table" : "physics, at the measured RPM (Ditto's way)");
                // The velocity row for this distance, ready to copy into COAX_RPM once the shots score.
                if (shot != null) screen.addData("COAX_RPM row", "{%.0f, %.0f},", shot.distance, tableRpm + rpmOffset);
                screen.addData("Ready", "hood %s, turret %s", hood.atTarget() ? "there" : "moving", turret.onTarget() ? "on target" : "turning");
                if (gamepad1.right_bumper && !ready) screen.addLine("RB: waiting for the hood and turret");
            } else {
                screen.addData("Map (Panels: MAP_RPM, MAP_HOOD_DEG)", "%.0f RPM, hood %.1f deg, wheel %s (Square)",
                        MAP_RPM, MAP_HOOD_DEG, mapWheelOn ? "on" : "off");
                screen.addData("Controls", "D-pad up/down hood ±%.0f, Triangle closed/open, hold RB: fire", ANGLE_STEP);
                screen.addData("Ready", "wheel %s, hood %s, turret %s", shooter.atSpeed() ? "at speed" : "not at speed",
                        hood.atTarget() ? "there" : "moving", turret.onTarget() ? "on target" : "turning");
                if (shot != null) {
                    // The rows for this distance, ready to copy once the shots score.
                    screen.addData("COAX_RPM row", "{%.0f, %.0f},", shot.distance, MAP_RPM);
                    screen.addData("COAX_HOOD_DEG row", "{%.0f, %.1f},", shot.distance, MAP_HOOD_DEG);
                }
            }
            hood.addTelemetry(screen);
            turret.addTelemetry(screen);
            shooter.addTelemetry(screen);
            storage.addTelemetry(screen);
            testPose.addTelemetry(screen);
            // Plain numbers, for the Panels graph.
            screen.addData("hoodDeg", hood.angleDeg());
            screen.addData("hoodTargetDeg", hood.commandedDeg());
            screen.addData("turretDeg", turret.angleDeg());
            screen.addData("Battery", "%.2f V", voltage.get());
            screen.update();
        }
        turret.setTestPower(0.0);
        turret.update();
        hood.stop();
    }

    /** One line per distance: "{distance, rpm},  // launch angle", ready to copy into COAX_RPM. */
    private static List<String> seedRows() {
        List<String> rows = new ArrayList<>();
        for (int distance = 20; distance <= 130; distance += 10) {
            double rpm = HoodSolver.seedRpm(distance, CoaxHood.MIN_LAUNCH_DEG, CoaxHood.MAX_LAUNCH_DEG, SEED_MAX_RPM);
            if (Double.isNaN(rpm)) {
                rows.add(String.format("%d in.: no shot under %.0f RPM", distance, SEED_MAX_RPM));
            } else {
                // From the seed RPM directly (seedLaunchDeg would run the whole seed scan again).
                double launchDeg = HoodSolver.launchDeg(distance, rpm, CoaxHood.MIN_LAUNCH_DEG, CoaxHood.MAX_LAUNCH_DEG);
                rows.add(String.format("{%d, %.0f},  // %.1f deg", distance, rpm, launchDeg));
            }
        }
        return rows;
    }
}
