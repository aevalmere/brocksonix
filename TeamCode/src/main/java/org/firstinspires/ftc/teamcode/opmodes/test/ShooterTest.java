package org.firstinspires.ftc.teamcode.opmodes.test;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.field.FieldManager;
import com.bylazar.field.PanelsField;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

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
import org.firstinspires.ftc.teamcode.robot.subsystems.Drive;
import org.firstinspires.ftc.teamcode.robot.subsystems.FlowerIntake;
import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.robot.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;

/**
 * The one shooter test: drive, auto-aim the turret, set the RPM in Panels, shoot when told.
 * It replaces "save my fucking shooter" and "fuckyesmyshooter". Needs shooter, intake,
 * transfer, transfer2, both turret servos, both flower servos, the four drive motors and the
 * Pinpoint. No break beams.
 *
 * Nothing runs at Start but the drive: the wheel, intake and transfer motors stay at 0 (the
 * flower intake goes up and stays up the whole time). You turn each on yourself.
 *
 * Init: Triangle turns auto-aim on or off (the screen says which). Off, the turret locks at
 * TURRET_DEG. TRACK_GOAL in Panels does the same, live, any time.
 *
 * Gamepad 1 (sticks drive field-centric, stick up = away from the driver's alliance wall, with the
 * heading from the pose; RT = slow; Circle switches to robot-centric and back):
 * - RB: wheel on/off (a toggle). It climbs slowly to TARGET_RPM (RAMP_UP_RPM_PER_SEC, never more than
 *   RAMP_MAX_LEAD_RPM above the wheel; 0 or less: no slow start). Off coasts.
 * - Options (wheel and rail off, no balls in the rail): transfer2 autotune. It steps transfer2 open loop
 *   through five powers (about 6 s), fits kF and kV, measures the lag and sets kP by a rule of thumb
 *   (Transfer2Autotune), then writes them to Transfer.T2_KF / T2_KV / T2_KP (live; copy them into
 *   Transfer.java) when TRANSFER2_AUTOTUNE_APPLY is on. Options again cancels.
 * - Hold Cross: transfer2 alone, closed loop at Transfer.T2_SHOOT_RPM (nothing else runs), for tuning
 *   Transfer.T2_KF / T2_KV / T2_KP / T2_KI in Panels (page "Transfer") like the shooter's. The screen
 *   shows its RPM and target; with Transfer.T2_CLOSED_LOOP on, LB's feed uses the same loop (and
 *   waits for it to come up to speed) instead of TRANSFER2_POWER.
 * - LB: feed on/off (a toggle). The intake, transfer and transfer2 each run at their own power
 *   (INTAKE_POWER, TRANSFER_POWER, TRANSFER2_POWER, all in Panels). With the wheel off transfer2
 *   runs backward (Transfer.TRANSFER2_IDLE_POWER) instead, so balls load but never reach the wheel.
 * - D-pad up/down: TARGET_RPM by RPM_STEP_BIG; left/right by RPM_STEP_SMALL. Or type
 *   TARGET_RPM in Panels (page "ShooterTest"). Square: TARGET_RPM from the table for this distance.
 * - Hold Triangle with the wheel off: the shooter motor open loop at MOTOR_TEST_POWER. It must
 *   push the shooting direction; if not, flip Shooter.REVERSED in Panels. RPM must read
 *   positive, or flip ENCODER_REVERSED.
 *
 * The pose carries over from the last OpMode. With none saved in the last POSE_MAX_AGE_SEC it
 * starts at the NEAR_RIGHT corner (driver 2's Cross spot), trusted: put the robot there in init.
 * Driver 2 can relocalize with Main TeleOp's buttons. The screen shows the pose, the distance
 * to the cell and a "LUT row" line, {distance, TARGET_RPM}, in ShotTables.SHOT_RPM's form: copy
 * it once shots score from that spot. Panels' field page draws the robot, the cell and the
 * turret's line. The cell is the one on the robot's half (AUTO_CELL; off: FAR_CELL picks it),
 * for TestPose.alliance().
 *
 * Turret: ShotSolver, standing still, the same aim as Main TeleOp (shift across the opening).
 * With a NaN pose it holds its last angle.
 */
@Configurable
@TeleOp(name = "Shooter Test", group = "Test")
public class ShooterTest extends LinearOpMode {
    /** Power for the open-loop motor check (hold Triangle, wheel off). Keep it low. */
    public static double MOTOR_TEST_POWER = 0.2;
    /** D-pad up/down changes the target RPM by this much. */
    public static double RPM_STEP_BIG = 100;
    /** D-pad left/right changes the target RPM by this much. */
    public static double RPM_STEP_SMALL = 25;
    /** Intake power while LB has the rail on. Continuous Test feeds its intake at it too. */
    public static double INTAKE_POWER = 1.0;
    /** Transfer power while LB has the rail on. Continuous Test feeds its transfer at it too. */
    public static double TRANSFER_POWER = 1.0;
    /** transfer2 power (forward, into the shooter) while LB has the rail on and the wheel is on. */
    public static double TRANSFER2_POWER = Transfer.TRANSFER2_SHOOT_POWER;
    /**
     * Wheel target while it is on (Cross), in this test only. Type it in Panels, or step it
     * with the D-pad. 2200 scored from one field tile off the GARDEN at the AUDIENCE cell.
     */
    public static double TARGET_RPM = 2200;
    /** How fast the target climbs while the wheel spins up, RPM per second. 0 or less: no slow start. */
    public static double RAMP_UP_RPM_PER_SEC = 400;
    /** While climbing, the target stays at most this far above the wheel's real RPM. */
    public static double RAMP_MAX_LEAD_RPM = 100;
    /** The cell on the robot's half of the field (Field.cellForSide), like a match. Off: FAR_CELL picks it. */
    public static boolean AUTO_CELL = true;
    /** With AUTO_CELL off, which cell: true = FAR cell, false = AUDIENCE cell. */
    public static boolean FAR_CELL = true;
    /** The pose from the last OpMode is used if it was saved at most this many seconds ago; otherwise it starts at the NEAR_RIGHT corner. */
    public static double POSE_MAX_AGE_SEC = 600;
    /** Turret aims at the goal from the pose. Off: it locks at TURRET_DEG. Triangle in init flips it. */
    public static boolean TRACK_GOAL = true;
    /** Turret angle it locks at, degrees (0 = straight ahead, counter-clockwise positive). */
    public static double TURRET_DEG = 0;

    /** The transfer2 autotune writes its result into Transfer.T2_KF, T2_KV and T2_KP. Off: it only shows it. */
    public static boolean TRANSFER2_AUTOTUNE_APPLY = true;

    /**
     * Laptop switches (tools/transfer2_tune.py, over the tune link: "set ShooterTest.REMOTE_WHEEL true"). Each
     * works like its button, OR-ed with it. All go false at every Init, when the laptop goes silent for
     * REMOTE_TIMEOUT_SEC, or when it disconnects. The wheel runs at TARGET_RPM.
     */
    public static boolean REMOTE_WHEEL = false;
    /** Like LB: the rail on (intake, transfer, transfer2 at their Panels powers; transfer2 backward with the wheel off). */
    public static boolean REMOTE_RAIL = false;
    /** Like holding Cross: transfer2 alone, see T2_ALONE_OPEN_LOOP. */
    public static boolean REMOTE_T2_ALONE = false;
    /** Set true to start the transfer2 autotune (like Options); the OpMode sets it back to false. */
    public static boolean REMOTE_AUTOTUNE = false;
    /** Silence from the laptop longer than this turns every REMOTE_ switch off. */
    public static double REMOTE_TIMEOUT_SEC = 1.5;
    /** transfer2 alone (Cross or REMOTE_T2_ALONE): false = closed loop at Transfer.T2_SHOOT_RPM, true = open loop at TRANSFER2_POWER, to see what RPM that power gives. */
    public static boolean T2_ALONE_OPEN_LOOP = false;
    /** The last autotune, for the laptop: 0 not run, 1 running, 2 done, 3 problem (nothing was written). */
    public static int AUTOTUNE_STATE = 0;
    /** Lag the last autotune measured, seconds. */
    public static double AUTOTUNE_TAU = 0;
    /** The RPM each autotune step settled at, in Transfer2Autotune.POWERS order. */
    public static double[] AUTOTUNE_STEP_RPM = new double[Transfer2Autotune.POWERS.length];

    /** A long loop must not move the target far in one step. */
    private static final double MAX_RAMP_DT = 0.1;

    // What the "t" row reports, set each loop.
    private final ElapsedTime streamClock = new ElapsedTime();
    private boolean streamRail = false;
    private boolean streamWheel = false;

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
        Transfer transfer = new Transfer(hardwareMap, voltage);
        // "t" rows for the laptop: t_s,wheel_target_rpm,wheel_rpm,t2_target_rpm,t2_rpm,t2_power,volts,rail,wheel_on
        link.addRowSource("t", new TuneLink.RowSource() {
            @Override
            public void appendRow(StringBuilder line) {
                line.append(String.format(java.util.Locale.US, "%.4f,%.1f,%.1f,%.1f,%.1f,%.4f,%.3f,%d,%d",
                        streamClock.seconds(), shooter.effectiveTargetRpm(), shooter.rpm(), transfer.target2(), transfer.rpm2(),
                        transfer.power2(), voltage.get(), streamRail ? 1 : 0, streamWheel ? 1 : 0));
            }
        });
        FlowerIntake flowerIntake = new FlowerIntake(hardwareMap);
        // Moves nothing in init: Mecanum only sets directions and float mode, the Pinpoint only reads.
        Mecanum drivetrain = new Mecanum(hardwareMap, Constants.drivetrainConfig);
        Turret turret = new Turret(hardwareMap);
        TestPose testPose = new TestPose(hardwareMap, gamepad1, gamepad2);
        ElapsedTime rampTimer = new ElapsedTime();
        REMOTE_WHEEL = false;
        REMOTE_RAIL = false;
        REMOTE_T2_ALONE = false;
        REMOTE_AUTOTUNE = false;
        AUTOTUNE_STATE = 0;
        boolean on = false;
        boolean railOn = false;
        Transfer2Autotune autotune = new Transfer2Autotune();
        ElapsedTime autotuneClock = new ElapsedTime();
        String autotuneResult = "";
        boolean fieldCentric = true;
        // The target given to Shooter. 0 while the wheel is off.
        double ramped = 0;

        try {
            // Init: nothing moves. Triangle picks auto-aim.
            while (!isStarted() && !isStopRequested()) {
                if (gamepad1.triangleWasPressed()) TRACK_GOAL = !TRACK_GOAL;
                screen.addLine(testPose.startOrDescription(Corner.NEAR_RIGHT, POSE_MAX_AGE_SEC));
                screen.addData("Auto-aim (Triangle)", TRACK_GOAL ? "ON: the turret tracks the cell"
                        : String.format("OFF: the turret locks at %.0f deg (TURRET_DEG)", TURRET_DEG));
                screen.addLine("After Start: RB wheel, LB feed (both toggles). Circle: field/robot-centric.");
                screen.update();
                sleep(20);
            }
            if (isStopRequested()) return;
            // "WasPressed" remembers presses made during init: Cross would turn the wheel on at start.
            gamepad1.resetEdgeDetection();
            testPose.startOr(Corner.NEAR_RIGHT, POSE_MAX_AGE_SEC);
            rampTimer.reset();
            while (opModeIsActive()) {
                bulkReads.clear();
                shooter.readSensors();
                turret.readSensors();
                Pose pose = testPose.update();
                boolean poseOk = !Double.isNaN(pose.x()) && !Double.isNaN(pose.y()) && !Double.isNaN(pose.heading());
                if (AUTO_CELL && poseOk) FAR_CELL = Field.cellForSide(pose.y(), FAR_CELL ? Cell.FAR : Cell.AUDIENCE) == Cell.FAR;
                Cell cellSide = FAR_CELL ? Cell.FAR : Cell.AUDIENCE;
                Pose cell = Field.cellTarget(TestPose.alliance(), cellSide);
                // The turret's aim: Main TeleOp's (shift across the opening), standing still.
                ShotSolution aim = poseOk ? solver.solveShot(pose, new Velocity(0, 0, 0), cell) : null;
                double distance = Double.NaN;
                if (poseOk) {
                    Pose aimPoint = ShotTables.shiftedAim(pose.x(), pose.y(), cell);
                    distance = Math.hypot(aimPoint.x() - pose.x(), aimPoint.y() - pose.y());
                }
                if (gamepad1.circleWasPressed()) fieldCentric = !fieldCentric;
                DrivePowers powers = DriveTest.stickPowers(gamepad1);
                // A NaN heading would make every power NaN, so field-centric waits for a real one.
                if (fieldCentric && poseOk) powers = Drive.driverToField(powers, pose.heading(), TestPose.alliance());
                drivetrain.drive(powers, true);

                if (gamepad1.rightBumperWasPressed()) on = !on;
                if (gamepad1.leftBumperWasPressed()) railOn = !railOn;
                // The laptop's switches only count while it is there.
                if (!link.isConnected() || link.secondsSinceLastLine() > REMOTE_TIMEOUT_SEC) {
                    REMOTE_WHEEL = false;
                    REMOTE_RAIL = false;
                    REMOTE_T2_ALONE = false;
                    REMOTE_AUTOTUNE = false;
                }
                boolean wheelOn = on || REMOTE_WHEEL;
                boolean rail = railOn || REMOTE_RAIL;
                boolean t2Alone = gamepad1.cross || REMOTE_T2_ALONE;
                streamRail = rail;
                streamWheel = wheelOn;
                if (gamepad1.optionsWasPressed() || REMOTE_AUTOTUNE) {
                    REMOTE_AUTOTUNE = false;
                    if (autotune.running()) autotune.cancel();
                    else if (!wheelOn && !rail) {
                        autotune.start(0);
                        autotuneClock.reset();
                        autotuneResult = "";
                        AUTOTUNE_STATE = 1;
                    }
                }
                // Starting a shot or the rail ends the autotune: it needs no balls and a stopped wheel.
                if (autotune.running() && (wheelOn || rail)) {
                    autotune.cancel();
                    AUTOTUNE_STATE = 0;
                }
                if (gamepad1.dpadUpWasPressed()) TARGET_RPM += RPM_STEP_BIG;
                if (gamepad1.dpadDownWasPressed()) TARGET_RPM -= RPM_STEP_BIG;
                if (gamepad1.dpadRightWasPressed()) TARGET_RPM += RPM_STEP_SMALL;
                if (gamepad1.dpadLeftWasPressed()) TARGET_RPM -= RPM_STEP_SMALL;
                if (gamepad1.squareWasPressed() && poseOk) TARGET_RPM = ShotTables.shotRpm(distance);
                if (TARGET_RPM < 0 || Double.isNaN(TARGET_RPM)) TARGET_RPM = 0;

                double dt = Math.min(rampTimer.seconds(), MAX_RAMP_DT);
                rampTimer.reset();
                ramped = wheelOn ? nextTarget(ramped, TARGET_RPM, shooter.rpm(), dt) : 0;
                boolean upToTarget = wheelOn && ramped >= TARGET_RPM;
                // Open loop at low power. Only with the wheel off, so it can't fight the closed loop.
                if (!wheelOn && gamepad1.triangle) {
                    shooter.setTestPower(MOTOR_TEST_POWER);
                } else {
                    shooter.setTargetRpm(ramped);
                }

                // Nothing feeds into a stopped wheel.
                boolean fire = wheelOn && rail;
                shooter.setFeeding(fire);
                if (autotune.running()) {
                    intake.stop();
                    double p = autotune.update(autotuneClock.seconds(), transfer.rpm2(), voltage.get());
                    if (autotune.done()) {
                        for (int i = 0; i < Transfer2Autotune.POWERS.length; i++) AUTOTUNE_STEP_RPM[i] = autotune.stepRpm(i);
                        AUTOTUNE_TAU = autotune.tau;
                        AUTOTUNE_STATE = autotune.problem != null ? 3 : 2;
                        if (autotune.problem != null) {
                            autotuneResult = "!! " + autotune.problem;
                        } else {
                            autotuneResult = String.format("kF %.4f  kV %.6f  kP %.6f (lag %.2f s). Steps: %s", autotune.kf, autotune.kv,
                                    autotune.kp, autotune.tau, autotune.steps());
                            if (TRANSFER2_AUTOTUNE_APPLY) {
                                Transfer.T2_KF = autotune.kf;
                                Transfer.T2_KV = autotune.kv;
                                Transfer.T2_KP = autotune.kp;
                                autotuneResult += " -> written to Transfer.T2_KF/KV/KP (copy into Transfer.java)";
                            }
                        }
                    }
                    transfer.setTestPowers(0, p);
                } else if (rail) {
                    intake.feed(INTAKE_POWER);
                    // transfer2 only pushes into a spinning wheel; otherwise it holds balls back.
                    if (!wheelOn) transfer.setTestPowers(TRANSFER_POWER, Transfer.TRANSFER2_IDLE_POWER);
                    else if (Transfer.T2_CLOSED_LOOP) transfer.feed(TRANSFER_POWER);
                    else transfer.setTestPowers(TRANSFER_POWER, TRANSFER2_POWER);
                } else if (t2Alone) {
                    // transfer2 alone, for tuning its gains (or open loop, to see what RPM TRANSFER2_POWER gives).
                    intake.stop();
                    if (T2_ALONE_OPEN_LOOP) transfer.setTestPowers(0, TRANSFER2_POWER);
                    else transfer.setTestRpm(0);
                } else {
                    intake.stop();
                    if (wheelOn) transfer.stop();
                    else transfer.off();
                }

                flowerIntake.setDown(false);
                flowerIntake.update();
                shooter.update();
                // No pose, nothing to aim at: the target stays, so it holds its last angle.
                if (!TRACK_GOAL) turret.setTargetDeg(TURRET_DEG);
                else if (aim != null) turret.setTargetDeg(aim.turretDeg);
                turret.update();

                String tableProblem = ShotTables.orderProblem();
                if (tableProblem != null) screen.addLine("!! " + tableProblem + " (fix in Panels, ShotTables)");
                screen.addData("Wheel (RB)", !wheelOn ? "off" : upToTarget
                        ? (shooter.atSpeed() ? "at speed" : "at target, settling")
                        : String.format("SLOW START, target now %.0f of %.0f", ramped, TARGET_RPM));
                screen.addData("Rail (LB)", fire ? "FEEDING" : rail ? "on, loading (wheel off)" : "off");
                if (autotune.running()) {
                    screen.addData("Transfer2 autotune", "step %d of %d, %.1f s (Options cancels)", autotune.stepNumber(),
                            Transfer2Autotune.POWERS.length, autotuneClock.seconds());
                } else {
                    screen.addData("Transfer2 autotune (Options, wheel + rail off, no balls)", autotuneResult.isEmpty() ? "not run" : autotuneResult);
                }
                screen.addData("Powers (Panels)", "intake %.2f, transfer %.2f, transfer2 %.2f", INTAKE_POWER, TRANSFER_POWER, TRANSFER2_POWER);
                if (fire && !(upToTarget && shooter.atSpeed())) screen.addLine("Wheel not at TARGET_RPM yet: these balls don't count.");
                if (fire && !turret.onTarget()) screen.addLine("Turret not there yet: these balls may miss.");
                screen.addData("Target RPM (Panels TARGET_RPM, D-pad, Square = table)", "%.0f", TARGET_RPM);
                screen.addData("Motor check (hold Triangle, wheel off)", "%.2f power", MOTOR_TEST_POWER);
                screen.addData("Turret", "%s (%s)", TRACK_GOAL ? (aim != null ? "tracking the goal" : "holding, no pose")
                        : String.format("locked at %.0f deg", TURRET_DEG),
                        turret.onTarget() ? "on target" : turret.canReach() ? "turning" : "past the limits");
                testPose.addTelemetry(screen);
                if (poseOk) {
                    screen.addData("Pose", "x %.1f  y %.1f  heading %.0f deg",
                            pose.x(), pose.y(), Math.toDegrees(pose.heading()));
                    screen.addData("Distance to " + cellSide + " cell",
                            "%.1f in., %.0f deg off the front. SHOT_RPM there: %.0f (in range %.0f to %.0f in.)",
                            distance, ShotTables.angleOffFront(pose.x(), pose.y(), cell),
                            ShotTables.shotRpm(distance), ShotTables.SHOT_MIN_DISTANCE, ShotTables.SHOT_MAX_DISTANCE);
                    screen.addData("LUT row", "{%.1f, %.0f},  // x %.1f y %.1f h %.0f, %s cell, wheel %.0f rpm",
                            distance, TARGET_RPM, pose.x(), pose.y(), Math.toDegrees(pose.heading()),
                            cellSide, shooter.rpm());
                } else {
                    screen.addLine("!! Pose is NaN: the Pinpoint is not reading. Check its cable and pods.");
                }
                drawField(poseOk ? pose : null, cell,
                        poseOk ? pose.heading() + Math.toRadians(turret.angleDeg()) : null);
                screen.addData("Tune link", link.status());
                shooter.addTelemetry(screen);
                intake.addTelemetry(screen);
                transfer.addTelemetry(screen);
                flowerIntake.addTelemetry(screen);
                turret.addTelemetry(screen);
                screen.addData("Battery", "%.2f V", voltage.get());
                screen.addData("Drive (Circle)", !fieldCentric ? "robot-centric"
                        : poseOk ? "field-centric" : "field-centric, no heading: robot-centric for now");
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
