package org.firstinspires.ftc.teamcode.opmodes.test;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.AtomicPath;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.curves.Line;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.agateflow.Geofence;
import org.firstinspires.ftc.teamcode.agateflow.QuickPath;
import org.firstinspires.ftc.teamcode.agateflow.Zone;
import org.firstinspires.ftc.teamcode.driver.AllianceSelector;
import org.firstinspires.ftc.teamcode.driver.Feedback;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Cell;
import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.opmodes.teleop.MainTeleOp;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.RobotState;
import org.firstinspires.ftc.teamcode.robot.commands.RobotCommands;
import org.firstinspires.ftc.teamcode.robot.shot.MoveShotLog;
import org.firstinspires.ftc.teamcode.robot.shot.ShotTables;
import org.firstinspires.ftc.teamcode.robot.subsystems.Drive;
import org.firstinspires.ftc.teamcode.robot.subsystems.ShooterLog;
import org.firstinspires.ftc.teamcode.util.Angles;
import org.firstinspires.ftc.teamcode.util.DriveCurve;
import org.firstinspires.ftc.teamcode.zenith.TeamZenithRobot;

import java.util.List;
import java.util.Locale;

/**
 * The laptop drives the robot through tuning drills over the tune link (tools/remote_tune.py),
 * so shooting-on-the-move and drive data is collected without a driver doing every run
 * (TUNING_GUIDE step 11, "driven from the laptop"). The robot is Move Shot Tune's: the real
 * Robot, Main TeleOp's driver 1 and driver 2 code, the same start pose, driver 2's relocalize
 * buttons and volley marks, and both logs saved at Stop with the tag "remote".
 *
 * Laptop commands ("cmd ..." on the tune link, read by RemoteCommand, answered ok or err with
 * the reason): drive x y headingDeg [speed], turn headingDeg, spin power seconds, hold, stop,
 * intake on|off, flower up|down, fire on|off, status. Poses are field inches in the robot's real field frame
 * (what the pose shows), never flipped for the alliance. A drive is a straight Pedro line, or
 * when that is blocked a QuickPath curve, with Foresight's maxPathSpeed at the speed asked for
 * and a time limit; it ends holding its end pose (RobotCommands.follow holds if it is cut short).
 *
 * The wheel, the shot and auto's commands (see RemoteCommand for the exact words):
 * - rail intake|transfer|transfer2 p, rail rpm r, rail off|release: the laptop sets the rail's powers through
 *   Robot's seam (Robot.railOverride), for tuning transfer2 and the feed powers with the whole robot built.
 *   Clipped to MAX_RAIL_POWER / MAX_RAIL_RPM; nothing fires while the laptop has the rail. transfer2 jammed
 *   (over 0.5 power, under RAIL_STALL_RPM for RAIL_STALL_SEC) zeroes the rail and refuses more until
 *   "rail release". Released by stop, the kill, silence and a lost link like the wheel. Streams "t" rows.
 * - wheel power|target|off|release|phase: the laptop runs the flywheel through Robot's seam
 *   (Robot.wheelOverride), so tools/remote_tune.py tunes the shooter with the whole robot built,
 *   the way Shooter Tune's "cmd power/target/off/phase" do. Values clip to MAX_WHEEL_POWER and
 *   MAX_WHEEL_RPM; replies match Shooter Tune's. Nothing fires while the laptop has the wheel, and
 *   open loop gets Shooter Tune's encoder check (Robot.WHEEL_CHECK_*): it turns the wheel off and
 *   "wheel power" and "wheel target" are refused until "wheel release". "release" hands it back.
 * - trim rpm|turret|reset sets the trims to exact values (driver 2's sticks still add to them);
 *   mark n marks the last volley like driver 2's buttons; zonefire, upcell, unjam (OR-ed in after
 *   the buttons, like fire), wheeloff and aimfrom set Robot's own fields; relocalize CORNER is
 *   driver 2's relocalize (refused while anyone is moving the robot; it resets the trims).
 * - run name [key=value] [timeout=s] schedules one of auto's named commands, built by
 *   RobotCommands as TeamZenithRobot builds it ("settle" uses TeamZenithRobot.isSettled at the end
 *   of the laptop's last drive, turn or backUp), raced with a time limit (RemoteCommand's
 *   DEFAULT_TASK_SEC, at most MAX_TASK_SEC). One task at a time; "cancel" ends it, and status shows
 *   task= and last_task=name:done|timeout|cancelled. backUp is checked against the geofence at its
 *   end pose and counts as the laptop moving the robot. Running a whole auto file is not here:
 *   Zenith's routine is built by its OpMode class (AutoFromFile), not from a Robot.
 *
 * spin turns on the spot through the sticks' own path (Drive.drive with no translation, the call
 * Main TeleOp's sticks make), so the move shot log's turn_power column is filled the way a
 * driver's turn fills it, and sotm_tune.py's A4 can fit TurnPredictor. "turn" is a Pedro hold and
 * leaves turn_power NaN. The stick sent is DriveCurve.stickFor(power), so after the stick curve
 * the logged turn_power is the power asked for. A spin is SPIN_LEAD_SEC at turn 0 (the log starts
 * from rest), the power for its seconds (at most MAX_SPIN_SEC), SPIN_COAST_SEC at turn 0 (the
 * slow-down, with the sticks' own let-go hold), then the usual hold. The geofence checks a whole
 * turn on the spot first (Geofence.checkSpin); every rule below stops it like a drive or turn.
 *
 * Safety. A person is always at the Driver Station and at the field, and stops the OpMode if
 * something goes wrong:
 * - Dead man and fire arm are both OFF by default (REQUIRE_DEAD_MAN, REQUIRE_FIRE_ARM, Dec 10
 *   2026: the team asked for a session without holding buttons). With REQUIRE_DEAD_MAN on, drive,
 *   turn, intake on, flower and fire on are refused unless driver 1 holds RT, and letting go
 *   cancels a drive or turn and holds. With REQUIRE_FIRE_ARM on, "fire on" is refused until
 *   driver 1's Square arms it (off at Start). Robot.canFire() gates every shot either way.
 * - Driver 1's sticks past OVERRIDE_DEADBAND cancel the laptop's drive at once and give driver 1
 *   Main TeleOp's driving until the sticks have been let go for DRIVER_RELEASE_SEC; then the
 *   robot holds and the laptop may drive again. Driver 1's RB, LT, LB and Triangle work as always.
 * - Circle (driver 1) is the kill: everything cancelled, drive power 0, fire off, intake off,
 *   and the laptop's commands refused until Circle again. Driver 1 can still drive.
 * - Geofence (agateflow/Geofence): a target is refused unless the whole robot outline there is
 *   FENCE_MARGIN_IN inside the walls and that far from every FieldZones zone, and the way there
 *   keeps the same room. Refused too while the pose is NaN or not trusted (driver 2 relocalizes).
 * - Speed: at most MAX_REMOTE_SPEED. Nothing from the laptop for REMOTE_TIMEOUT_SEC (the tool
 *   pings) or a lost connection: the drive is cancelled and the robot holds, fire and intake off.
 * - "status", "stop", "fire off", "intake off", "wheel off", "wheel release", "cancel",
 *   "zonefire off" and "unjam off" are always accepted, even before Start or killed: they only
 *   make it safer, or report. "hold" works whenever the robot may be moved. Settings that move
 *   nothing by themselves (trim, mark, upcell, wheeloff, aimfrom, relocalize, wheel phase) need
 *   Start and no kill; everything that moves something needs the dead man too, and what moves
 *   the drive (and intake, flower, fire, as before) is refused while driver 1 drives.
 * - stop, the kill and a silent or lost link also cancel any task, turn unjam off, hand the wheel
 *   back to Robot (it never sits at a laptop power with no laptop) and turn zone fire off (after
 *   silence, only if the laptop turned it on, so driver 1's Triangle isn't undone).
 * These limits are not on the tune link's list (TuneLink.standardClasses), so the laptop can't
 * change them; only Panels can.
 */
@Configurable
@TeleOp(name = "Remote Tune", group = "Test")
public class RemoteTune extends LinearOpMode {
    // TODO(11): Full speed by the team's choice (Dec 10 2026). Lower it if a lag drill overshoots its stop toward a wall.
    /** The fastest drive the laptop may ask for, as Foresight's maxPathSpeed (fraction of top speed). */
    public static double MAX_REMOTE_SPEED = 1.0;
    /** On: the laptop may only move the robot while driver 1 holds RT. Off: no button needed. */
    public static boolean REQUIRE_DEAD_MAN = false;
    /** On: remote fire needs driver 1's Square first. Off: "fire on" works at once. */
    public static boolean REQUIRE_FIRE_ARM = false;
    /** The robot's whole outline keeps this far from the walls and every field zone, inches. Never under FENCE_FLOOR_IN. */
    public static double FENCE_MARGIN_IN = 6;
    /** Nothing from the laptop this long (it pings every 0.5 s): cancel and hold. */
    public static double REMOTE_TIMEOUT_SEC = 1.0;
    /** Driver 1's sticks past this take over from the laptop. */
    public static double OVERRIDE_DEADBAND = 0.15;
    /** Driver 1 keeps the drive until the sticks have been let go this long, seconds. */
    public static double DRIVER_RELEASE_SEC = 1.0;
    // TODO(11): Watch the first drives: raise it if a normal drive times out before it arrives, lower it if a stuck robot pushes too long.
    /** A drive's time limit: its length at this speed (in/s) times the speed fraction asked for, plus TIMEOUT_EXTRA_SEC. */
    public static double TIMEOUT_SPEED_IN_PER_SEC = 40;
    public static double TIMEOUT_EXTRA_SEC = 1.5;
    /** A turn on the spot gives up after this long and holds where it is. */
    public static double TURN_TIMEOUT_SEC = 3;
    /** A turn is done within this many degrees, turning slower than TURN_DONE_DEG_PER_SEC. */
    public static double TURN_DONE_DEG = 2;
    public static double TURN_DONE_DEG_PER_SEC = 10;
    /** A drive finishes its turn by this fraction of the way. */
    public static double TURN_FINISH = 0.8;
    /** The longest spin the laptop may ask for, seconds (a longer one is cut to this). */
    public static double MAX_SPIN_SEC = 3.0;
    /** A spin first sends turn 0 through the sticks' path this long, so its log rows start from rest. */
    public static double SPIN_LEAD_SEC = 0.25;
    /** After the spin's power, turn 0 through the sticks' path this long (the slow-down is logged), then hold. */
    public static double SPIN_COAST_SEC = 1.0;
    /** "wheel power": the most open-loop power the laptop may ask for (Shooter Tune's MAX_REMOTE_POWER). */
    public static double MAX_WHEEL_POWER = 1.0;
    /** "wheel target": the highest RPM the laptop may ask for (Shooter Tune's MAX_REMOTE_RPM). */
    public static double MAX_WHEEL_RPM = 4500;
    /** "rail": the most power, either way, the laptop may ask for on the intake, transfer or transfer2. */
    public static double MAX_RAIL_POWER = 1.0;
    /** "rail rpm": the highest transfer2 closed-loop RPM the laptop may ask for (a loaded one tops out near 3000). */
    public static double MAX_RAIL_RPM = 3000;

    /** FENCE_MARGIN_IN is never used below this, inches. */
    private static final double FENCE_FLOOR_IN = 2;
    /** Shorter drives are a hold at the target instead (Pedro refuses a line of zero length). */
    private static final double MIN_DRIVE_IN = 1;
    private static final String MARK_MAP = "D2 marks the last volley: Square scored | RT ahead | LT behind | "
            + "L-stick short | R-stick long | Options scrap";

    /** What the laptop has the drive doing. */
    enum Motion { NONE, PATH, TURN, SPIN, HOLD, TASK }

    private Robot robot;
    private RobotCommands commands;
    private TuneLink link;
    private Motion motion = Motion.NONE;
    private Command pathCommand = null;
    private Pose target = null;
    private final ElapsedTime turnTimer = new ElapsedTime();
    private final ElapsedTime spinTimer = new ElapsedTime();
    private double spinPower = 0;
    private double spinSeconds = 0;
    private final ElapsedTime sticksIdle = new ElapsedTime();
    // Read on this OpMode's thread each loop, before the laptop's commands are handled.
    private boolean deadMan = false;
    private boolean fireArmed = false;
    private boolean remoteFire = false;
    private boolean killed = false;
    private boolean driverDriving = false;
    private Feedback feedback;
    /** "unjam on": OR-ed into Robot.unjamHeld after the buttons, like remoteFire. */
    private boolean remoteUnjam = false;
    /** The laptop turned zone fire on (so silence turns it off; driver 1's Triangle is left alone). */
    private boolean remoteZoneFire = false;
    /** "run": the task running (raced with its time limit), its name, whether it drives (backUp). */
    private Command task = null;
    private String taskName = null;
    private boolean taskDrives = false;
    private boolean taskTimedOut = false;
    /** How the last task ended: "name:done", "name:timeout", "name:cancelled", or "none". */
    private String lastTask = "none";
    /**
     * Why the encoder check turned the laptop's wheel off (Robot.wheelOverrideProblem), or null.
     * While set, "wheel power" and "wheel target" are refused, so a tune can't keep restarting a
     * wheel with a dead encoder; "wheel release", stop, the kill and silence clear it.
     */
    private String wheelProblem = null;
    /** Why the stall guard cut the laptop's rail (Robot.railOverrideProblem), or null. While set, rail commands are refused until "rail release". */
    private String railProblem = null;
    /** Where the laptop's last drive, turn or backUp ends: what "run settle" waits to reach. */
    private Pose lastDriveEnd = null;
    private double lastLoopMs = 0;
    private String note = "waiting for the laptop (python tools/remote_tune.py status)";

    @Override
    public void runOpMode() {
        Telemetry screen = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);
        Scheduler.reset();
        robot = new Robot(hardwareMap);
        robot.shooterLogTag = "remote";
        // Nothing runs until the laptop asks for it (with the dead man held, when it is required).
        robot.intakePaused = true;
        commands = new RobotCommands(robot);
        link = new TuneLink("remote-tune").start();
        link.setRowSource(new TuneLink.RowSource() {
            @Override
            public void appendRow(StringBuilder line) {
                robot.shooter.appendStreamRow(line);
            }
        });
        link.addRowSource("m", new TuneLink.RowSource() {
            @Override
            public void appendRow(StringBuilder line) {
                robot.appendMoveShotRow(line);
            }
        });
        // "t" rows for tools/transfer2_tune.py: t_s,wheel_target_rpm,wheel_rpm,t2_target_rpm,t2_rpm,t2_power,volts,rail,wheel_on
        // (rail: 1 while a burst feeds or the laptop has the rail; transfer2's power is signed, toward the shooter positive).
        final ElapsedTime streamClock = new ElapsedTime();
        link.addRowSource("t", new TuneLink.RowSource() {
            @Override
            public void appendRow(StringBuilder line) {
                line.append(String.format(Locale.US, "%.4f,%.1f,%.1f,%.1f,%.1f,%.4f,%.3f,%d,%d",
                        streamClock.seconds(), robot.shooter.effectiveTargetRpm(), robot.shooter.rpm(), robot.transfer.target2(),
                        robot.transfer.rpm2(), robot.transfer.power2(), robot.voltage.get(),
                        robot.isFeeding() || robot.railOverride == Robot.RailOverride.ON ? 1 : 0,
                        robot.shooter.effectiveTargetRpm() > 0 ? 1 : 0));
            }
        });
        link.setCommandListener(new TuneLink.CommandListener() {
            @Override
            public String onCommand(String name, String[] args) {
                return remoteCommand(name, args);
            }
        });
        feedback = new Feedback(gamepad1, gamepad2);
        AllianceSelector allianceSelector = new AllianceSelector(gamepad1, gamepad2);
        Pose savedPose = RobotState.recentPose();
        Alliance savedAlliance = RobotState.alliance;

        try {
            while (opModeInInit()) {
                allianceSelector.update(screen);
                if (RobotState.alliance != savedAlliance) savedPose = null;
                screen.addData("Start pose", savedPose == null
                        ? "unknown: relocalize in a corner (driver 2) before the laptop can drive"
                        : "from the last OpMode " + savedPose);
                screen.addLine("Clear the field and stand outside it. The laptop drives after Start. "
                        + "Stop the OpMode to stop it; driver 1's sticks take over, Circle kills.");
                if (!Robot.LOG_MOVE_SHOTS) screen.addLine("!! Robot.LOG_MOVE_SHOTS is off (Panels, Robot): no m rows, nothing recorded.");
                screen.addData("Tune link", link.status());
                screen.update();
                link.update();
            }
            gamepad1.resetEdgeDetection();
            gamepad2.resetEdgeDetection();
            MainTeleOp.startPose(robot, savedPose);

            ElapsedTime loopTimer = new ElapsedTime();
            ElapsedTime sinceTelemetry = new ElapsedTime();
            while (opModeIsActive()) {
                double loopMs = loopTimer.milliseconds();
                loopTimer.reset();
                lastLoopMs = loopMs;

                safetyChecks();
                MainTeleOp.applyTurretArc(robot);
                if (driverDriving) MainTeleOp.driverOne(robot, gamepad1);
                else MainTeleOp.driverOneButtons(robot, gamepad1);
                spinStep();
                // Like a macro: OR-ed in after the buttons, and only while armed and held.
                robot.shootHeld |= remoteFire && fireArmed && deadMan && !killed;
                robot.unjamHeld |= remoteUnjam && deadMan && !killed;
                MainTeleOp.driverTwo(robot, feedback, gamepad2, Math.min(loopMs / 1000, MainTeleOp.MAX_TRIM_LOOP_SEC));
                int mark = MoveShotTune.readMark(gamepad2);
                if (mark != MoveShotLog.MARK_NONE) {
                    robot.markShot(mark);
                    gamepad2.rumbleBlips(1);
                }
                Scheduler.execute();
                robot.update();
                feedback.update(robot.storage, robot.warnings());
                if (robot.wheelOverrideProblem != null) {
                    wheelProblem = robot.wheelOverrideProblem;
                    note = "err " + wheelProblem;
                    robot.wheelOverrideProblem = null;
                }
                if (robot.railOverrideProblem != null) {
                    railProblem = robot.railOverrideProblem;
                    note = "err " + railProblem;
                    robot.railOverrideProblem = null;
                }

                if (sinceTelemetry.milliseconds() >= MainTeleOp.TELEMETRY_INTERVAL_MS) {
                    sinceTelemetry.reset();
                    showTelemetry(screen, loopMs);
                }
                // The laptop's commands run here, on this thread, and act from the next loop.
                link.update();
            }
        } finally {
            Scheduler.reset();
            link.close();
        }
        feedback.stop();
        robot.stop();
        screen.addData("Move shot log", robot.moveShotLogStatus);
        screen.addData("Shooter log", robot.shooterLogStatus);
        screen.update();
    }

    /** Every loop, before anything is driven: the kill, the arms, the driver's sticks, the dead man, the link. */
    private void safetyChecks() {
        deadMan = !REQUIRE_DEAD_MAN || gamepad1.right_trigger > MainTeleOp.TRIGGER_THRESHOLD;
        if (!REQUIRE_FIRE_ARM) fireArmed = true;
        if (gamepad1.circleWasPressed()) {
            killed = !killed;
            if (killed) stopEverything("KILLED (driver 1 Circle): laptop refused until Circle again");
            else note = "kill released (Circle): the laptop may send commands again";
        }
        if (REQUIRE_FIRE_ARM && gamepad1.squareWasPressed()) {
            fireArmed = !fireArmed;
            if (!fireArmed) remoteFire = false;
            note = fireArmed ? "remote fire ARMED (Square)" : "remote fire off (Square)";
        }

        if (RemoteCommand.sticksMoved(gamepad1.left_stick_x, gamepad1.left_stick_y, gamepad1.right_stick_x, OVERRIDE_DEADBAND)) {
            if (!driverDriving) {
                cancelMotion();
                motion = Motion.NONE;
                driverDriving = true;
                note = "driver 1 took over (sticks)";
            }
            sticksIdle.reset();
        } else if (driverDriving && sticksIdle.seconds() >= DRIVER_RELEASE_SEC) {
            driverDriving = false;
            holdHere();
            note = "driver 1 let go: holding, the laptop may drive again";
        }

        boolean moving = isMoving();
        if (!deadMan && task != null) cancelTask();
        if (moving && !deadMan) cancelAndHold("dead man (RT) let go: holding");
        if (moving && isBad(robot.drive.pose())) {
            zeroDrive();
            note = "pose is NaN: drive stopped";
        }
        boolean silent = !link.isConnected() || link.secondsSinceLastLine() > REMOTE_TIMEOUT_SEC;
        if (silent && (isMoving() || remoteFire || !robot.intakePaused || task != null
                || robot.wheelOverride != Robot.WheelOverride.NONE || robot.railOverride != Robot.RailOverride.NONE
                || remoteUnjam || remoteZoneFire)) {
            cancelTask();
            cancelAndHold("");
            remoteFire = false;
            robot.intakePaused = true;
            releaseLaptopSwitches(false);
            note = link.isConnected()
                    ? String.format(Locale.US, "nothing from the laptop for %.1f s: holding, fire, intake, unjam and task off, wheel and rail back to the robot", REMOTE_TIMEOUT_SEC)
                    : "laptop disconnected: holding, fire, intake, unjam and task off, wheel and rail back to the robot";
        }

        // Has the laptop's task ended (finished, or its time limit)?
        if (task != null && !Scheduler.isScheduled(task)) {
            lastTask = taskName + (taskTimedOut ? ":timeout" : ":done");
            boolean drove = taskDrives;
            task = null;
            taskName = null;
            taskDrives = false;
            if (drove && motion == Motion.TASK) holdHere();
            note = "task " + lastTask;
        }

        // Has the laptop's drive or turn finished?
        Pose pose = robot.drive.pose();
        if (motion == Motion.PATH && (pathCommand == null || !Scheduler.isScheduled(pathCommand))) {
            pathCommand = null;
            motion = Motion.HOLD;
            boolean there = target != null && Math.hypot(pose.x() - target.x(), pose.y() - target.y()) < 2;
            note = there ? "arrived, holding" : "drive ended short of the target (time limit): holding";
        } else if (motion == Motion.TURN && target != null) {
            double error = Math.toDegrees(Math.abs(Angles.wrapRadians(target.heading() - pose.heading())));
            double turnRate = Math.toDegrees(Math.abs(robot.drive.velocity().omega));
            if (error < TURN_DONE_DEG && turnRate < TURN_DONE_DEG_PER_SEC) {
                motion = Motion.HOLD;
                note = "turned, holding";
            } else if (turnTimer.seconds() > TURN_TIMEOUT_SEC) {
                holdHere();
                note = String.format(Locale.US, "turn gave up after %.1f s, %.0f deg off: holding", TURN_TIMEOUT_SEC, error);
            }
        }
    }

    /**
     * A laptop command (TuneLink "cmd"). Runs inside link.update(), on this OpMode's thread;
     * the robot acts on it from the next loop. Returns the reply line.
     */
    private String remoteCommand(String name, String[] args) {
        RemoteCommand c;
        try {
            c = RemoteCommand.parse(name, args, maxSpeed(), MAX_SPIN_SEC);
        } catch (IllegalArgumentException e) {
            return "err " + e.getMessage();
        }
        // Always allowed: they only make the robot safer, or just report.
        switch (c.kind) {
            case STATUS:
                return status();
            case STOP:
                stopEverything("laptop: stop (drive power 0, fire, intake, unjam, zone fire and task off, wheel back to the robot)");
                return "ok stop";
            case CANCEL:
                cancelTask();
                if (motion == Motion.TASK) holdHere();
                note = "laptop: cancel (last task " + lastTask + ")";
                return "ok cancel";
            default:
                break;
        }
        if (c.kind == RemoteCommand.Kind.FIRE && !c.on) {
            remoteFire = false;
            return "ok fire off";
        }
        if (c.kind == RemoteCommand.Kind.INTAKE && !c.on) {
            robot.intakePaused = true;
            return "ok intake off";
        }
        if (c.kind == RemoteCommand.Kind.ZONEFIRE && !c.on) {
            robot.zoneFire = false;
            remoteZoneFire = false;
            return "ok zonefire off";
        }
        if (c.kind == RemoteCommand.Kind.UNJAM && !c.on) {
            remoteUnjam = false;
            return "ok unjam off";
        }
        if (c.kind == RemoteCommand.Kind.WHEEL && c.word.equals("off")) {
            robot.wheelOverride = Robot.WheelOverride.TARGET;
            robot.wheelOverrideRpm = 0;
            note = "laptop: wheel off (coasting)";
            return "ok off";
        }
        if (c.kind == RemoteCommand.Kind.RAIL && c.word.equals("off")) {
            robot.railIntakePower = 0;
            robot.railTransferPower = 0;
            robot.railTransfer2Power = 0;
            robot.railTransfer2Rpm = Double.NaN;
            note = "laptop: rail off (still the laptop's)";
            return "ok rail off";
        }
        if (c.kind == RemoteCommand.Kind.RAIL && c.word.equals("release")) {
            releaseRail();
            note = "laptop: rail back to the robot's own logic";
            return "ok rail release";
        }
        if (c.kind == RemoteCommand.Kind.WHEEL && c.word.equals("release")) {
            releaseWheel();
            note = "laptop: wheel back to the robot's own logic";
            return "ok release";
        }
        if (!isStarted()) return "err press Start on the Driver Station first";
        if (killed) return "err killed: driver 1 pressed Circle (Circle again to release)";

        // Settings that move nothing by themselves: no dead man needed.
        switch (c.kind) {
            case HOLD:
                if (driverDriving) return "err driver 1 is driving (sticks)";
                cancelMotion();
                if (isBad(robot.drive.pose())) return "err pose is NaN: cannot hold";
                holdHere();
                note = "laptop: hold";
                return "ok hold";
            case TRIM:
                return trim(c);
            case MARK:
                robot.markShot((int) c.value);
                note = "laptop: mark " + MoveShotLog.MARK_NAMES[(int) c.value];
                return "ok mark " + (int) c.value;
            case UPCELL:
                robot.upCell = c.cell;
                note = "laptop: up cell " + c.word;
                return "ok upcell " + c.word;
            case WHEELOFF:
                robot.wheelOff = c.on;
                note = "laptop: Robot.wheelOff " + (c.on ? "on" : "off");
                return "ok wheeloff " + (c.on ? "on" : "off");
            case AIMFROM:
                if ("off".equals(c.word)) {
                    robot.aimFrom = null;
                    note = "laptop: aimFrom off";
                    return "ok aimfrom off";
                }
                robot.aimFrom = new Pose(c.x, c.y, c.headingRad);
                note = String.format(Locale.US, "laptop: aimFrom (%.1f, %.1f, %.0f deg): nothing fires while it is set",
                        c.x, c.y, Math.toDegrees(c.headingRad));
                return String.format(Locale.US, "ok aimfrom %.2f %.2f %.1f", c.x, c.y, Math.toDegrees(c.headingRad));
            case RELOCALIZE:
                if (driverDriving) return "err driver 1 is driving (sticks)";
                if (isMoving()) return "err the laptop is moving the robot (" + motion + "): stop or hold first";
                if (!robot.relocalize(c.corner)) return "err no alliance";
                feedback.relocalized();
                lastDriveEnd = null;
                note = "laptop: relocalized to " + c.corner + " (trims reset)";
                return "ok relocalize " + c.corner;
            case WHEEL:
                if (c.word.equals("phase")) {
                    robot.shooter.setLogPhase((int) c.value);
                    return "ok phase " + (int) c.value;
                }
                break;
            default:
                break;
        }

        // Everything else moves something: driver 1 must hold the dead man (when it is required).
        if (!deadMan) return "err not armed: driver 1 must hold RT (dead man)";
        switch (c.kind) {
            case WHEEL: {
                if (wheelProblem != null) return "err " + wheelProblem + " (wheel release clears it)";
                boolean power = c.word.equals("power");
                double clipped = RemoteCommand.clip(c.value, power ? MAX_WHEEL_POWER : MAX_WHEEL_RPM);
                robot.wheelOverrideProblem = null;
                if (power) {
                    robot.wheelOverride = Robot.WheelOverride.POWER;
                    robot.wheelOverridePower = clipped;
                    note = String.format(Locale.US, "laptop: wheel open loop at power %.2f (nothing fires)", clipped);
                } else {
                    robot.wheelOverride = Robot.WheelOverride.TARGET;
                    robot.wheelOverrideRpm = clipped;
                    note = String.format(Locale.US, "laptop: wheel closed loop at %.0f RPM (nothing fires)", clipped);
                }
                return RemoteCommand.clipReply(c.word, c.value, clipped);
            }
            case RAIL: {
                if (railProblem != null) return "err " + railProblem;
                boolean rpm = c.word.equals("rpm");
                double limit = rpm ? MAX_RAIL_RPM : MAX_RAIL_POWER;
                double clipped = rpm ? RemoteCommand.clip(c.value, limit) : Math.max(-limit, Math.min(limit, c.value));
                robot.railOverrideProblem = null;
                robot.railOverride = Robot.RailOverride.ON;
                switch (c.word) {
                    case "intake":
                        robot.railIntakePower = clipped;
                        break;
                    case "transfer":
                        robot.railTransferPower = clipped;
                        break;
                    case "transfer2":
                        robot.railTransfer2Power = clipped;
                        robot.railTransfer2Rpm = Double.NaN;
                        break;
                    default:
                        robot.railTransfer2Rpm = clipped;
                        break;
                }
                note = "laptop: rail " + railText() + " (nothing fires)";
                return RemoteCommand.clipReply(c.word, c.value, clipped);
            }
            case ZONEFIRE:
                robot.zoneFire = true;
                remoteZoneFire = true;
                note = "laptop: zone fire on";
                return "ok zonefire on";
            case UNJAM:
                remoteUnjam = true;
                note = "laptop: unjam on";
                return "ok unjam on";
            case RUN:
                return startTask(c);
            default:
                break;
        }

        // The old moving commands: not while driver 1 drives either.
        if (driverDriving) return "err driver 1 is driving (sticks): wait until they let go for " + DRIVER_RELEASE_SEC + " s";
        switch (c.kind) {
            case INTAKE:
                robot.intakePaused = false;
                note = "laptop: intake on";
                return "ok intake on";
            case FLOWER:
                robot.flowerIntake.setDown(c.on);
                note = "laptop: flower " + (c.on ? "down" : "up");
                return "ok flower " + (c.on ? "down" : "up");
            case FIRE:
                if (!fireArmed) return "err remote fire not armed: driver 1 presses Square";
                remoteFire = true;
                note = "laptop: fire on";
                return "ok fire on";
            case DRIVE:
            case TURN:
                return startMove(c);
            case SPIN:
                return startSpin(c);
            default:
                return "err unknown command " + name;
        }
    }

    /** trim rpm|turret|reset: sets the trim to exactly the value (driver 2's sticks still add to it). */
    private String trim(RemoteCommand c) {
        if (c.word.equals("reset")) {
            robot.shooter.resetTrim();
            robot.turret.resetTrim();
            note = "laptop: trims reset";
            return "ok trim reset";
        }
        if (c.word.equals("rpm")) robot.shooter.setTrim(c.value);
        else robot.turret.setTrim(c.value);
        note = "laptop: trim " + c.word + " " + ShooterLog.plain(c.value);
        return "ok trim " + c.word + " " + ShooterLog.plain(c.value);
    }

    /**
     * run: one of auto's named commands, built by RobotCommands the way TeamZenithRobot builds
     * it, raced with its time limit. One at a time. backUp drives, so it is checked against the
     * geofence first and counts as the laptop moving the robot.
     */
    private String startTask(RemoteCommand c) {
        if (task != null) return "err a task is running (" + taskName + "): cancel it first";
        Command body;
        boolean drives = c.word.equals("backUp");
        if (drives) {
            if (driverDriving) return "err driver 1 is driving (sticks): wait until they let go for " + DRIVER_RELEASE_SEC + " s";
            Pose from = robot.drive.pose();
            if (isBad(from)) return "err pose is NaN";
            if (!robot.canFire()) return "err pose not trusted: driver 2 relocalizes in a corner first";
            // RobotCommands.backUp's own end pose: straight back along the heading, flipped for blue.
            Alliance alliance = RobotState.alliance != null ? RobotState.alliance : RobotState.DEFAULT_ALLIANCE;
            double heading = alliance.fromRed(new Pose(0, 0, Math.toRadians(c.param("headingDeg")))).heading();
            double inches = c.param("inches");
            Pose to = new Pose(from.x() - inches * Math.cos(heading), from.y() - inches * Math.sin(heading), heading);
            String problem = Geofence.checkMove(from, to, 0.5, margin(), Geofence.zones());
            if (problem != null) return "err fence: " + problem;
            cancelMotion();
            lastDriveEnd = to;
            body = commands.backUp(inches, c.param("headingDeg"), c.param("timeoutMs"));
        } else {
            body = taskCommand(c);
        }
        final ElapsedTime taskTimer = new ElapsedTime();
        final double limitSec = c.seconds;
        taskTimedOut = false;
        task = body.raceWith(Commands.waitUntil(() -> {
            if (taskTimer.seconds() < limitSec) return false;
            taskTimedOut = true;
            return true;
        }));
        Scheduler.schedule(task);
        taskName = c.word;
        taskDrives = drives;
        if (drives) {
            motion = Motion.TASK;
            target = lastDriveEnd;
        }
        note = String.format(Locale.US, "laptop: run %s (time limit %.1f s)", c.word, c.seconds);
        return "ok run " + c.word;
    }

    /** The named commands that don't drive, from RobotCommands like TeamZenithRobot.registerCommands. */
    private Command taskCommand(RemoteCommand c) {
        switch (c.word) {
            case "shoot":
                return commands.shoot();
            case "shootAll":
                return commands.shootAll();
            case "shootAllWithRetry":
                return commands.shootAllWithRetry();
            case "shootPreload":
                return commands.shootPreload();
            case "shootContinuous":
                return commands.shootContinuous();
            case "flowerDown":
                return commands.flowerDown();
            case "flowerUp":
                return commands.flowerUp();
            case "waitUntilFull":
                return commands.waitUntilFull(c.param("timeoutMs"));
            case "unjam":
                return commands.unjam(c.param("ms"));
            case "settle":
                // TeamZenithRobot's own rule, at the end of the laptop's last drive, turn or backUp.
                return Commands.waitUntil(() -> TeamZenithRobot.isSettled(robot.drive.pose(), robot.drive.velocity(), lastDriveEnd))
                        .raceWith(Commands.waitMs(c.param("timeoutMs")));
            default:
                throw new IllegalStateException("no command for " + c.word);
        }
    }

    /** Cancels the laptop's task, if one runs. A cancelled backUp holds where it is (RobotCommands). */
    private void cancelTask() {
        if (task == null) return;
        if (Scheduler.isScheduled(task)) Scheduler.cancel(task);
        lastTask = taskName + ":cancelled";
        task = null;
        taskName = null;
        taskDrives = false;
    }

    /** The rail goes back to Robot's own logic. */
    private void releaseRail() {
        robot.railOverride = Robot.RailOverride.NONE;
        robot.railIntakePower = 0;
        robot.railTransferPower = 0;
        robot.railTransfer2Power = 0;
        robot.railTransfer2Rpm = Double.NaN;
        railProblem = null;
    }

    /** status's rail: ROBOT (Robot's own logic) or the laptop's powers. */
    private String railText() {
        if (robot.railOverride == Robot.RailOverride.NONE) return "ROBOT";
        return String.format(Locale.US, "intake %.2f, transfer %.2f, transfer2 %s", robot.railIntakePower, robot.railTransferPower,
                Double.isNaN(robot.railTransfer2Rpm) ? String.format(Locale.US, "%.2f", robot.railTransfer2Power)
                        : String.format(Locale.US, "%.0f RPM", robot.railTransfer2Rpm));
    }

    /** The wheel goes back to Robot's own logic, and the log's phase column to 0. */
    private void releaseWheel() {
        robot.wheelOverride = Robot.WheelOverride.NONE;
        wheelProblem = null;
        robot.shooter.setLogPhase(0);
    }

    /**
     * stop, the kill and a silent link: the wheel back to the robot, unjam off, and zone fire off
     * (always for stop and the kill; after silence only if the laptop turned it on).
     */
    private void releaseLaptopSwitches(boolean zoneFireToo) {
        releaseWheel();
        releaseRail();
        remoteUnjam = false;
        if (zoneFireToo || remoteZoneFire) robot.zoneFire = false;
        remoteZoneFire = false;
    }

    /** drive or turn: checks the pose and the geofence, then starts it. */
    private String startMove(RemoteCommand c) {
        Pose from = robot.drive.pose();
        if (isBad(from)) return "err pose is NaN";
        if (!robot.canFire()) return "err pose not trusted: driver 2 relocalizes in a corner first";
        double margin = margin();
        List<Zone> zones = Geofence.zones();

        if (c.kind == RemoteCommand.Kind.TURN) {
            Pose to = new Pose(from.x(), from.y(), c.headingRad);
            String problem = Geofence.checkMove(from, to, 1, margin, zones);
            if (problem != null) return "err fence: " + problem;
            return startTurn(to, "turn");
        }

        Pose to = new Pose(c.x, c.y, c.headingRad);
        double length = Math.hypot(to.x() - from.x(), to.y() - from.y());
        if (length < MIN_DRIVE_IN) {
            String problem = Geofence.checkMove(from, to, 1, margin, zones);
            if (problem != null) return "err fence: " + problem;
            return startTurn(to, "drive (already there: turn and hold)");
        }
        // The heading turns the short way round, like RobotCommands.backUp.
        double startHeading = to.heading() + Angles.wrapRadians(from.heading() - to.heading());
        Path path;
        String how;
        String straight = Geofence.checkMove(from, to, TURN_FINISH, margin, zones);
        if (straight == null) {
            path = new AtomicPath(new Line(new Pose(from.x(), from.y()), new Pose(to.x(), to.y())))
                    .linear(startHeading, to.heading(), TURN_FINISH);
            how = "straight";
        } else {
            String end = Geofence.checkPose(to, margin, zones);
            if (end != null) return "err fence: " + end;
            Velocity v = robot.drive.velocity();
            QuickPath.Result curve = QuickPath.plan(from, v.vx, v.vy, to, zones, margin, margin);
            if (curve.path == null || !curve.clear()) {
                return "err fence: the straight way is blocked (" + straight + ") and no curve keeps "
                        + margin + " in. either";
            }
            path = curve.path.linear(startHeading, to.heading(), QuickPath.TURN_FINISH);
            length = curve.length;
            how = "curve";
        }
        double seconds = TIMEOUT_EXTRA_SEC + length / (TIMEOUT_SPEED_IN_PER_SEC * c.speed);
        cancelMotion();
        pathCommand = commands.follow(atSpeed(path, c.speed)).raceWith(Commands.waitMs(seconds * 1000));
        Scheduler.schedule(pathCommand);
        motion = Motion.PATH;
        target = to;
        lastDriveEnd = to;
        note = String.format(Locale.US, "laptop: drive %s to (%.1f, %.1f, %.0f deg) at %.2f", how, to.x(), to.y(),
                Math.toDegrees(to.heading()), c.speed);
        return String.format(Locale.US, "ok drive %s %.1f in, time limit %.1f s", how, length, seconds);
    }

    private String startTurn(Pose to, String what) {
        cancelMotion();
        robot.drive.follower().hold(to);
        motion = Motion.TURN;
        target = to;
        lastDriveEnd = to;
        turnTimer.reset();
        note = String.format(Locale.US, "laptop: %s to %.0f deg", what, Math.toDegrees(to.heading()));
        return String.format(Locale.US, "ok %s to %.1f deg", what, Math.toDegrees(to.heading()));
    }

    /** spin: checks the pose and a whole turn on the spot against the geofence, then starts it. spinStep() drives it. */
    private String startSpin(RemoteCommand c) {
        Pose from = robot.drive.pose();
        if (isBad(from)) return "err pose is NaN";
        if (!robot.canFire()) return "err pose not trusted: driver 2 relocalizes in a corner first";
        String problem = Geofence.checkSpin(from, margin(), Geofence.zones());
        if (problem != null) return "err fence: " + problem;
        cancelMotion();
        motion = Motion.SPIN;
        target = from;
        spinPower = c.power;
        spinSeconds = c.seconds;
        spinTimer.reset();
        note = String.format(Locale.US, "laptop: spin at turn power %.2f for %.1f s", c.power, c.seconds);
        return String.format(Locale.US, "ok spin %.2f for %.2f s, then %.1f s at turn 0 and hold", c.power, c.seconds, SPIN_COAST_SEC);
    }

    /**
     * Every loop while a spin runs: the sticks' own call, Drive.drive, with no translation and the
     * spin's turn, so Drive.manualPowers() (the log's turn_power) is the power asked for. Turn 0
     * before and after it, then the usual hold.
     */
    private void spinStep() {
        if (motion != Motion.SPIN) return;
        Alliance alliance = RobotState.alliance != null ? RobotState.alliance : RobotState.DEFAULT_ALLIANCE;
        double t = spinTimer.seconds() - SPIN_LEAD_SEC;
        if (t < 0 || t >= spinSeconds) {
            if (t < spinSeconds + SPIN_COAST_SEC) {
                // Sticks let go: Drive holds the way it does for a driver.
                robot.drive.drive(0, 0, 0, alliance);
                return;
            }
            holdHere();
            note = "spin done, holding";
            return;
        }
        double stick = DriveCurve.stickFor(spinPower, Drive.STICK_DEADBAND, Drive.TURN_CUBIC);
        robot.drive.drive(0, 0, stick, alliance);
    }

    /** The laptop has the robot moving: a drive, a turn, a spin or a task that drives (backUp). */
    private boolean isMoving() {
        return motion == Motion.PATH || motion == Motion.TURN || motion == Motion.SPIN || motion == Motion.TASK;
    }

    /** Foresight's maxPathSpeed on this one path, like Zenith's atSpeed. */
    private Path atSpeed(Path path, double speed) {
        Follower follower = robot.drive.follower();
        if (speed >= 1 || !(follower.algorithm() instanceof Foresight)) return path;
        return path.with(((Foresight) follower.algorithm()).config.maxPathSpeed.at(speed));
    }

    /**
     * Cancels the laptop's drive command and a task that drives, if one runs. Each one's end holds
     * where the robot is (RobotCommands.follow, RobotCommands.backUp).
     */
    private void cancelMotion() {
        if (pathCommand != null && Scheduler.isScheduled(pathCommand)) Scheduler.cancel(pathCommand);
        pathCommand = null;
        if (taskDrives) cancelTask();
    }

    /** A drive, turn or spin in progress stops and holds. Anything else is left as it is. */
    private void cancelAndHold(String why) {
        if (!isMoving()) return;
        cancelMotion();
        holdHere();
        note = why;
    }

    /** Holds the pose the robot is at now, or with a NaN pose stops the drive. */
    private void holdHere() {
        Pose pose = robot.drive.pose();
        if (isBad(pose)) {
            zeroDrive();
            return;
        }
        robot.drive.follower().hold(pose);
        motion = Motion.HOLD;
        target = pose;
    }

    /** No drive power: the follower lets go (and puts back any path speed limit), the motors get 0. */
    private void zeroDrive() {
        cancelMotion();
        robot.drive.stop();
        robot.drive.follower().drivetrain.stop();
        motion = Motion.NONE;
        target = null;
    }

    private void stopEverything(String why) {
        cancelTask();
        zeroDrive();
        remoteFire = false;
        robot.intakePaused = true;
        releaseLaptopSwitches(true);
        note = why;
    }

    /** "ok status key=value ...", for tools/remote_tune.py. Degrees for headings and turning. note is last and may have spaces. */
    private String status() {
        Pose p = robot.drive.pose();
        Velocity v = robot.drive.velocity();
        Follower f = robot.drive.follower();
        Alliance alliance = RobotState.alliance != null ? RobotState.alliance : RobotState.DEFAULT_ALLIANCE;
        Cell cell = RobotState.targetCell != null ? RobotState.targetCell : Cell.FAR;
        if (!isBad(p)) cell = Field.cellForSide(p.y(), cell);
        Pose goal = Field.cellTarget(alliance, cell);
        boolean busy = isMoving();
        double dist = robot.aimDistance();
        double tableRpm = Double.isNaN(dist) ? Double.NaN : ShotTables.shotRpm(dist);
        return String.format(Locale.US,
                "ok status x=%.2f y=%.2f h=%.2f vx=%.2f vy=%.2f omega=%.2f motion=%s busy=%d left=%.1f trusted=%d nan=%d "
                        + "started=%d armed=%d fire_armed=%d fire=%d intake=%d flower=%d killed=%d driver=%d "
                        + "alliance=%s cell=%s goal_x=%.2f goal_y=%.2f margin=%.1f max_speed=%.2f "
                        + "dist=%.2f rpm_target=%.1f rpm=%.1f rpm_trim=%.1f turret_trim=%.2f table_rpm=%.1f aimed=%d "
                        + "wheel_ready=%d feeding=%d shots=%d balls=%d volts=%.2f wheel=%s zonefire=%d upcell=%s rail=%s "
                        + "task=%s last_task=%s loop_ms=%.1f note=%s",
                p.x(), p.y(), Math.toDegrees(p.heading()), v.vx, v.vy, Math.toDegrees(v.omega), motion, busy ? 1 : 0,
                f.following() ? f.remainingDistance() : 0.0, robot.canFire() ? 1 : 0, isBad(p) ? 1 : 0,
                isStarted() ? 1 : 0, deadMan ? 1 : 0, fireArmed ? 1 : 0, remoteFire ? 1 : 0, robot.intakePaused ? 0 : 1,
                robot.flowerIntake.isDown() ? 1 : 0, killed ? 1 : 0, driverDriving ? 1 : 0,
                alliance, cell, goal.x(), goal.y(), margin(), maxSpeed(),
                dist, robot.shooter.effectiveTargetRpm(), robot.shooter.rpm(), robot.shooter.trimRpm(), robot.turret.trimDeg(),
                tableRpm, robot.isAimed() ? 1 : 0, robot.wheelReady() ? 1 : 0, robot.isFeeding() ? 1 : 0, robot.shotsFired(),
                balls(), robot.voltage.get(), wheelText(), robot.zoneFire ? 1 : 0,
                robot.upCell != null ? robot.upCell.name() : "none", robot.railOverride == Robot.RailOverride.NONE ? "ROBOT" : "LAPTOP", taskName != null ? taskName : "none", lastTask,
                lastLoopMs, note);
    }

    /** status's balls: 0 none seen, 4 full, 1 anything between (the beams can't count closer than that). */
    private int balls() {
        if (robot.storage.isFull()) return 4;
        return robot.storage.isEmpty() ? 0 : 1;
    }

    /** status's wheel: ROBOT (Robot's own logic), POWER (open loop), TARGET (closed loop), OFF (target 0). */
    private String wheelText() {
        switch (robot.wheelOverride) {
            case POWER:
                return "POWER";
            case TARGET:
                return robot.wheelOverrideRpm > 0 ? "TARGET" : "OFF";
            default:
                return "ROBOT";
        }
    }

    private void showTelemetry(Telemetry screen, double loopMs) {
        if (killed) screen.addLine("!! KILLED (Circle): laptop refused, drive power 0. Circle again to release.");
        robot.addWarnings(screen);
        screen.addData("Dead man (D1 RT)", !REQUIRE_DEAD_MAN ? "not needed (REQUIRE_DEAD_MAN off)"
                : deadMan ? "HELD: laptop may drive" : "let go: laptop may not drive");
        screen.addData("Remote fire (D1 Square)", !REQUIRE_FIRE_ARM ? (remoteFire ? "firing" : "allowed (REQUIRE_FIRE_ARM off)")
                : fireArmed ? (remoteFire ? "ARMED, firing" : "ARMED") : "off");
        screen.addData("Driving", driverDriving ? "DRIVER 1 (sticks)" : "laptop: " + motion);
        screen.addData("Note", note);
        screen.addData("Last from laptop", link.lastCommand());
        Pose pose = robot.drive.pose();
        screen.addData("Pose", "x %.1f  y %.1f  h %.0f deg", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        screen.addData("Fence", "%.1f in. from walls and zones, speed at most %.2f", margin(), maxSpeed());
        screen.addData("Intake", robot.intakePaused ? "off" : "on");
        screen.addData("Wheel", "%s, %.0f / %.0f RPM, trim %+.0f RPM, turret trim %+.1f deg", wheelText(),
                robot.shooter.rpm(), robot.shooter.effectiveTargetRpm(), robot.shooter.trimRpm(), robot.turret.trimDeg());
        screen.addData("Rail", "%s, transfer2 %.0f RPM (power %.2f)", railText(), robot.transfer.rpm2(), robot.transfer.power2());
        screen.addData("Task", "%s (last: %s)", taskName != null ? taskName : "none", lastTask);
        screen.addData("Shot", robot.shotStatus());
        screen.addLine(MARK_MAP);
        if (!Robot.LOG_MOVE_SHOTS) screen.addLine("!! Robot.LOG_MOVE_SHOTS is off: no m rows, nothing recorded.");
        screen.addData("Tune link", link.status());
        screen.addData("Loop", "%.1f ms", loopMs);
        screen.update();
    }

    private static double maxSpeed() {
        return Math.max(0.05, Math.min(1, MAX_REMOTE_SPEED));
    }

    private static double margin() {
        return Math.max(FENCE_FLOOR_IN, FENCE_MARGIN_IN);
    }

    private static boolean isBad(Pose pose) {
        return Double.isNaN(pose.x()) || Double.isNaN(pose.y()) || Double.isNaN(pose.heading());
    }
}
