package org.firstinspires.ftc.teamcode.opmodes.test;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.robot.hardware.BulkReads;
import org.firstinspires.ftc.teamcode.robot.hardware.VoltageCache;
import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.robot.subsystems.ShooterLog;
import org.firstinspires.ftc.teamcode.robot.subsystems.Transfer;

/**
 * Runs the flywheel through a fixed test by itself and records every loop (ShooterLog), so
 * tools/shooter_tune.py on the laptop can fit the wheel and work out KF, KV, KP and KI
 * (TUNING_GUIDE step 6). Needs only the shooter motor, the battery reading, and the intake and
 * transfer motors (for phase 4): no Pinpoint, no turret, no drive.
 *
 * Nothing moves in init. After Start it goes through the phases on a timer:
 * 1. Open loop: the motor at each power in OPEN_LOOP_POWERS for STEP_SECONDS each. This shows
 *    how fast the wheel turns at each power and how quickly it gets there.
 * 2. Power 0 for COAST_SECONDS: the wheel coasts down (its friction).
 * 3. Closed loop with the gains in Panels (page Shooter): each target in STEP_TARGETS for
 *    HOLD_SECONDS. This is the "before" score.
 * 4. Closed loop at FEED_TARGET_RPM until Stop. Load balls and hold RB to feed them into the
 *    wheel: this shows how far a ball drags the wheel down and how fast it comes back.
 * Cross skips to the next phase. The rail feeds only in phase 4 with RB held; otherwise
 * transfer2 runs backward to keep balls out of the wheel. The log is saved at Stop.
 *
 * Open loop has no watchdog, so a dead or backward encoder would go unnoticed: if the power
 * is over ENCODER_CHECK_POWER for ENCODER_CHECK_SEC while the RPM reads under
 * ENCODER_CHECK_RPM, the wheel stops and the test ends with a warning.
 *
 * REMOTE (Panels, the tune link, or Triangle): the laptop runs the wheel through TuneLink
 * (python tools/tune_link.py autotune). After Start the wheel does nothing until the laptop sends
 * "cmd power <p>" (open loop, 0 to MAX_REMOTE_POWER), "cmd target <rpm>" (closed loop, 0 to
 * MAX_REMOTE_RPM), "cmd off", "cmd phase <n>" (the log's phase column, 1 to 4 as above, so the
 * data reads like the automatic run) or "cmd auto" (phases 1 to 3 once, then off). Safety, all
 * on this OpMode's thread: the laptop moves the wheel only, never the rail; values are clipped to
 * those limits; no line from the laptop for REMOTE_TIMEOUT_SEC (it pings) or a lost connection
 * turns the wheel off; Circle is a local kill (wheel off, laptop commands refused until Circle
 * again); the encoder check above and Shooter's watchdog still apply. Feeding stays driver 1's
 * RB, and only while the wheel holds a closed-loop target. Turning REMOTE off mid-run leaves the
 * wheel off; Cross then starts the automatic run from phase 1.
 */
@Configurable
@TeleOp(name = "Shooter Tune", group = "Test")
public class ShooterTune extends LinearOpMode {
    // TODO(6): After the first run, check the RPM at the top power is above the highest ShotTables.SHOT_RPM row; if not, add a higher power.
    /** Phase 1: the open-loop powers, in order. */
    public static double[] OPEN_LOOP_POWERS = {0.30, 0.40, 0.50, 0.60, 0.70};
    /** Phase 1: seconds at each power. Long enough for the wheel to settle. */
    public static double STEP_SECONDS = 4;
    /** Phase 2: seconds of coasting with power 0. */
    public static double COAST_SECONDS = 5;
    /** Phase 3: closed-loop targets, in order. */
    public static double[] STEP_TARGETS = {2500, 3200, 3750, 3200, 2500};
    /** Phase 3: seconds at each target. */
    public static double HOLD_SECONDS = 3;
    /** Phase 4: the target while balls are fed. */
    public static double FEED_TARGET_RPM = 3450;
    /** Phase 4: intake and transfer power while RB is held. */
    public static double FEED_POWER = 1.0;
    /** Phase 4: with RB held, the rail pauses while the wheel is more than this many RPM under its target, like FireControl.BURST_RPM_FLOOR. 0 = never. */
    public static double FEED_RPM_FLOOR = 0;
    /** Encoder check (open loop): power above this ... */
    public static double ENCODER_CHECK_POWER = 0.3;
    /** ... for this long ... */
    public static double ENCODER_CHECK_SEC = 1.0;
    /** ... with the RPM under this means the encoder is dead, unplugged or backward. */
    public static double ENCODER_CHECK_RPM = 100;
    /** The laptop runs the wheel through the tune link (see the class comment). Off: the automatic run. */
    public static boolean REMOTE = false;
    /** Remote: the most open-loop power the laptop may ask for. 1.0 since Dec 12 2026 (it was 0.8): at 0.8 the staircase stopped near 3500 RPM, under the close shots' 3925 and up, so the fit guessed there. */
    public static double MAX_REMOTE_POWER = 1.0;
    /** Remote: the highest target the laptop may ask for. */
    public static double MAX_REMOTE_RPM = 4500;
    // TODO(6): On the robot's Wi-Fi, check the wheel never cuts out with tune_link.py still running (it pings every 0.5 s). Raise this only if it does.
    /** Remote: the wheel turns off after this long without a line from the laptop. */
    public static double REMOTE_TIMEOUT_SEC = 2;

    private static final int OPEN_LOOP = 1, COAST = 2, STEPS = 3, FEED = 4, DONE = 5;
    // What the laptop asked the wheel to do (REMOTE only).
    private static final int REMOTE_OFF = 0, REMOTE_POWER = 1, REMOTE_TARGET = 2, REMOTE_AUTO = 3;

    // The automatic run. Changed by the loop and by laptop commands, both on this OpMode's thread.
    private int phase = OPEN_LOOP;
    private int step = 0;
    private final ElapsedTime stepTimer = new ElapsedTime();
    private String stopReason = null;
    private int remoteWheel = REMOTE_OFF;
    private double remotePower = 0;
    private double remoteTarget = 0;
    private int remotePhase = 0;
    private boolean killed = false;
    private String remoteNote = "none";

    @Override
    public void runOpMode() {
        Telemetry screen = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);
        BulkReads bulkReads = new BulkReads(hardwareMap);
        VoltageCache voltage = new VoltageCache(hardwareMap);
        final Shooter shooter = new Shooter(hardwareMap, voltage);
        Intake intake = new Intake(hardwareMap);
        Transfer transfer = new Transfer(hardwareMap);
        TuneLink link = new TuneLink("shooter-tune").start();
        link.setRowSource(new TuneLink.RowSource() {
            @Override
            public void appendRow(StringBuilder line) {
                shooter.appendStreamRow(line);
            }
        });
        link.setCommandListener(new TuneLink.CommandListener() {
            @Override
            public String onCommand(String name, String[] args) {
                return remoteCommand(name, args);
            }
        });

        try {
            while (opModeInInit()) {
                if (REMOTE) {
                    screen.addLine("Shooter Tune, REMOTE: after Start the wheel waits for the laptop (tools/tune_link.py).");
                } else {
                    screen.addLine("Shooter Tune: the wheel runs by itself for about "
                            + Math.round(totalSeconds()) + " s after Start, then waits in phase 4 for balls.");
                }
                screen.addLine("Keep hands clear of the wheel. No balls until phase 4. Cross: next phase. "
                        + "Triangle: REMOTE on/off. Circle: wheel off (kill).");
                screen.addData("Tune link", link.status());
                if (!Shooter.LOG) screen.addLine("!! Shooter.LOG is off (Panels, Shooter): nothing will be recorded.");
                screen.update();
                link.update();
            }
            gamepad1.resetEdgeDetection();
            runLoop(screen, bulkReads, voltage, shooter, intake, transfer, link);
        } finally {
            link.close();
        }

        shooter.stop();
        intake.stop();
        transfer.off();
        if (Shooter.LOG) {
            screen.addData("Shooter log", shooter.saveLog("tune"));
            screen.update();
        }
    }

    private void runLoop(Telemetry screen, BulkReads bulkReads, VoltageCache voltage, Shooter shooter,
                         Intake intake, Transfer transfer, TuneLink link) {
        boolean wasRemote = REMOTE;
        remoteWheel = REMOTE_OFF;
        phase = REMOTE ? DONE : OPEN_LOOP;
        step = 0;
        stepTimer.reset();
        ElapsedTime lowRpmFor = new ElapsedTime();
        boolean lowRpm = false;

        while (opModeIsActive()) {
            bulkReads.clear();
            shooter.readSensors();

            if (gamepad1.triangleWasPressed()) REMOTE = !REMOTE;
            boolean remote = REMOTE;
            if (remote != wasRemote) {
                // Either way the wheel stops: the laptop starts it again, or Cross starts the automatic run.
                wasRemote = remote;
                remoteWheel = REMOTE_OFF;
                phase = DONE;
                remoteNote = remote ? "REMOTE on: waiting for the laptop" : "REMOTE off: Cross starts the automatic run";
            }
            if (gamepad1.circleWasPressed()) {
                killed = !killed;
                if (killed) {
                    remoteWheel = REMOTE_OFF;
                    phase = DONE;
                }
                remoteNote = killed ? "KILLED (Circle): wheel off" : "kill released (Circle): wheel stays off until told";
            }
            boolean cross = gamepad1.crossWasPressed();
            if (remote && remoteWheel != REMOTE_OFF && link.secondsSinceLastLine() > REMOTE_TIMEOUT_SEC) {
                remoteWheel = REMOTE_OFF;
                phase = DONE;
                remoteNote = link.isConnected()
                        ? String.format("nothing from the laptop for %.1f s: wheel off", REMOTE_TIMEOUT_SEC)
                        : "laptop disconnected: wheel off";
            }

            // The automatic run: by itself without REMOTE, after "cmd auto" with it.
            boolean runningSequence = remote ? remoteWheel == REMOTE_AUTO : phase != DONE;
            if (!remote && phase == DONE && cross && !killed && stopReason == null) {
                phase = OPEN_LOOP;
                step = 0;
                stepTimer.reset();
                remoteNote = "automatic run started (Cross)";
            } else if (runningSequence) {
                advance(cross, remote);
            }

            double openPower = 0;
            double closedTarget = 0;
            if (killed || stopReason != null) {
                shooter.setTargetRpm(0);
            } else if (remote && remoteWheel == REMOTE_POWER) {
                openPower = remotePower;
                shooter.setTestPower(openPower);
            } else if (remote && remoteWheel == REMOTE_TARGET) {
                closedTarget = remoteTarget;
                shooter.setTargetRpm(closedTarget);
            } else if (remote && remoteWheel != REMOTE_AUTO) {
                shooter.setTargetRpm(0);
            } else if (phase == OPEN_LOOP) {
                openPower = OPEN_LOOP_POWERS[step];
                shooter.setTestPower(openPower);
            } else if (phase == COAST) {
                shooter.setTestPower(0);
            } else if (phase == STEPS) {
                closedTarget = STEP_TARGETS[step];
                shooter.setTargetRpm(closedTarget);
            } else if (phase == FEED) {
                closedTarget = FEED_TARGET_RPM;
                shooter.setTargetRpm(closedTarget);
            } else {
                shooter.setTargetRpm(0);
            }

            // Open loop has no watchdog: a wheel pushed hard that doesn't read as turning ends the test.
            boolean pushedNotTurning = openPower > ENCODER_CHECK_POWER && shooter.rpm() < ENCODER_CHECK_RPM;
            if (pushedNotTurning && !lowRpm) lowRpmFor.reset();
            lowRpm = pushedNotTurning;
            if (lowRpm && lowRpmFor.seconds() > ENCODER_CHECK_SEC) {
                stopReason = String.format("power %.2f for %.1f s but the RPM read %.0f: check the encoder cable, "
                        + "ENCODER_REVERSED and REVERSED (Shooter Test, Square), then restart.", openPower, ENCODER_CHECK_SEC, shooter.rpm());
                phase = DONE;
                remoteWheel = REMOTE_OFF;
                closedTarget = 0;
                shooter.setTargetRpm(0);
            }

            // Balls only into a wheel holding a closed-loop target, and only with driver 1's RB.
            boolean loading = remote ? remotePhase == FEED && closedTarget > 0 : phase == FEED;
            boolean feedHeld = gamepad1.right_bumper && closedTarget > 0 && (remote || phase == FEED);
            boolean feeding = feedHeld && !(FEED_RPM_FLOOR > 0 && closedTarget - shooter.rpm() > FEED_RPM_FLOOR);
            if (feeding) {
                intake.feed(FEED_POWER);
                transfer.feed(FEED_POWER);
            } else if (feedHeld) {
                // Waiting for the wheel: the rail stops and transfer2 runs backward, as in a match burst.
                intake.stop();
                transfer.stop();
            } else if (loading) {
                // Load balls: the intake collects and transfer2 runs backward to keep them out of the wheel.
                intake.collect(false);
                transfer.collect(true);
            } else {
                intake.stop();
                transfer.stop();
            }
            shooter.setFeeding(feeding);
            int logPhase = remote && remoteWheel != REMOTE_AUTO ? remotePhase : phase == DONE ? 0 : phase;
            shooter.setLogPhase(logPhase);
            shooter.update();
            link.update();

            if (stopReason != null) screen.addLine("!! STOPPED: " + stopReason);
            if (killed) screen.addLine("!! KILLED (Circle): wheel off, laptop commands refused. Circle again to release.");
            screen.addData("Tune link", link.status());
            screen.addData("REMOTE (Triangle)", remote ? "on: " + remoteText() : "off");
            screen.addData("Last from laptop", link.lastCommand());
            screen.addData("Note", remoteNote);
            if (!remote || remoteWheel == REMOTE_AUTO) screen.addData("Phase", phaseText(phase, step));
            if (phase == OPEN_LOOP || phase == STEPS || phase == COAST) {
                double left = timeLeft(phase, step) - stepTimer.seconds();
                screen.addData("Time left", "%.1f s in this phase (Cross: skip it)", Math.max(0, left));
            } else if (!remote && phase == FEED) {
                screen.addLine("Load balls, then hold RB to feed them. Press Stop when done; the log saves then.");
            } else if (!remote && phase == DONE) {
                screen.addLine("Cross: run the automatic test from phase 1.");
            }
            if (remote && remotePhase == FEED && closedTarget > 0) screen.addLine("Hold RB to feed balls into the wheel.");
            screen.addData("Wheel", "%.0f RPM (target %.0f)", shooter.rpm(), shooter.effectiveTargetRpm());
            screen.addData("Battery", "%.2f V", voltage.get());
            ShooterLog log = shooter.log();
            screen.addData("Log", Shooter.LOG ? String.format("%d rows%s", log.size(), log.isFull() ? ", FULL" : "") : "off (Shooter.LOG)");
            shooter.addTelemetry(screen);
            screen.update();
        }
    }

    /** Next step when its time is up, or next phase on skip. With REMOTE it ends after phase 3. */
    private void advance(boolean skip, boolean remote) {
        if (phase == OPEN_LOOP && (skip || stepTimer.seconds() >= STEP_SECONDS)) {
            step++;
            stepTimer.reset();
            if (skip || step >= OPEN_LOOP_POWERS.length) {
                phase = COAST;
                step = 0;
            }
        } else if (phase == COAST && (skip || stepTimer.seconds() >= COAST_SECONDS)) {
            phase = STEPS;
            step = 0;
            stepTimer.reset();
        } else if (phase == STEPS && (skip || stepTimer.seconds() >= HOLD_SECONDS)) {
            step++;
            stepTimer.reset();
            if (skip || step >= STEP_TARGETS.length) {
                phase = FEED;
                step = 0;
            }
        }

        // A list emptied or shortened in Panels mid-run: go on to the next phase.
        if (phase == OPEN_LOOP && step >= OPEN_LOOP_POWERS.length) {
            phase = COAST;
            step = 0;
            stepTimer.reset();
        }
        if (phase == STEPS && step >= STEP_TARGETS.length) {
            phase = FEED;
            step = 0;
        }
        if (remote && phase == FEED) {
            phase = DONE;
            remoteWheel = REMOTE_OFF;
            remoteNote = "automatic run done: wheel off";
        }
    }

    /**
     * A laptop command (TuneLink "cmd"). Runs inside link.update(), on this OpMode's thread; the
     * wheel follows it from the next loop. Returns the reply line.
     */
    private String remoteCommand(String name, String[] args) {
        if (!REMOTE) return "err REMOTE is off (ShooterTune.REMOTE)";
        if (!isStarted()) return "err press Start on the Driver Station first";
        if (killed) return "err killed: Circle on gamepad1 turned the wheel off";
        if (stopReason != null) return "err stopped by the encoder check: " + stopReason;
        try {
            switch (name) {
                case "off":
                    remoteWheel = REMOTE_OFF;
                    phase = DONE;
                    remoteNote = "laptop: off";
                    return "ok off";
                case "power": {
                    double asked = number(args);
                    double power = Range.clip(asked, 0, MAX_REMOTE_POWER);
                    remotePower = power;
                    remoteWheel = REMOTE_POWER;
                    phase = DONE;
                    remoteNote = String.format("laptop: power %.2f", power);
                    return "ok power " + ShooterLog.plain(power) + (power != asked ? " (clipped)" : "");
                }
                case "target": {
                    double asked = number(args);
                    double rpm = Range.clip(asked, 0, MAX_REMOTE_RPM);
                    remoteTarget = rpm;
                    remoteWheel = rpm > 0 ? REMOTE_TARGET : REMOTE_OFF;
                    phase = DONE;
                    remoteNote = String.format("laptop: target %.0f RPM", rpm);
                    return "ok target " + ShooterLog.plain(rpm) + (rpm != asked ? " (clipped)" : "");
                }
                case "phase": {
                    int n = (int) number(args);
                    if (n < 0 || n > FEED) return "err phase must be 0 to 4";
                    remotePhase = n;
                    return "ok phase " + n;
                }
                case "auto":
                    phase = OPEN_LOOP;
                    step = 0;
                    stepTimer.reset();
                    remoteWheel = REMOTE_AUTO;
                    remoteNote = "laptop: automatic run, phases 1 to 3";
                    return "ok auto";
                default:
                    return "err unknown command " + name + " (power, target, off, phase, auto)";
            }
        } catch (IllegalArgumentException e) {
            return "err " + e.getMessage();
        }
    }

    /** The first argument as a finite number. */
    private static double number(String[] args) {
        if (args.length < 1) throw new IllegalArgumentException("needs a number");
        double value = Double.parseDouble(args[0]);
        if (Double.isNaN(value) || Double.isInfinite(value)) throw new IllegalArgumentException("not a finite number");
        return value;
    }

    private String remoteText() {
        switch (remoteWheel) {
            case REMOTE_POWER:
                return String.format("open loop, power %.2f", remotePower);
            case REMOTE_TARGET:
                return String.format("closed loop, %.0f RPM", remoteTarget);
            case REMOTE_AUTO:
                return "automatic run";
            default:
                return "wheel off, waiting for the laptop";
        }
    }

    private static String phaseText(int phase, int step) {
        switch (phase) {
            case OPEN_LOOP:
                return String.format("1 of 4, open loop: power %.2f (%d of %d)", OPEN_LOOP_POWERS[step], step + 1, OPEN_LOOP_POWERS.length);
            case COAST:
                return "2 of 4, coasting (power 0)";
            case STEPS:
                return String.format("3 of 4, closed loop: %.0f RPM (%d of %d)", STEP_TARGETS[step], step + 1, STEP_TARGETS.length);
            case FEED:
                return String.format("4 of 4, closed loop at %.0f RPM, feed with RB", FEED_TARGET_RPM);
            default:
                return "stopped";
        }
    }

    /** Seconds left in this phase at the start of this step. */
    private static double timeLeft(int phase, int step) {
        if (phase == OPEN_LOOP) return (OPEN_LOOP_POWERS.length - step) * STEP_SECONDS;
        if (phase == COAST) return COAST_SECONDS;
        if (phase == STEPS) return (STEP_TARGETS.length - step) * HOLD_SECONDS;
        return 0;
    }

    /** Phases 1 to 3 together, seconds. */
    private static double totalSeconds() {
        return OPEN_LOOP_POWERS.length * STEP_SECONDS + COAST_SECONDS + STEP_TARGETS.length * HOLD_SECONDS;
    }
}
