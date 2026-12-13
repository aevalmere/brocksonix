package org.firstinspires.ftc.teamcode.opmodes.test;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.driver.AllianceSelector;
import org.firstinspires.ftc.teamcode.driver.Feedback;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.opmodes.teleop.MainTeleOp;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.RobotState;
import org.firstinspires.ftc.teamcode.robot.shot.MoveShotLog;
import org.firstinspires.ftc.teamcode.robot.shot.ShotSolver;

/**
 * Shooting on the move, for tuning it from a log (TUNING_GUIDE step 11). The robot is Main
 * TeleOp's: the same Robot, the same driver 1 and driver 2 code (MainTeleOp.driverOne and
 * driverTwo), the same start pose. Robot records every loop (Robot.LOG_MOVE_SHOTS) and
 * driver 2 marks how each volley landed, with buttons Main TeleOp doesn't use:
 * Square scored, RT missed ahead (past the cell the way the robot was driving), LT missed
 * behind, left stick button short, right stick button long, Options scrap (bad data, the tool
 * drops that volley). Mark right after the volley lands; the mark goes on the volley before it.
 * At Stop both logs (move shot and shooter) save with the tag "moveshot", then
 * python tools/sotm_tune.py --pull works out new numbers.
 *
 * The drills (do each 5 or more times, marking every volley):
 * a. Drive straight across in front of the cell at a steady speed and fire, both directions.
 * b. Drive straight toward the cell and away from it, and fire.
 * c. Drive past, brake hard and fire as the robot stops.
 * d. Stand still, spin, and fire.
 */
@TeleOp(name = "Move Shot Tune", group = "Test")
public class MoveShotTune extends LinearOpMode {
    /** One line on the Driver Station with the four drills. */
    private static final String DRILLS = "Drills: a) across the cell, steady speed, both ways  b) straight toward/away  "
            + "c) drive past, brake hard, fire as it stops  d) stand still, spin, fire";
    private static final String MARK_MAP = "D2 marks the last volley: Square scored | RT ahead | LT behind | "
            + "L-stick short | R-stick long | Options scrap";

    @Override
    public void runOpMode() {
        Telemetry screen = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);
        Scheduler.reset();
        Robot robot = new Robot(hardwareMap);
        robot.shooterLogTag = "moveshot";
        // The laptop reads and sets tuning values live (tools/tune_link.py); test OpModes only.
        TuneLink link = new TuneLink("move-shot-tune").start();
        link.setRowSource(new TuneLink.RowSource() {
            @Override
            public void appendRow(StringBuilder line) {
                robot.shooter.appendStreamRow(line);
            }
        });
        // "t" rows for tools/transfer2_tune.py watch: t_s,wheel_target_rpm,wheel_rpm,t2_target_rpm,t2_rpm,t2_power,volts,rail,wheel_on
        // (rail: 1 while the burst feeds; transfer2's power is signed, toward the shooter positive).
        ElapsedTime streamClock = new ElapsedTime();
        link.addRowSource("t", new TuneLink.RowSource() {
            @Override
            public void appendRow(StringBuilder line) {
                line.append(String.format(java.util.Locale.US, "%.4f,%.1f,%.1f,%.1f,%.1f,%.4f,%.3f,%d,%d",
                        streamClock.seconds(), robot.shooter.effectiveTargetRpm(), robot.shooter.rpm(), robot.transfer.target2(),
                        robot.transfer.rpm2(), robot.transfer.power2(), robot.voltage.get(),
                        robot.isFeeding() ? 1 : 0, robot.shooter.effectiveTargetRpm() > 0 ? 1 : 0));
            }
        });
        Feedback feedback = new Feedback(gamepad1, gamepad2);

        AllianceSelector allianceSelector = new AllianceSelector(gamepad1, gamepad2);
        Pose savedPose = RobotState.recentPose();
        Alliance savedAlliance = RobotState.alliance;

        try {
            while (opModeInInit()) {
                allianceSelector.update(screen);
                // The saved pose is in the old alliance's frame, so switching drops it (as in Main TeleOp).
                if (RobotState.alliance != savedAlliance) savedPose = null;
                screen.addData("Start pose", savedPose == null
                        ? "unknown: relocalize in a corner (driver 2) before shooting"
                        : "from the last OpMode " + savedPose);
                screen.addLine("Drives and fires like Main TeleOp. " + MARK_MAP);
                if (!Robot.LOG_MOVE_SHOTS) screen.addLine("!! Robot.LOG_MOVE_SHOTS is off (Panels, Robot): nothing will be recorded.");
                screen.update();
            }
            gamepad1.resetEdgeDetection();
            gamepad2.resetEdgeDetection();
            MainTeleOp.startPose(robot, savedPose);

            int[] markCounts = new int[MoveShotLog.MARK_NAMES.length];
            int lastMark = MoveShotLog.MARK_NONE;
            ElapsedTime loopTimer = new ElapsedTime();
            ElapsedTime sinceTelemetry = new ElapsedTime();
            while (opModeIsActive()) {
                double loopMs = loopTimer.milliseconds();
                loopTimer.reset();

                MainTeleOp.applyTurretArc(robot);
                MainTeleOp.driverOne(robot, gamepad1);
                MainTeleOp.driverTwo(robot, feedback, gamepad2, Math.min(loopMs / 1000, MainTeleOp.MAX_TRIM_LOOP_SEC));
                int mark = readMark(gamepad2);
                if (mark != MoveShotLog.MARK_NONE) {
                    robot.markShot(mark);
                    markCounts[mark]++;
                    lastMark = mark;
                    gamepad2.rumbleBlips(1);
                }
                Scheduler.execute();
                robot.update();
                feedback.update(robot.storage, robot.warnings());

                // Not every loop: a slow loop would change the data being recorded.
                if (sinceTelemetry.milliseconds() >= MainTeleOp.TELEMETRY_INTERVAL_MS) {
                    sinceTelemetry.reset();
                    robot.addWarnings(screen);
                    screen.addData("SOTM", "LEAD %s, PREDICT %s (Panels, ShotSolver)",
                            ShotSolver.LEAD ? "ON" : "off", ShotSolver.PREDICT ? "ON" : "off");
                    Velocity velocity = robot.drive.velocity();
                    screen.addData("Speed", "%.0f in/s, turning %.0f deg/s",
                            Math.hypot(velocity.vx, velocity.vy), Math.toDegrees(velocity.omega));
                    screen.addData("Shot", robot.shotStatus());
                    screen.addData("Shots counted", robot.shotsFired());
                    screen.addData("Marks", "scored %d, ahead %d, behind %d, short %d, long %d, scrap %d",
                            markCounts[MoveShotLog.MARK_SCORED], markCounts[MoveShotLog.MARK_AHEAD],
                            markCounts[MoveShotLog.MARK_BEHIND], markCounts[MoveShotLog.MARK_SHORT],
                            markCounts[MoveShotLog.MARK_LONG], markCounts[MoveShotLog.MARK_SCRAP]);
                    screen.addData("Last mark", MoveShotLog.MARK_NAMES[lastMark]);
                    MoveShotLog log = robot.moveShotLog();
                    screen.addData("Log", Robot.LOG_MOVE_SHOTS
                            ? String.format("%d rows%s", log.size(), log.isFull() ? ", FULL: stop and start again" : "")
                            : "off (Robot.LOG_MOVE_SHOTS)");
                    screen.addLine(DRILLS);
                    screen.addLine(MARK_MAP);
                    screen.addData("Goal", robot.goalStatus());
                    screen.addData("Tune link", link.status());
                    screen.addData("Loop", "%.1f ms", loopMs);
                    screen.update();
                }
                link.update();
            }
        } finally {
            link.close();
        }
        feedback.stop();
        robot.stop();
        screen.addData("Move shot log", robot.moveShotLogStatus);
        screen.addData("Shooter log", robot.shooterLogStatus);
        screen.update();
    }

    /** Driver 2's mark this loop, or MARK_NONE. Each button is read once per loop, so no press is lost. */
    static int readMark(Gamepad pad) {
        boolean scored = pad.squareWasPressed();
        boolean ahead = pad.rightTriggerWasPressed();
        boolean behind = pad.leftTriggerWasPressed();
        boolean isShort = pad.leftStickButtonWasPressed();
        boolean isLong = pad.rightStickButtonWasPressed();
        boolean scrap = pad.optionsWasPressed();
        // Two at once: the later one in this list wins, with scrap last so bad data is never kept.
        int mark = MoveShotLog.MARK_NONE;
        if (scored) mark = MoveShotLog.MARK_SCORED;
        if (ahead) mark = MoveShotLog.MARK_AHEAD;
        if (behind) mark = MoveShotLog.MARK_BEHIND;
        if (isShort) mark = MoveShotLog.MARK_SHORT;
        if (isLong) mark = MoveShotLog.MARK_LONG;
        if (scrap) mark = MoveShotLog.MARK_SCRAP;
        return mark;
    }
}
