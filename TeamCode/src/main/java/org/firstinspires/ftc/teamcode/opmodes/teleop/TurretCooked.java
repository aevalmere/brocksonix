package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.bylazar.configurables.annotations.Configurable;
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
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.RobotState;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;

/**
 * Main TeleOp for a turret that can't be trusted to turn. The turret goes to the back (servo
 * position MainTeleOp.TURRET_BACK_POSITION, 0.1, the same back as Main TeleOp's arc) at Start and stays there, and the robot's heading does the aiming.
 *
 * Driver 1 holds LT, the aim lock: the robot turns until its back (TURRET_FACES_DEG, 180) points at
 * the shot and keeps it there. It is the aim Main TeleOp gives the turret (the cell on the robot's half, led for a
 * moving robot), so the left stick still drives while it is held. The turn stick does nothing
 * then. RB fires as in Main TeleOp, once the heading is on the aim, with or without LT.
 *
 * The rest is Main TeleOp's own code (startPose, driverTwo, the telemetry settings), so the two
 * stay the same. What differs:
 * - RT feeds at once, with every check left out (Robot.forceFeed: no aim, turret, heading, wheel or
 *   ball check; the wheel keeps spinning). Unjam is on Cross, since LT is the aim lock.
 * - Driver 2's turret trim (left stick) moves the heading the lock aims for, not the turret.
 * - With LT held and the sticks let go the robot is not held in place, only its heading is.
 */
@Configurable
@TeleOp(name = "turretcooked")
public class TurretCooked extends LinearOpMode {
    /**
     * Where the turret stays, degrees, in the turret's own angles. NaN (the default): the back, the
     * angle of servo position MainTeleOp.TURRET_BACK_POSITION, so it locks where Main TeleOp's arc is
     * centered. Read every loop, so a Panels edit applies live.
     */
    public static double TURRET_DEG = Double.NaN;

    /**
     * Which way the locked turret really points on the robot, degrees from the robot's front,
     * counter-clockwise positive: 180 is straight out the back. LT turns this side at the goal. It does
     * not come from TURRET_DEG, since the turret's calibration calls the back (servo 0.1) about 10 degrees.
     * If every shot goes the same few degrees to one side, change it by that much.
     */
    public static double TURRET_FACES_DEG = 180;
    /** False (the turret is locked mechanically): the turret servos get no signal, here and in the locked autos. True: the servos hold the lock angle. */
    public static boolean TURRET_POWERED = false;

    /** The angle the turret is locked at: TURRET_DEG, or the back with TURRET_DEG NaN. */
    public static double lockDeg() {
        return Double.isNaN(TURRET_DEG) ? Turret.angleFor(MainTeleOp.TURRET_BACK_POSITION) : TURRET_DEG;
    }

    // TODO(12): Hold LT a quarter turn off the goal. Raise it until the robot swings onto the aim quickly; lower it if it swings past and comes back.
    /** Aim lock: turn power per radian the heading is off the aim. */
    public static double AIM_KP = 1.5;
    // TODO(12): Raise it if the aim lock overshoots and wobbles; lower it if the turn feels held back.
    /** Aim lock: turn power taken off per radian/second the robot is already turning. */
    public static double AIM_KD = 0.1;
    // TODO(12): Hold LT a few degrees off the goal. If "Aim lock" stays more than 3° off and the robot doesn't move, raise it; if the robot buzzes back and forth on the aim, lower it.
    /** Aim lock: added to the turn power while more than AIM_CLOSE_DEG off, so a small error still gets the robot moving. */
    public static double AIM_MIN_POWER = 0.06;
    /** Aim lock: inside this many degrees the extra AIM_MIN_POWER is left out, so the robot doesn't buzz on the aim. Keep it under Turret.ON_TARGET_DEG. */
    public static double AIM_CLOSE_DEG = 1;
    // TODO(12): Lower it if the aim lock's turn throws the robot around; raise it if a big turn is too slow.
    /** Aim lock: it never turns harder than this. */
    public static double AIM_MAX_POWER = 0.7;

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
            screen.addLine("turretcooked: the turret stays at the back, hold LT to aim with the robot");
            screen.addData("Start pose", savedPose == null
                    ? "unknown: set the robot down with the intake facing you, and relocalize in a corner before shooting"
                    : "from the last OpMode " + savedPose);
            screen.update();
        }
        // "WasPressed" remembers presses made during init, which would fire on the first loop.
        gamepad1.resetEdgeDetection();
        gamepad2.resetEdgeDetection();

        MainTeleOp.startPose(robot, savedPose);

        ElapsedTime loopTimer = new ElapsedTime();
        ElapsedTime sinceTelemetry = new ElapsedTime();
        while (opModeIsActive()) {
            double loopMs = loopTimer.milliseconds();
            loopTimer.reset();

            // Same order as Main TeleOp: buttons, then commands, then update applies both in this loop.
            robot.turretLockDeg = lockDeg();
            robot.turretLockFacesDeg = TURRET_FACES_DEG;
            robot.turretLockPowered = TURRET_POWERED;
            boolean aimLock = driverOne(robot, gamepad1);
            MainTeleOp.driverTwo(robot, feedback, gamepad2, Math.min(loopMs / 1000, MainTeleOp.MAX_TRIM_LOOP_SEC));
            Scheduler.execute();
            robot.update();
            feedback.update(robot.storage, robot.warnings());

            if (MainTeleOp.FULL_TELEMETRY || sinceTelemetry.milliseconds() >= MainTeleOp.TELEMETRY_INTERVAL_MS) {
                sinceTelemetry.reset();
                robot.addWarnings(screen);
                // Driver Station lines the drivers need in a match, so they show with FULL_TELEMETRY off too.
                screen.addData("Aim lock", aimLockStatus(aimLock, robot.aimHeadingErrorDeg()));
                screen.addData("Goal", robot.goalStatus());
                screen.addData("Zone fire", robot.zoneFireStatus());
                screen.addData("Move shot", robot.moveShotStatus());
                screen.addData("Loop", "%.1f ms", loopMs);
                if (MainTeleOp.FULL_TELEMETRY) {
                    robot.addTelemetry(screen);
                    MainTeleOp.drawShootingZone(robot);
                }
                screen.update();
            }
        }
        feedback.stop();
        robot.stop();
    }

    /**
     * Driver 1's sticks and buttons: Main TeleOp's, except LT is the aim lock, RT is the feed with no checks, Cross is unjam and Circle is outtake (the intake backward).
     *
     * @return whether the aim lock turned the robot this loop
     */
    public static boolean driverOne(Robot robot, Gamepad pad) {
        Alliance alliance = RobotState.alliance != null ? RobotState.alliance : RobotState.DEFAULT_ALLIANCE;
        // From the last update(). NaN with no aim (a NaN pose, before the first loop): then the sticks turn as usual.
        double offDeg = robot.aimHeadingErrorDeg();
        boolean aimLock = pad.left_trigger > MainTeleOp.TRIGGER_THRESHOLD && !Double.isNaN(offDeg);
        if (aimLock) {
            robot.drive.driveTurning(
                    -pad.left_stick_y,
                    -pad.left_stick_x,
                    aimTurn(offDeg, robot.drive.velocity().omega),
                    alliance);
        } else {
            robot.drive.drive(-pad.left_stick_y, -pad.left_stick_x, -pad.right_stick_x, alliance);
        }

        // Set from the buttons every loop, as in Main TeleOp.
        robot.shootHeld = pad.right_bumper;
        robot.unjamHeld = pad.cross;
        // Circle: outtake, the intake alone backward.
        robot.outtakeHeld = pad.circle;
        // RT: feed at once, none of the shot's checks (aim, turret, heading, wheel, balls).
        robot.forceFeed = pad.right_trigger > MainTeleOp.TRIGGER_THRESHOLD;

        if (pad.leftBumperWasPressed()) robot.flowerIntake.toggle();
        if (pad.triangleWasPressed()) robot.zoneFire = !robot.zoneFire;
        return aimLock;
    }

    /**
     * The aim lock's turn power, positive counter-clockwise: toward the aim, damped by how fast
     * the robot already turns, never harder than AIM_MAX_POWER.
     *
     * @param offDeg     how far the robot still has to turn, degrees, counter-clockwise positive
     * @param turnRate   how fast it turns now, radians/second, counter-clockwise positive
     */
    static double aimTurn(double offDeg, double turnRate) {
        if (Double.isNaN(offDeg)) return 0;
        double rate = Double.isNaN(turnRate) ? 0 : turnRate;
        double power = AIM_KP * Math.toRadians(offDeg) - AIM_KD * rate;
        if (Math.abs(offDeg) > AIM_CLOSE_DEG) power += Math.copySign(AIM_MIN_POWER, offDeg);
        return Math.max(-AIM_MAX_POWER, Math.min(AIM_MAX_POWER, power));
    }

    /** The Driver Station's "Aim lock" line. */
    static String aimLockStatus(boolean aimLock, double offDeg) {
        if (Double.isNaN(offDeg)) return "no aim (relocalize?)";
        return String.format("%s, heading %.1f° off the aim", aimLock ? "ON" : "off (hold LT)", offDeg);
    }
}
