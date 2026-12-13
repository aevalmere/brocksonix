package org.firstinspires.ftc.teamcode.zenith;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.agateflow.AgateFlowCommands;
import org.firstinspires.ftc.teamcode.driver.AllianceSelector;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.opmodes.teleop.MainTeleOp;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.RobotState;
import org.horizon36596.zenith.AutoFile;
import org.horizon36596.zenith.ivy.AutoFromFile;

import java.io.IOException;
import java.util.Map;

/**
 * What every Zenith auto OpMode extends (zenith.json, deploy.opModeBase). zenith deploy
 * writes one small subclass per auto file that names the file and TeamZenithRobot.
 * Zenith's AutoFromFile reads the file and runs it; this class adds what our autos need:
 *
 * - The alliance is picked in init with AllianceSelector, like in every match OpMode: AUTO from the
 *   HIVE tags the camera sees (D-pad up sets it by hand instead).
 *   Zenith flips the routine for blue when it builds it, at init, so picking the
 *   other alliance builds it again. The Robot is built once and kept.
 * - alliance() moves every pose in the file onto our Pedro field (ZenithFrame) and
 *   then flips it for blue, once, with TeamZenithRobot.mirror. Nothing flips it again.
 * - The alliance starts blue (RobotState.DEFAULT_ALLIANCE); the init screen says
 *   "(default)" until it is switched. With no alliance at all (only if something
 *   cleared it) the robot sits still, as in AutoTemplate.
 * - Parking: the waypoint named "park-" + the auto's name in autos/waypoints.json is
 *   where this auto parks. TeamZenithRobot runs a ParkGuard to it. No such waypoint:
 *   no ParkGuard, and the auto runs as written.
 *
 * The loop is Zenith's: Scheduler.execute(), then TeamZenithRobot.afterLoop runs
 * robot.update(). See TeamZenithRobot for the rest.
 */
public abstract class ZenithAuto extends AutoFromFile {
    private Robot sharedRobot;

    /** The one Robot this OpMode builds. It is kept when the routine is built again for the other alliance. */
    Robot sharedRobot() {
        if (sharedRobot == null) {
            sharedRobot = buildRobot();
            sharedRobot.shooterLogTag = "auto";
        }
        return sharedRobot;
    }

    /** Builds that Robot. The headless sim overrides this to give Robot a follower, since Constants.create() needs the real hardware. */
    protected Robot buildRobot() {
        return new Robot(hardwareMap);
    }

    /** AgateFlow for the ParkGuard, built once per OpMode, in init while the follower is idle (it reads Foresight's gains then). */
    private AgateFlowCommands agateFlow;

    AgateFlowCommands agateFlow() {
        if (agateFlow == null) {
            Robot robot = sharedRobot();
            agateFlow = new AgateFlowCommands(robot.drive.follower(), robot.voltage::get, robot.drive);
        }
        return agateFlow;
    }

    /**
     * A locked-turret auto (opmodes/auto/locked): the same auto file, but the turret stays at the back
     * (TurretCooked.lockDeg()) and the robot turns onto each shot and look instead (LockedTurret).
     */
    protected boolean turretLocked() {
        return false;
    }

    /**
     * Whether this auto parks with a ParkGuard. The headless sim turns it off: AgateFlow
     * plans on a thread of its own, which the sim doesn't allow.
     */
    protected boolean parkGuardOn() {
        return true;
    }

    /** This auto's file name without the ending ("solo-auto"). autoName() is protected in Zenith's class. */
    String fileName() {
        return autoName();
    }

    /** The waypoint in autos/waypoints.json that names this auto's park pose. */
    String parkWaypointName() {
        return "park-" + autoName();
    }

    /**
     * An optional second park pose, the waypoint "park-<auto>-audience": the near corner of the red
     * LOADING ZONE, for an auto that can end on either side. The ParkGuard parks at the nearer of
     * the two. Null when the file has none (or can't be read: loadParkPose says so).
     */
    Pose loadAudienceParkPose() {
        try {
            Pose filePose = AutoFile.loadWaypoints(autoSource()).get(parkWaypointName() + "-audience");
            return filePose == null ? null : ZenithFrame.toPedro(filePose);
        } catch (IOException | RuntimeException e) {
            return null;
        }
    }

    /** Why loadParkPose() gave null, for telemetry. */
    String parkPoseProblem = "";

    /**
     * This auto's park pose on our field, written for red (AgateFlow's Route flips it for
     * blue itself), or null if waypoints.json has no such waypoint or can't be read.
     */
    Pose loadParkPose() {
        parkPoseProblem = "";
        Map<String, Pose> waypoints;
        try {
            waypoints = AutoFile.loadWaypoints(autoSource());
        } catch (IOException | RuntimeException e) {
            // A broken waypoints.json shouldn't stop the auto: it runs without parking.
            parkPoseProblem = "can't read waypoints.json: " + e.getMessage();
            return null;
        }
        Pose filePose = waypoints.get(parkWaypointName());
        if (filePose == null) {
            parkPoseProblem = "no park pose for " + autoName() + " (add waypoint " + parkWaypointName() + " in Zenith)";
            return null;
        }
        return ZenithFrame.toPedro(filePose);
    }

    /**
     * Zenith calls this for every pose in the file (the start, every waypoint and control
     * point, the point a facePoint heading looks at). It moves the pose onto our field, then
     * flips it if the file was written for the other alliance.
     */
    @Override
    public Pose alliance(Pose filePose) {
        Pose onOurField = ZenithFrame.toPedro(filePose);
        return spec.mirrorsInto(robot.runningAlliance()) ? robot.mirror(onOurField) : onOurField;
    }

    /** AutoFromFile's own runOpMode, plus picking the alliance and building the routine again for it. */
    @Override
    public void runOpMode() throws InterruptedException {
        try {
            // AUTO: the alliance follows the HIVE tags the camera sees in init, until D-pad up.
            AllianceSelector allianceSelector = new AllianceSelector(gamepad1, gamepad2)
                    .fromTags(() -> sharedRobot().hiveCamera.allianceSeen());
            initialize();
            Alliance builtFor = RobotState.alliance;

            while (opModeInInit()) {
                // Nothing else updates the camera in init (Robot.update() runs from Start).
                sharedRobot().hiveCamera.update(RobotState.alliance);
                allianceSelector.update(telemetry);
                if (RobotState.alliance != builtFor) {
                    // A fast rebuild: the file is read again, the hardware isn't.
                    initialize();
                    builtFor = RobotState.alliance;
                }
                if (RobotState.alliance == null) {
                    telemetry.addLine("!! PICK AN ALLIANCE (D-pad up). Auto does nothing without one.");
                }
                if (turretLocked()) telemetry.addLine("LOCKED TURRET: the turret stays at the back, the robot turns to aim.");
                if (!parkPoseProblem.isEmpty()) telemetry.addLine("!! " + parkPoseProblem + ": it won't park.");
                // Adds the file's name and any Zenith warnings, then sends the telemetry.
                initialize_loop();
            }
            if (!opModeIsActive()) return;

            // Shooting at the wrong goal is worse than sitting still.
            if (RobotState.alliance == null) {
                while (opModeIsActive()) {
                    telemetry.addLine("!! NO ALLIANCE PICKED: auto is doing nothing. Stop, restart the OpMode and pick one in init.");
                    telemetry.update();
                    sleep((long) MainTeleOp.TELEMETRY_INTERVAL_MS);
                }
                return;
            }

            startRoutine();
            while (opModeIsActive()) {
                run();
            }
        } finally {
            // TeamZenithRobot.onStop (robot.stop()), then Scheduler.reset(). Runs however the OpMode ends.
            reset();
        }
    }
}
