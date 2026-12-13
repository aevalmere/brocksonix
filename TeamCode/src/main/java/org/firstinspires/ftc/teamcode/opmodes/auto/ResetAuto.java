package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.agateflow.AgateFlowCommands;
import org.firstinspires.ftc.teamcode.agateflow.DriveRoute;
import org.firstinspires.ftc.teamcode.agateflow.Route;
import org.firstinspires.ftc.teamcode.opmodes.teleop.MainTeleOp;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.RobotState;

/**
 * Drives the robot back to where the last auto started, for running that auto again in
 * practice. It takes the pose the last OpMode saved (RobotState.lastPose) and drives with
 * AgateFlow to the start pose limelightnon solo auto or soloplswork auto (Solo Auto or Smart Auto) noted at Start (RobotState.noteAuto).
 *
 * It only runs when it can trust where the robot is (problem()): one of those two autos
 * ran since the app started, and the saved pose is trusted and a place the robot can be.
 * Otherwise it says why on the Driver Station and doesn't move. The robot must not have
 * been pushed since the last OpMode stopped: the pose is the saved one, not a new reading.
 *
 * Only the drivetrain is powered (Robot.driveOnly); the flower intake goes up in INIT and is held up.
 * No alliance to pick: the start pose was saved in field coordinates.
 */
@Autonomous(name = "Reset", group = "Zenith")
public class ResetAuto extends LinearOpMode {
    /** The autos whose start this drives back to (their file names). */
    static final String[] AUTOS = {"solo-auto", "smart-auto"};

    @Override
    public void runOpMode() {
        Scheduler.reset();
        Robot robot = new Robot(hardwareMap);
        robot.driveOnly = true;
        // Only the drivetrain runs: nothing reads the hive camera.
        robot.hiveCamera.stop();
        robot.shooterLogTag = "reset";
        // The flower intake goes up now, in INIT, like in a Zenith auto (TeamZenithRobot.init): the last
        // auto may have stopped with it down, and AgateFlow plans the drive with it up.
        robot.flowerIntake.update();
        AgateFlowCommands agateFlow = new AgateFlowCommands(robot.drive.follower(), robot.voltage::get, robot.drive);

        // Read once: Robot.update() saves over it as soon as the loop runs.
        Pose from = RobotState.lastPose();
        Pose start = RobotState.lastAutoStart();
        String problem = problem(RobotState.lastAuto(), from, RobotState.lastPoseTrusted(), start);

        DriveRoute drive = null;
        if (problem == null) {
            // A live waypoint takes field coordinates, so nothing is flipped for the alliance.
            // Planned now, so the drive starts without waiting.
            drive = agateFlow.driveTo(new Route().toLive(() -> start)).planFrom(from);
        }

        while (opModeInInit()) {
            if (problem != null) {
                telemetry.addLine("!! RESET WON'T RUN: " + problem);
            } else {
                telemetry.addData("Last auto", RobotState.lastAuto());
                telemetry.addData("From", "%s (saved %.0f s ago)", describe(from), RobotState.lastPoseAgeSec());
                telemetry.addData("To", describe(start));
                telemetry.addLine("Only if the robot wasn't moved since the last OpMode stopped.");
            }
            telemetry.update();
        }
        if (!opModeIsActive()) return;

        if (problem != null) {
            while (opModeIsActive()) {
                telemetry.addLine("!! RESET WON'T RUN: " + problem);
                telemetry.update();
                sleep((long) MainTeleOp.TELEMETRY_INTERVAL_MS);
            }
            return;
        }

        robot.setPose(from, true);
        Scheduler.schedule(drive);
        while (opModeIsActive()) {
            Scheduler.execute();
            robot.update();

            telemetry.addData("Reset", drive.describe());
            telemetry.addData("Pose", describe(robot.drive.pose()));
            telemetry.addData("To", describe(start));
            telemetry.update();
        }
        robot.stop();
    }

    /**
     * Why Reset can't run, or null if it can.
     *
     * @param lastAuto the last Zenith auto started (RobotState.lastAuto), or null
     * @param pose     the saved pose, or null
     * @param trusted  whether that pose is known to be right
     * @param start    where that auto started, or null
     */
    static String problem(String lastAuto, Pose pose, boolean trusted, Pose start) {
        boolean ours = false;
        for (String auto : AUTOS) ours |= auto.equals(lastAuto);
        if (!ours) {
            return "run limelightnon solo auto or soloplswork auto first (last auto: " + (lastAuto == null ? "none" : lastAuto) + ").";
        }
        if (pose == null) return "no pose saved from the last OpMode.";
        if (!trusted) return "the saved pose " + describe(pose) + " isn't trusted (a test OpMode ran since the auto?).";
        // (0, 0) is what a reset Pinpoint reads. RobotState no longer saves it, but check anyway.
        if (!RobotState.possible(pose)) return "the saved pose " + describe(pose) + " can't be right.";
        if (!RobotState.possible(start)) return "the auto's start pose " + describe(start) + " can't be right.";
        return null;
    }

    private static String describe(Pose pose) {
        if (pose == null) return "none";
        return String.format("x %.1f  y %.1f  heading %.0f deg", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
    }
}
