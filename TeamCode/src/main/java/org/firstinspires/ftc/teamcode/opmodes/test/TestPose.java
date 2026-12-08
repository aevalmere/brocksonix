package org.firstinspires.ftc.teamcode.opmodes.test;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.driver.Feedback;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Corner;
import org.firstinspires.ftc.teamcode.field.Field;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.RobotState;
import org.firstinspires.ftc.teamcode.robot.subsystems.Drive;

/**
 * The robot's pose in the test OpModes. One pose follows the robot from test to
 * test, and only driver 2's relocalize buttons change it (the same buttons as
 * Main TeleOp). It is saved in RobotState every loop, so it lives until the app
 * restarts, and Main TeleOp picks it up if it is trusted and recent.
 *
 * Pedro's PinpointLocalizer constructor calls reset() in every OpMode. With the
 * resetMode in Constants.localizerConfig (the default, RECALIBRATE_IMU) that
 * recalibrates the IMU, and RESET_AND_RECALIBRATE_IMU would zero the pose as
 * well. So the robot must be still during init, and start() always puts the
 * carried pose back instead of counting on the Pinpoint to still have it.
 *
 * Build it before waitForStart, call start() right after it, and update() once
 * per loop.
 *
 * With a Drive (Locked Drive Test), Pedro's Follower owns the Pinpoint: the pose is
 * read from and set through the Drive, and drive.update() reads the Pinpoint, so
 * update() doesn't read it a second time.
 */
final class TestPose {
    /** Exactly one of these two is set: our own localizer, or the Drive whose Follower owns it. */
    private final PinpointLocalizer localizer;
    private final Drive drive;
    private final Gamepad driver1, driver2;
    private final ElapsedTime resetTimer = new ElapsedTime();

    private Pose lastGood;
    private boolean trusted = false;
    private String source = "";
    private boolean resetting = false;
    private double resetWaitSec = 0;

    TestPose(HardwareMap hardwareMap, Gamepad driver1, Gamepad driver2) {
        localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
        drive = null;
        this.driver1 = driver1;
        this.driver2 = driver2;
    }

    /** For an OpMode that drives with Pedro's Follower: the pose goes through the Drive. */
    TestPose(Drive drive, Gamepad driver1, Gamepad driver2) {
        localizer = null;
        this.drive = drive;
        this.driver1 = driver1;
        this.driver2 = driver2;
    }

    private void setPose(Pose pose) {
        if (drive != null) drive.setPose(pose);
        else localizer.setPose(pose);
    }

    private Pose readPose() {
        if (drive != null) return drive.pose();
        localizer.update();
        return localizer.pose();
    }

    /**
     * The alliance last picked in a match OpMode, else RobotState.DEFAULT_ALLIANCE (blue; it was red
     * before Dec 2026). Tests never write RobotState.alliance.
     */
    static Alliance alliance() {
        return RobotState.alliance != null ? RobotState.alliance : RobotState.DEFAULT_ALLIANCE;
    }

    /** One line for the init screen: where the pose will start from. */
    String startDescription() {
        Pose saved = RobotState.lastPose();
        if (saved == null) {
            return "Start pose: none saved, so put the robot in the NEAR_RIGHT corner or relocalize with driver 2.";
        }
        return String.format("Start pose: from the last OpMode, x %.1f  y %.1f  heading %.0f deg (%s).",
                saved.x(), saved.y(), Math.toDegrees(saved.heading()),
                RobotState.lastPoseTrusted() ? "trusted" : "not trusted");
    }

    /** Call right after waitForStart: puts the carried pose back, or a guess if there is none. */
    void start() {
        // "WasPressed" remembers presses made during init, which would relocalize on the first loop.
        driver2.resetEdgeDetection();
        Pose saved = RobotState.lastPose();
        if (saved != null) {
            lastGood = saved;
            trusted = RobotState.lastPoseTrusted();
            source = "last OpMode";
        } else {
            lastGood = Field.cornerPose(alliance(), Corner.NEAR_RIGHT);
            trusted = false;
            source = "guess, NEAR_RIGHT corner";
        }
        setPose(lastGood);
    }

    /**
     * Call right after waitForStart, instead of start(): the carried pose if it was saved
     * at most maxAgeSec ago, otherwise this relocalize corner, trusted, as if driver 2 had
     * pressed its button. So stopping and starting again keeps the pose.
     */
    void startOr(Corner corner, double maxAgeSec) {
        driver2.resetEdgeDetection();
        Pose saved = RobotState.lastPose();
        if (saved != null && RobotState.lastPoseAgeSec() <= maxAgeSec) {
            lastGood = saved;
            trusted = RobotState.lastPoseTrusted();
            source = "last OpMode";
        } else {
            lastGood = Field.cornerPose(alliance(), corner);
            trusted = true;
            source = "no recent pose, so the " + corner + " corner";
        }
        setPose(lastGood);
    }

    /** One line for the init screen, for startOr(corner, maxAgeSec). */
    String startOrDescription(Corner corner, double maxAgeSec) {
        Pose saved = RobotState.lastPose();
        if (saved != null && RobotState.lastPoseAgeSec() <= maxAgeSec) return startDescription();
        return "Start pose: no pose from the last " + Math.round(maxAgeSec) + " s, so the " + corner
                + " corner (driver 2's relocalize spot), trusted. Put the robot there now.";
    }

    /** Call once per loop. The pose this loop: NaN if the Pinpoint reads NaN, never the zeros of a reset. */
    Pose update() {
        relocalizeButtons();

        if (resetting && resetTimer.seconds() >= resetWaitSec) {
            setPose(lastGood);
            resetting = false;
        }

        Pose pose = readPose();
        // Mid-reset it reads zeros, which must not reach the turret or RobotState.
        if (resetting) return lastGood;
        if (!isNaN(pose)) {
            lastGood = pose;
            RobotState.savePose(pose, trusted);
        }
        return pose;
    }

    /** Zeroes the Pinpoint and recalibrates its IMU, robot still. The pose comes back after waitSec. */
    void resetPinpoint(GoBildaPinpointDriver pinpoint, double waitSec) {
        pinpoint.resetPosAndIMU();
        resetTimer.reset();
        resetWaitSec = waitSec;
        resetting = true;
    }

    boolean resetting() {
        return resetting;
    }

    void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Alliance", alliance());
        telemetry.addData("Pose from", "%s, %s. Driver 2: D-pad down/up, Cross, Triangle = corners; D-pad left, Circle = heading",
                source, trusted ? "trusted" : "NOT trusted");
    }

    /** Main TeleOp's map: left hand = left side, right hand = right side (see MainTeleOp.driverTwo). */
    private void relocalizeButtons() {
        if (driver2.dpadDownWasPressed()) toCorner(Corner.NEAR_LEFT);
        if (driver2.dpadUpWasPressed()) toCorner(Corner.FAR_LEFT);
        if (driver2.dpadLeftWasPressed()) toWallHeading(true);
        if (driver2.crossWasPressed()) toCorner(Corner.NEAR_RIGHT);
        if (driver2.triangleWasPressed()) toCorner(Corner.FAR_RIGHT);
        if (driver2.circleWasPressed()) toWallHeading(false);
    }

    private void toCorner(Corner corner) {
        relocalized(Field.cornerPose(alliance(), corner), true, "relocalized " + corner);
    }

    /** Heading only: x, y and trust stay, like Robot.relocalizeHeading. Refused while the pose is NaN. */
    private void toWallHeading(boolean leftWall) {
        Pose now = resetting ? lastGood : (drive != null ? drive.pose() : localizer.pose());
        if (isNaN(now)) return;
        relocalized(new Pose(now.x(), now.y(), Field.sideWallHeading(alliance(), leftWall)), trusted, "heading from a side wall");
    }

    private void relocalized(Pose pose, boolean nowTrusted, String from) {
        setPose(pose);
        lastGood = pose; // so a relocalize during a Pinpoint reset is the pose it comes back to
        trusted = nowTrusted;
        source = from;
        if (Feedback.RELOCALIZE_MS > 0) {
            driver1.rumble(Feedback.RELOCALIZE_STRENGTH, Feedback.RELOCALIZE_STRENGTH, Feedback.RELOCALIZE_MS);
            driver2.rumble(Feedback.RELOCALIZE_STRENGTH, Feedback.RELOCALIZE_STRENGTH, Feedback.RELOCALIZE_MS);
        }
    }

    private static boolean isNaN(Pose pose) {
        return Double.isNaN(pose.x()) || Double.isNaN(pose.y()) || Double.isNaN(pose.heading());
    }
}
