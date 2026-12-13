package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.pedro.GuardedLocalizer;
import org.firstinspires.ftc.teamcode.util.Angles;
import org.firstinspires.ftc.teamcode.util.DriveCurve;

/**
 * Field-centric driving on top of Pedro's Follower: stick up always drives
 * away from the driver, whichever way the robot faces. When the sticks are
 * let go the robot holds its position, so a defender can't push it off a shot.
 *
 * Predictive hold (PREDICTIVE_HOLD, off for now): the moment the sticks are let go, the robot
 * locks onto the pose where it would have stopped, from Foresight's own braking
 * prediction (getBrakeDisplacement, the same one Pedro steers paths with). It stops
 * where a coasting robot would, but brakes firmly onto it from the first loop, so a
 * push during the slowdown is fought too. Off, Pedro's driveOrHold coasts until the
 * robot is under HOLD_BELOW_SPEED and locks wherever it is then.
 *
 * Driving direction is shaped as one vector (not x and y separately), so
 * diagonals stay the angle the stick points.
 *
 * Heading hold: while driving with the turn stick centered, the robot keeps the
 * heading it had when the driver stopped turning, so strafing doesn't twist it and
 * a bump doesn't turn it. The heading is taken once the robot has nearly stopped
 * turning (HOLD_HEADING_BELOW_DEG_PER_SEC), so a fast spin isn't pulled back to
 * where the stick was let go. Touching the turn stick drops it at once.
 */
@Configurable
public class Drive {
    public static double STICK_DEADBAND = 0.05;
    public static double DRIVE_CUBIC = 0.6;
    public static double TURN_CUBIC = 0.7;
    // TODO(2): Drive around and let go. If holding feels jumpy, set false.
    public static boolean HOLD_WHEN_STOPPED = true;
    // TODO(2): Drive around and let go. Raise if it rolls on before holding; lower if the hold feels jumpy.
    /** Holding starts once the robot has slowed below this (inches/second). */
    public static double HOLD_BELOW_SPEED = 4;
    // TODO(10): Off: on the robot (Dec 2026) it lurched back and into walls, since Foresight's brake numbers predict the stop wrong (the two tunes' strafe linear brake differ 0.093 vs 0.051). Try it again only after a Line test stops cleanly with no drive-back.
    /** Let go of the sticks: lock at once onto where the robot would stop (Foresight's braking prediction). */
    public static boolean PREDICTIVE_HOLD = false;
    /** The predicted stop is never put farther than this from the robot, inches, in case a bad velocity reading predicts a long way. */
    public static double MAX_PREDICTED_STOP_IN = 24;

    public static boolean HOLD_HEADING = true;
    // TODO(12): Strafe with the turn stick centered. Raise until the heading stays put; lower if it wobbles.
    /** Heading hold: turn power per radian of heading error. */
    public static double HEADING_KP = 1.5;
    // TODO(12): Raise if the heading hold overshoots and swings back; lower if it feels sluggish.
    /** Heading hold: turn power taken off per radian/second the robot is already turning. */
    public static double HEADING_KD = 0.1;
    /** Heading hold never turns harder than this. */
    public static double HEADING_MAX_POWER = 0.5;
    // TODO(12): Spin fast and let go of the turn stick. Lower if it snaps back toward where you let go.
    /** The heading to hold is taken once the robot turns slower than this, degrees/second. */
    public static double HOLD_HEADING_BELOW_DEG_PER_SEC = 30;

    private final Follower follower;
    /**
     * The robot-centric powers drive() sent since the last update(): zero while holding, null
     * when drive() wasn't called (auto). Robot's turn prediction reads it; update() clears it.
     */
    private DrivePowers manualPowers = null;
    /** The heading being held, radians, or NaN when not holding one. */
    private double heldHeading = Double.NaN;

    public Drive(Follower follower) {
        this.follower = follower;
    }

    /**
     * Raw stick values from the driver's point of view, each -1 to 1.
     *
     * @param away     positive drives away from the driver
     * @param left     positive drives to the driver's left
     * @param turnLeft positive turns counter-clockwise
     */
    public void drive(double away, double left, double turnLeft, Alliance alliance) {
        boolean driverInput = Math.hypot(away, left) > STICK_DEADBAND || Math.abs(turnLeft) > STICK_DEADBAND;
        if (!driverInput && HOLD_WHEN_STOPPED) {
            if (!PREDICTIVE_HOLD) {
                ManualDrive.driveOrHold(follower, DrivePowers.zero(), STICK_DEADBAND, HOLD_BELOW_SPEED);
            } else if (!follower.holding()) {
                follower.hold(predictedStop());
            }
            manualPowers = DrivePowers.zero();
            // The pose hold keeps the heading; a new one is taken when driving starts again.
            heldHeading = Double.NaN;
            return;
        }

        double stretch = stretch(away, left);
        DrivePowers fromDriver = new DrivePowers(
                away * stretch,
                left * stretch,
                turnPower(turnLeft));
        manualPowers = driverToField(fromDriver, pose().heading(), alliance);
        follower.manual(manualPowers);
    }

    /**
     * Like drive(), but the caller works out the turn (the turretcooked TeleOp's aim lock): turnPower
     * is used as it is (positive turns counter-clockwise, clipped to -1..1), with no stick curve and
     * no heading hold. The pose hold is off too, since the robot may still have to turn with the
     * sticks let go.
     */
    public void driveTurning(double away, double left, double turnPower, Alliance alliance) {
        // drive() takes a new heading to hold when the caller goes back to it.
        heldHeading = Double.NaN;
        double stretch = stretch(away, left);
        double turn = Double.isNaN(turnPower) ? 0 : Math.max(-1, Math.min(1, turnPower));
        manualPowers = driverToField(new DrivePowers(away * stretch, left * stretch, turn), pose().heading(), alliance);
        follower.manual(manualPowers);
    }

    /** What to multiply both drive sticks by, so the stick's length gets the curve and its direction stays. */
    private static double stretch(double away, double left) {
        double speed = Math.min(Math.hypot(away, left), 1);
        double shapedSpeed = DriveCurve.shape(speed, STICK_DEADBAND, DRIVE_CUBIC);
        return speed > 0 ? shapedSpeed / speed : 0;
    }

    /**
     * Where the robot would come to a stop if it braked now: Foresight's braking prediction
     * added to the pose, no farther than MAX_PREDICTED_STOP_IN. The pose itself if there is
     * no Foresight or the prediction is NaN.
     */
    private Pose predictedStop() {
        Pose pose = pose();
        if (!(follower.algorithm() instanceof Foresight)) return pose;
        Pose brake = ((Foresight) follower.algorithm()).getBrakeDisplacement(follower.twist(), pose.heading());
        return limitStop(pose, pose.plus(brake), MAX_PREDICTED_STOP_IN);
    }

    /** stop, moved back toward pose so it is at most maxIn away. pose itself if stop has a NaN. */
    static Pose limitStop(Pose pose, Pose stop, double maxIn) {
        if (Double.isNaN(stop.x()) || Double.isNaN(stop.y()) || Double.isNaN(stop.heading())) return pose;
        double dx = stop.x() - pose.x();
        double dy = stop.y() - pose.y();
        double distance = Math.hypot(dx, dy);
        if (distance <= maxIn) return stop;
        double scale = maxIn / distance;
        return new Pose(pose.x() + dx * scale, pose.y() + dy * scale, stop.heading());
    }

    /** The driver's turn, or the heading hold's turn while the turn stick is centered. */
    private double turnPower(double turnLeft) {
        if (!HOLD_HEADING || Math.abs(turnLeft) > STICK_DEADBAND) {
            heldHeading = Double.NaN;
            return DriveCurve.shape(turnLeft, STICK_DEADBAND, TURN_CUBIC);
        }
        double heading = pose().heading();
        double turnRate = velocity().omega;
        if (Double.isNaN(heading) || Double.isNaN(turnRate)) {
            heldHeading = Double.NaN;
            return 0;
        }
        if (Double.isNaN(heldHeading)) {
            if (Math.abs(Math.toDegrees(turnRate)) > HOLD_HEADING_BELOW_DEG_PER_SEC) return 0;
            heldHeading = heading;
        }
        return headingHoldTurn(heldHeading, heading, turnRate);
    }

    /**
     * Turn power (positive turns counter-clockwise) that brings the robot from heading to
     * target the short way round, damped by how fast it already turns. Radians, radians/second.
     */
    public static double headingHoldTurn(double target, double heading, double turnRate) {
        double error = Angles.wrapRadians(target - heading);
        double power = HEADING_KP * error - HEADING_KD * turnRate;
        return Math.max(-HEADING_MAX_POWER, Math.min(HEADING_MAX_POWER, power));
    }

    /** The heading the hold keeps, radians, or NaN when it isn't holding one. */
    public double heldHeading() {
        return heldHeading;
    }

    /** What drive() sent since the last update(), robot-centric: zero while holding, null without a drive() call (auto). */
    public DrivePowers manualPowers() {
        return manualPowers;
    }

    /**
     * Turns driver-view powers (away, left, turn left) into the robot-centric
     * powers Pedro drives with; turn is unchanged. Drive Test's field-centric
     * mode uses this too.
     */
    public static DrivePowers driverToField(DrivePowers fromDriver, double headingRad, Alliance alliance) {
        // Pedro rotates by -(heading + offset), so offset = -driverHeading first turns the driver's view into the field's.
        return ManualDrive.fieldCentric(fromDriver, headingRad, -alliance.driverHeading());
    }

    public void setPose(Pose pose) {
        follower.setPose(pose);
        // A relocalize can change the heading, so the held one is out of date.
        heldHeading = Double.NaN;
        // Re-hold at the new pose, or the follower drives back to the old hold target.
        if (follower.holding()) follower.hold(pose);
    }

    public void update() {
        follower.update();
        manualPowers = null;
    }

    /** Stops following or holding. Any Foresight setting the current path changed (like a speed limit) is put back. */
    public void stop() {
        follower.stop();
    }

    public Pose pose() {
        return follower.pose();
    }

    /** Field-frame velocity: inches/second and radians/second. */
    public Velocity velocity() {
        return follower.velocity();
    }

    public Follower follower() {
        return follower;
    }

    public void addTelemetry(Telemetry telemetry) {
        Pose pose = pose();
        telemetry.addData("Pose", "x %.1f  y %.1f  h %.1f°", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Follower mode", follower.mode());
        telemetry.addData("Heading hold", !HOLD_HEADING ? "off"
                : Double.isNaN(heldHeading) ? "not holding" : String.format("%.1f°", Math.toDegrees(heldHeading)));
        if (follower.localizer instanceof GuardedLocalizer) {
            int dropped = ((GuardedLocalizer) follower.localizer).rejectedFrames();
            // TUNING_GUIDE step 2: more than a few means checking the Pinpoint's I2C cable and port.
            if (dropped > 0) telemetry.addLine("Pinpoint: " + dropped + " bad frames dropped");
        }
    }
}
