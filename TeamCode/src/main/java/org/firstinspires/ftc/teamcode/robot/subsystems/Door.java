package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.robot.hardware.CachedCRServo;
import org.firstinspires.ftc.teamcode.robot.hardware.CachedServo;
import org.firstinspires.ftc.teamcode.robot.hardware.HardwareNames;

/**
 * Gate between slot 1 and the shooter. Closed holds balls back, open lets them feed.
 * Two ways to drive it, picked by USE_CR (read when the Door is built: change it, then Init again):
 *
 * Positional servo (USE_CR false, what the robot runs now): the servo goes to OPEN_POSITION or
 * CLOSED_POSITION, and timers say when it is fully open (OPEN_TIME_MS) or closed (CLOSE_TIME_MS).
 *
 * CR servo on time (USE_CR true, kept for later; the configuration must then have "door" as a
 * Continuous Rotation Servo). No sensor. Every open drives into the open stop: OPEN_TIME_MS to
 * swing open, then STALL_MS more pushing against it. That stall re-zeroes the door every time,
 * so a slip never adds up. While open it keeps a light push (OPEN_HOLD_POWER). Closing runs back
 * from the stop for CLOSE_TIME_MS and stops, so closed is always measured from the stop. Between
 * the two it keeps an estimate (0 closed, 1 open) from the time it ran each way, so an open cut
 * short closes for only as long as it opened. It counts as closed at Start: start with the door
 * closed. rezero() runs it into the open stop and back (driver 2's Square in Main TeleOp); with
 * the positional servo there is nothing to re-zero, and rezero() does nothing.
 */
@Configurable
public class Door {
    /** False: positional servo (OPEN_POSITION / CLOSED_POSITION). True: CR servo on time. Read at init. */
    public static boolean USE_CR = false;

    // ---- Positional servo ----
    /** The servo was zeroed with the door open. */
    public static double OPEN_POSITION = 0.335;
    public static double CLOSED_POSITION = 0.1;

    // ---- Both ----
    /** Positional: time for the servo to swing fully open. CR: time to reach the open stop. Feeding waits for this (CR: plus STALL_MS). */
    public static double OPEN_TIME_MS = 55;
    /** Positional: time for the servo to swing fully closed. CR: time to run back from the open stop to closed. The rail waits for this after a burst. */
    public static double CLOSE_TIME_MS = 55;

    // ---- CR servo ----
    // TODO(6): Only with USE_CR: open must drive the door toward its open stop. Flip if it closes instead.
    public static boolean REVERSED = false;
    /** CR: power while opening and stalling against the open stop. */
    public static double OPEN_POWER = 1.0;
    /** CR: power while closing. */
    public static double CLOSE_POWER = 1.0;
    // TODO(6): Only with USE_CR: raise until every open ends pressed on the stop; keep it short, since feeding waits for it.
    /** CR: extra time pushing on the open stop after OPEN_TIME_MS. This is the re-zero. */
    public static double STALL_MS = 40;
    // TODO(6): Only with USE_CR: the least push that keeps the door on its open stop while balls feed. 0 if it stays there on its own.
    /** CR: push while it sits open, after the stall. */
    public static double OPEN_HOLD_POWER = 0.15;

    private static final double MAX_LOOP_MS = 50;

    private final boolean cr;
    // One of these is null, by USE_CR.
    private final CachedServo servo;
    private final CachedCRServo crServo;
    private final ElapsedTime sinceOpened = new ElapsedTime();
    private final ElapsedTime sinceClosed = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime stallTimer = new ElapsedTime();
    private boolean open = false;

    // CR only.
    private boolean rezeroing = false;
    // 0 = closed, 1 = touching the open stop.
    private double position = 0;
    // True once this open has pushed on the stop for STALL_MS.
    private boolean seated = false;
    private boolean stalling = false;
    private double power = 0;

    public Door(HardwareMap hardwareMap) {
        cr = USE_CR;
        if (cr) {
            servo = null;
            crServo = new CachedCRServo(hardwareMap.get(CRServo.class, HardwareNames.DOOR_SERVO));
        } else {
            servo = new CachedServo(hardwareMap.get(Servo.class, HardwareNames.DOOR_SERVO));
            crServo = null;
        }
    }

    public void open() {
        if (!open) sinceOpened.reset();
        open = true;
    }

    public void close() {
        if (open) sinceClosed.reset();
        open = false;
    }

    /** CR only: runs the door into the open stop and back, to re-zero it. Opens it for a moment. Does nothing with the positional servo. */
    public void rezero() {
        if (!cr) return;
        rezeroing = true;
        seated = false;
    }

    /** True while a CR re-zero runs. Always false with the positional servo. */
    public boolean isRezeroing() {
        return rezeroing;
    }

    /** True when this door can be re-zeroed (CR). */
    public boolean canRezero() {
        return cr;
    }

    /** Fully open. Feeding waits for this. */
    public boolean isFullyOpen() {
        if (!cr) return open && sinceOpened.milliseconds() >= OPEN_TIME_MS;
        return open && !rezeroing && seated;
    }

    /** Fully closed. The rail waits for this after a burst. */
    public boolean isFullyClosed() {
        if (!cr) return !open && sinceClosed.milliseconds() >= CLOSE_TIME_MS;
        return !open && !rezeroing && position <= 0;
    }

    /** Writes the servo (CR: moves the estimate too). Call it once per loop. */
    public void update() {
        if (!cr) {
            servo.setPosition(open ? OPEN_POSITION : CLOSED_POSITION);
            return;
        }
        // A slow loop (or the first one, after init) counts as at most MAX_LOOP_MS, so the
        // estimate never runs ahead of the door.
        double dt = Math.min(loopTimer.milliseconds(), MAX_LOOP_MS);
        loopTimer.reset();

        if (open || rezeroing) {
            if (position < 1) {
                position = Math.min(1, position + dt / Math.max(OPEN_TIME_MS, 1));
                stalling = false;
                power = OPEN_POWER;
            } else if (!seated) {
                // At the stop by the clock: keep pushing for STALL_MS, so it really is there.
                if (!stalling) {
                    stalling = true;
                    stallTimer.reset();
                }
                power = OPEN_POWER;
                if (stallTimer.milliseconds() >= STALL_MS) {
                    seated = true;
                    // A rezero is done once it is seated: it closes from here (unless open() is held).
                    rezeroing = false;
                }
            } else {
                power = OPEN_HOLD_POWER;
            }
        } else {
            seated = false;
            stalling = false;
            if (position > 0) {
                position = Math.max(0, position - dt / Math.max(CLOSE_TIME_MS, 1));
                power = -CLOSE_POWER;
            } else {
                power = 0;
            }
        }
        power = Range.clip(power, -1, 1);
        crServo.setPower(REVERSED ? -power : power);
    }

    public void addTelemetry(Telemetry telemetry) {
        if (!cr) {
            telemetry.addData("Door", open ? (isFullyOpen() ? "open" : "opening") : (isFullyClosed() ? "closed" : "closing"));
            return;
        }
        String state;
        if (rezeroing) state = "rezeroing";
        else if (open) state = seated ? "open" : position < 1 ? "opening" : "seating on the stop";
        else state = position <= 0 ? "closed" : "closing";
        telemetry.addData("Door (CR)", "%s (%.0f%% open, power %.2f)", state, position * 100, power);
    }
}
