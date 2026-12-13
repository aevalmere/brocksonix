package org.firstinspires.ftc.teamcode.robot.hardware;

import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Only sends a position when it changes, or when the same one has not gone out for RESEND_MS.
 * Every hardware write costs loop time.
 *
 * The repeat is there because a hub can turn its servo signals off by itself: when it restarts
 * after a dip in its supply, or when it stops hearing from the robot controller. Only a new write
 * turns a signal back on. Without the repeat, a servo that is told the same position the whole
 * time (a turret holding its aim, a flower servo) would stay without a signal while the code
 * thinks it is on.
 */
public class CachedServo {
    // The SDK itself drops a repeat of a position it sent less than 500 ms ago, so a repeat this
    // far apart really goes out: two hub commands for each servo, once a second.
    static final double RESEND_MS = 1000;

    private final Servo servo;
    private final ElapsedTime sinceWrite = new ElapsedTime();
    private double last = Double.NaN;

    public CachedServo(Servo servo) {
        this.servo = servo;
    }

    public void setPosition(double position) {
        // A NaN (a bad Panels value) is never sent: the SDK ends the OpMode on one.
        if (Double.isNaN(position)) return;
        if (position != last || msSinceWrite() >= RESEND_MS) {
            servo.setPosition(position);
            last = position;
            sinceWrite.reset();
        }
    }

    /** Milliseconds since the last position went out. Its own method, so a test can set the time. */
    double msSinceWrite() {
        return sinceWrite.milliseconds();
    }

    /**
     * The servo itself, for what this class doesn't wrap. A call through it (setDirection,
     * scaleRange, a new PWM range) changes where a position lands, so the cache is cleared:
     * the next setPosition() always goes out, even if it repeats the last one.
     */
    public Servo raw() {
        last = Double.NaN;
        return servo;
    }
}
