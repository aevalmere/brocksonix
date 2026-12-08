package org.firstinspires.ftc.teamcode.sim;

import java.util.ArrayList;
import java.util.List;

/**
 * The storage rail and the POLLEN on it (ROBOT.md, "Ball path and storage").
 *
 * Each ball is the position of its center, in inches along the rail from the front of
 * slot 1: 0 is the front of slot 1, positive is back toward the intake, negative is
 * past slot 1 on the way to the wheel. Slot 1 is centered at half a ball, slot 2 one
 * ball behind it, and so on to slot 4. transfer2 (the gate) moves the balls past the
 * slot 1 center, the transfer motor the rest of slots 1-2, the intake motor the ones
 * further back. Balls never overlap: a ball that is pushed or blocked moves the ones
 * touching it. While transfer2 doesn't run forward it holds the front ball at slot 1
 * (and a ball already past slot 1 goes where transfer2 moves it, back toward slot 1
 * when it runs backward). Running forward, it carries the ball to the wheel, which
 * launches it once the wheel is fast enough. A ball pushed out past slot 4 falls out
 * of the intake.
 *
 * The three beams sit on the slot 1, slot 3 and slot 4 centers, as on the robot (no slot 2 beam).
 */
final class RailPlant {
    /** SPEC: a POLLEN ball, about 2.8 in. across (ROBOT.md). */
    static final double BALL = 2.8;
    // TODO(3): Film the rail feeding balls at full power and measure how fast a ball moves along it, in/s.
    /** PLACEHOLDER: ball speed along the rail at full motor speed, in/s (the wheels slip, so far under their surface speed). */
    static final double BALL_SPEED = 40;
    // TODO(6): Measure from the front of slot 1 to where the wheel first grabs a ball, in.
    /** PLACEHOLDER: how far past the front of slot 1 a ball's center goes before the wheel takes it. */
    static final double SLOT_1_TO_WHEEL = 2.0;
    /** Where the transfer's wheels end and the intake's begin: between slot 2 and slot 3. */
    static final double TRANSFER_END = 2 * BALL;
    /** Past the slot 4 center by a whole ball, a ball has left the rail out the intake end. */
    static final double INTAKE_END = 4.5 * BALL;
    /** A beam reads blocked while a ball's center is within this of it: the beam is thinner than the ball. */
    static final double BEAM_REACH = 0.4 * BALL;

    static final double SLOT_1 = 0.5 * BALL, SLOT_3 = 2.5 * BALL, SLOT_4 = 3.5 * BALL;

    /** Ball centers, front (nearest the wheel) first. */
    private final List<Double> balls = new ArrayList<>();
    private int launched = 0;
    private int spilled = 0;

    /** Fills slots 1 to count, touching each other, as a preload sits. */
    void load(int count) {
        balls.clear();
        for (int i = 0; i < count; i++) balls.add(SLOT_1 + i * BALL);
    }

    /**
     * One tick.
     * @param gateSpeed     how fast transfer2 moves balls toward the wheel, in/s (negative: away)
     * @param transferSpeed the same for the transfer
     * @param intakeSpeed   the same for the intake's part of the rail
     * @param wheelCanLaunch the wheel is fast enough to throw a ball that reaches it
     * @return how many balls the wheel launched this tick
     */
    int update(double dt, double gateSpeed, double transferSpeed, double intakeSpeed, boolean wheelCanLaunch) {
        boolean gateFeeding = gateSpeed > 0;
        // Where each ball would go on its own, then front to back so none passes slot 1
        // (transfer2 not feeding), the wheel (not launching yet) or the ball ahead of it.
        double ahead = Double.NEGATIVE_INFINITY;
        for (int i = 0; i < balls.size(); i++) {
            double s = balls.get(i);
            double speed = s < SLOT_1 - 1e-9 ? gateSpeed : s < TRANSFER_END ? transferSpeed : intakeSpeed;
            double moved = s - speed * dt;
            // transfer2 running backward brings a ball past slot 1 back to it, no further.
            if (!gateFeeding && s < SLOT_1 - 1e-9) moved = Math.min(moved, SLOT_1);
            if (!gateFeeding && s >= SLOT_1 - 1e-9) moved = Math.max(moved, SLOT_1);
            moved = Math.max(moved, -SLOT_1_TO_WHEEL);
            moved = Math.max(moved, ahead + BALL);
            balls.set(i, moved);
            ahead = moved;
        }

        int launchedNow = 0;
        while (!balls.isEmpty() && wheelCanLaunch && balls.get(0) <= -SLOT_1_TO_WHEEL + 1e-9) {
            balls.remove(0);
            launchedNow++;
        }
        while (!balls.isEmpty() && balls.get(balls.size() - 1) > INTAKE_END) {
            balls.remove(balls.size() - 1);
            spilled++;
        }
        launched += launchedNow;
        return launchedNow;
    }

    boolean blocked(double beam) {
        for (double s : balls) {
            if (Math.abs(s - beam) < BEAM_REACH) return true;
        }
        return false;
    }

    /** Balls still in the robot: on the rail, or at the wheel waiting for it to spin up. */
    int held() {
        return balls.size();
    }

    int launched() {
        return launched;
    }

    int spilled() {
        return spilled;
    }
}
