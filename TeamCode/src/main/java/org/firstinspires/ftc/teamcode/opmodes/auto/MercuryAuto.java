package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.zenith.TeamZenithRobot;
import org.firstinspires.ftc.teamcode.zenith.ZenithAuto;
import org.horizon36596.zenith.ivy.ZenithRobot;

/**
 * Mercury Auto (autos/mercury-auto.auto.json), written by hand, not by zenith deploy, for the
 * same reason as SmartAuto: Zenith gives it one error, TIME_BUDGET (its optimistic time, 31.7 s,
 * is over 30 s because the start wait counts in full; the ParkGuard cuts the end), and zenith
 * deploy skips an auto with an error and deletes every file in opmodes/auto/zenith/generated/ it
 * did not write. The asset copy (TeamCode/src/main/assets/autos/mercury-auto.auto.json) is kept
 * in step by hand.
 *
 * If mercury-auto ever validates with no errors, deploy writes MercuryAutoAuto with the same
 * name; delete this file then.
 */
@Autonomous(name = "* ghostfuckyea auto", group = "Generated", preselectTeleOp = "Main TeleOp")
public final class MercuryAuto extends ZenithAuto {
    @Override protected String autoName() { return "mercury-auto"; }
    @Override protected ZenithRobot createRobot() { return new TeamZenithRobot(); }
    /** No ParkGuard (the user's call, Dec 13 2026): after the last shot it sweeps its side until AUTO ends, and does not park. */
    @Override protected boolean parkGuardOn() { return false; }
}
