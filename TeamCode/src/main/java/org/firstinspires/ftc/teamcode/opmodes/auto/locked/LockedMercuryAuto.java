package org.firstinspires.ftc.teamcode.opmodes.auto.locked;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.zenith.TeamZenithRobot;
import org.firstinspires.ftc.teamcode.zenith.ZenithAuto;
import org.horizon36596.zenith.ivy.ZenithRobot;

/**
 * Mercury Auto with a locked turret: the same auto file (autos/mercury-auto.auto.json), so any change to the
 * auto is in this one too, but the turret stays at the back and the robot turns onto each shot and
 * each look (zenith/LockedTurret). Written by hand, outside opmodes/auto/zenith/generated/, where
 * zenith deploy deletes every file it didn't write. Like Mercury Auto it does
 * not park (parkGuardOn is false).
 */
@Autonomous(name = "* ghostfuckyea auto (locked)", group = "Locked turret", preselectTeleOp = "turretcooked")
public final class LockedMercuryAuto extends ZenithAuto {
    @Override protected String autoName() { return "mercury-auto"; }
    @Override protected ZenithRobot createRobot() { return new TeamZenithRobot(); }
    @Override protected boolean turretLocked() { return true; }
    /** No ParkGuard (the user's call, Dec 13 2026): after the last shot it sweeps its side until AUTO ends, and does not park. */
    @Override protected boolean parkGuardOn() { return false; }
}
