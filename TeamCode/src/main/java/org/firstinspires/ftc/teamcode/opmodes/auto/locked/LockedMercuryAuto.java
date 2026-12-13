package org.firstinspires.ftc.teamcode.opmodes.auto.locked;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.zenith.TeamZenithRobot;
import org.firstinspires.ftc.teamcode.zenith.ZenithAuto;
import org.horizon36596.zenith.ivy.ZenithRobot;

/**
 * Mercury Auto with a locked turret: the same auto file (autos/mercury-auto.auto.json), so any change to the
 * auto is in this one too, but the turret stays at the back and the robot turns onto each shot and
 * each look (zenith/LockedTurret). Written by hand, outside opmodes/auto/zenith/generated/, where
 * zenith deploy deletes every file it didn't write. It parks at the same park-mercury-auto waypoint,
 * and the Reset auto treats it as the auto it copies (the start pose is the same).
 */
@Autonomous(name = "* plsgivemetip auto (locked)", group = "Locked turret", preselectTeleOp = "turretcooked")
public final class LockedMercuryAuto extends ZenithAuto {
    @Override protected String autoName() { return "mercury-auto"; }
    @Override protected ZenithRobot createRobot() { return new TeamZenithRobot(); }
    @Override protected boolean turretLocked() { return true; }
}
