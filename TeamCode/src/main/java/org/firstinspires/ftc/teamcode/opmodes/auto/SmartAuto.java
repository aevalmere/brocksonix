package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.zenith.TeamZenithRobot;
import org.firstinspires.ftc.teamcode.zenith.ZenithAuto;
import org.horizon36596.zenith.ivy.ZenithRobot;

/**
 * Smart Auto (autos/smart-auto.auto.json), written by hand, not by zenith deploy.
 *
 * Zenith refuses smart-auto with one error, TIME_BUDGET (its optimistic time is over 30 s,
 * which the team accepts: the ParkGuard cuts the sweep). zenith deploy skips an auto with an
 * error and deletes every file in opmodes/auto/zenith/generated/ it did not write, so this
 * OpMode lives here, where deploy never looks. Deploy doesn't copy the auto file either:
 * TeamCode/src/main/assets/autos/smart-auto.auto.json is kept in step by hand
 * (AutoFilesInSyncTest fails when it isn't).
 *
 * If smart-auto ever validates with no errors, deploy writes SmartAutoAuto with the same name;
 * delete this file then (OpModeNamesTest fails while both exist).
 */
@Autonomous(name = "* soloplswork auto", group = "Generated", preselectTeleOp = "Main TeleOp")
public final class SmartAuto extends ZenithAuto {
    @Override protected String autoName() { return "smart-auto"; }
    @Override protected ZenithRobot createRobot() { return new TeamZenithRobot(); }
}
