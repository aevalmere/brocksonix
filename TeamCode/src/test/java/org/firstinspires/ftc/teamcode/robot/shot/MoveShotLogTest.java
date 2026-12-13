package org.firstinspires.ftc.teamcode.robot.shot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

import java.io.File;
import java.nio.charset.Charset;
import java.nio.file.Files;
import java.util.Date;
import java.util.List;

/** The move shot log's file is what tools/sotm_tune.py reads, so its format must not drift. */
public class MoveShotLogTest {
    @Rule
    public TemporaryFolder folder = new TemporaryFolder();

    private static MoveShotLog.Row row(double t, boolean aimValid, int mark) {
        MoveShotLog.Row row = new MoveShotLog.Row();
        row.tSec = t;
        row.x = 40.123;
        row.y = -12.5;
        row.heading = 1.5708;
        row.vx = 30.04;
        row.vy = -0.004;
        row.omega = 0.25;
        row.turnPower = Double.NaN;
        row.goalX = aimValid ? 130.5 : Double.NaN;
        row.goalY = aimValid ? 120.25 : Double.NaN;
        row.aimValid = aimValid;
        row.turretCmdDeg = -45.5;
        row.turretEstDeg = -40.25;
        row.distance = aimValid ? 60.5 : Double.NaN;
        row.targetDistance = aimValid ? 62.0 : Double.NaN;
        row.launchVx = aimValid ? 30.0 : Double.NaN;
        row.launchVy = aimValid ? 0 : Double.NaN;
        row.rpmTarget = 3600;
        row.rpm = 3580.44;
        row.feeding = aimValid;
        row.shots = 7;
        row.mark = mark;
        row.forwardPower = aimValid ? 0.5 : Double.NaN;
        row.strafePower = aimValid ? -0.25 : Double.NaN;
        row.motionMissIn = aimValid ? 4.256 : Double.NaN;
        row.fireHeld = aimValid;
        return row;
    }

    @Test
    public void writesSettingsHeaderAndRows() throws Exception {
        MoveShotLog log = new MoveShotLog(10);
        log.setSetting("LEAD", true);
        log.setSetting("TURRET_LATENCY_SEC", 0.08);
        log.setSetting("SHOT_FLIGHT_TIME", new double[][]{{30.0, 0.31}, {35.0, 0.38}});
        log.setSetting("alliance", "RED");
        assertTrue(log.isEmpty());
        log.add(row(0, false, MoveShotLog.MARK_NONE));
        log.add(row(0.0123, true, MoveShotLog.MARK_AHEAD));
        assertFalse(log.isEmpty());
        File file = folder.newFile("log.csv");
        log.save(file, "Move Shot");

        List<String> lines = Files.readAllLines(file.toPath(), Charset.forName("US-ASCII"));
        assertEquals("# LEAD=true", lines.get(0));
        assertEquals("# TURRET_LATENCY_SEC=0.08", lines.get(1));
        assertEquals("# SHOT_FLIGHT_TIME=30.0:0.31;35.0:0.38", lines.get(2));
        assertEquals("# alliance=RED", lines.get(3));
        assertEquals("# tag=move-shot", lines.get(4));
        assertEquals("t_s,x,y,heading,vx,vy,omega,turn_power,goal_x,goal_y,aim_valid,turret_cmd_deg,turret_est_deg,"
                + "distance,target_distance,launch_vx,launch_vy,rpm_target,rpm,feeding,shots,mark,"
                + "forward_power,strafe_power,motion_miss,fire_held", lines.get(5));
        assertEquals(6 + 2, lines.size());
        assertEquals("0.0000,40.12,-12.50,1.5708,30.04,0.00,0.2500,nan,nan,nan,0,-45.50,-40.25,nan,nan,nan,nan,3600.0,3580.4,0,7,0,nan,nan,nan,0",
                lines.get(6));
        assertEquals("0.0123,40.12,-12.50,1.5708,30.04,0.00,0.2500,nan,130.50,120.25,1,-45.50,-40.25,60.50,62.00,30.00,0.00,3600.0,3580.4,1,7,2,0.500,-0.250,4.26,1",
                lines.get(7));
        // Every row has as many columns as the header.
        for (int i = 6; i < lines.size(); i++) assertEquals(26, lines.get(i).split(",", -1).length);
    }

    @Test
    public void stopsRecordingWhenFull() throws Exception {
        MoveShotLog log = new MoveShotLog(3);
        for (int i = 0; i < 3; i++) assertTrue(log.add(row(i * 0.01, true, MoveShotLog.MARK_NONE)));
        assertTrue(log.isFull());
        assertFalse(log.add(row(0.05, true, MoveShotLog.MARK_SCORED)));
        assertEquals(3, log.size());

        File file = folder.newFile("full.csv");
        log.save(file, "full");
        List<String> lines = Files.readAllLines(file.toPath(), Charset.forName("US-ASCII"));
        assertEquals(2 + 3, lines.size());
        // The mark made after it filled up is not in the file.
        for (int i = 2; i < lines.size(); i++) assertEquals("0", lines.get(i).split(",", -1)[21]);
    }

    @Test
    public void countsOnlyAimedRowsAndSkipsANearlyEmptyLog() {
        MoveShotLog log = new MoveShotLog(10);
        log.add(row(0, false, 0));
        log.add(row(0.01, true, 0));
        log.add(row(0.02, true, 0));
        assertEquals(2, log.aimRows());
        assertTrue(log.saveInBackground("moveshot").startsWith("not saved"));
    }

    @Test
    public void fileNameHasTimeAndCleanTag() {
        String name = MoveShotLog.fileName(new Date(0), "Move Shot");
        assertTrue(name, name.matches("moveshot-\\d{8}-\\d{6}-move-shot\\.csv"));
    }

    @Test
    public void markNamesMatchTheNumbers() {
        assertEquals("scored", MoveShotLog.MARK_NAMES[MoveShotLog.MARK_SCORED]);
        assertEquals("ahead", MoveShotLog.MARK_NAMES[MoveShotLog.MARK_AHEAD]);
        assertEquals("behind", MoveShotLog.MARK_NAMES[MoveShotLog.MARK_BEHIND]);
        assertEquals("short", MoveShotLog.MARK_NAMES[MoveShotLog.MARK_SHORT]);
        assertEquals("long", MoveShotLog.MARK_NAMES[MoveShotLog.MARK_LONG]);
        assertEquals("scrap", MoveShotLog.MARK_NAMES[MoveShotLog.MARK_SCRAP]);
    }
}
