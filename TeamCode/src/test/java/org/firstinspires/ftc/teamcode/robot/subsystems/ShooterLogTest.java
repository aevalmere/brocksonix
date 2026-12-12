package org.firstinspires.ftc.teamcode.robot.subsystems;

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

/** The shooter log's file is what tools/shooter_tune.py reads, so its format must not drift. */
public class ShooterLogTest {
    @Rule
    public TemporaryFolder folder = new TemporaryFolder();

    @Test
    public void writesSettingsHeaderAndRows() throws Exception {
        ShooterLog log = new ShooterLog(10);
        log.setSetting("KF", 0);
        log.setSetting("KV", 0.000181);
        log.setSetting("KP", 0.007);
        log.add(0, 3200, 3200, 0, 0.6, 12.5, false, false, 3);
        log.add(0.00731, 3200, 3200, 42.857, 1.0, 12.25, true, false, 4);
        log.add(0.015, 0, 0, 3100.04, -0.00004, 12.0, false, true, 1);
        File file = folder.newFile("log.csv");
        log.save(file, "Tune Test!");

        List<String> lines = Files.readAllLines(file.toPath(), Charset.forName("US-ASCII"));
        assertEquals("# KF=0.0", lines.get(0));
        assertEquals("# KV=0.000181", lines.get(1));
        assertEquals("# KP=0.007", lines.get(2));
        assertEquals("# tag=tune-test-", lines.get(3));
        assertEquals("t_s,target_rpm,sent_rpm,rpm,power,volts,feeding,open_loop,phase", lines.get(4));
        assertEquals(5 + 3, lines.size());
        assertEquals("0.0000,3200.0,3200.0,0.0,0.6000,12.500,0,0,3", lines.get(5));
        assertEquals("0.0073,3200.0,3200.0,42.9,1.0000,12.250,1,0,4", lines.get(6));
        // A tiny negative power rounds to 0 without a minus sign.
        assertEquals("0.0150,0.0,0.0,3100.0,0.0000,12.000,0,1,1", lines.get(7));
    }

    @Test
    public void stopsRecordingWhenFull() throws Exception {
        ShooterLog log = new ShooterLog(4);
        for (int i = 0; i < 4; i++) {
            assertTrue(log.add(i * 0.01, 2500, 2500, 2400, 0.5, 12, false, false, 0));
        }
        assertTrue(log.isFull());
        assertFalse(log.add(0.05, 2500, 2500, 2400, 0.5, 12, false, false, 0));
        assertEquals(4, log.size());

        File file = folder.newFile("full.csv");
        log.save(file, "full");
        List<String> lines = Files.readAllLines(file.toPath(), Charset.forName("US-ASCII"));
        assertEquals(2 + 4, lines.size());
    }

    @Test
    public void countsOnlyRowsWithTheWheelAskedToTurn() {
        ShooterLog log = new ShooterLog(10);
        log.add(0, 0, 0, 0, 0, 12, false, false, 0);
        log.add(0.01, 3000, 3000, 0, 0.5, 12, false, false, 0);
        log.add(0.02, 0, 0, 100, 0.3, 12, false, true, 1);
        assertEquals(2, log.activeRows());
        // Too few rows: skipped before it looks for the robot's folder.
        assertTrue(log.saveInBackground("tune").startsWith("not saved"));
    }

    @Test
    public void fileNameHasTimeAndCleanTag() {
        String name = ShooterLog.fileName(new Date(0), "Shooter Test");
        assertTrue(name, name.matches("shooter-\\d{8}-\\d{6}-shooter-test\\.csv"));
    }
}
