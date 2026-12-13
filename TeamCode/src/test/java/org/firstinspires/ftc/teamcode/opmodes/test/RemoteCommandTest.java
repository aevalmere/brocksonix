package org.firstinspires.ftc.teamcode.opmodes.test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;
import static org.junit.Assert.fail;

import org.firstinspires.ftc.teamcode.field.Cell;
import org.firstinspires.ftc.teamcode.field.Corner;
import org.junit.Test;

/** Remote Tune's laptop commands: what is read, and what is refused with a reason. */
public class RemoteCommandTest {
    private static final double MAX = 0.6;
    private static final double MAX_SPIN = 3;

    private static RemoteCommand parse(String line) {
        String[] words = line.split(" ");
        String[] args = new String[words.length - 1];
        System.arraycopy(words, 1, args, 0, args.length);
        return RemoteCommand.parse(words[0], args, MAX, MAX_SPIN);
    }

    private static String refused(String line) {
        try {
            parse(line);
        } catch (IllegalArgumentException e) {
            return e.getMessage();
        }
        fail("not refused: " + line);
        return null;
    }

    @Test
    public void driveReadsFieldInchesDegreesAndSpeed() {
        RemoteCommand c = parse("drive 40 100.5 90 0.4");
        assertEquals(RemoteCommand.Kind.DRIVE, c.kind);
        assertEquals(40, c.x, 0);
        assertEquals(100.5, c.y, 0);
        assertEquals(Math.PI / 2, c.headingRad, 1e-12);
        assertEquals(0.4, c.speed, 0);
    }

    @Test
    public void driveWithoutASpeedGetsTheLimitAndHeadingsWrap() {
        RemoteCommand c = parse("DRIVE 40 100 270");
        assertEquals(MAX, c.speed, 0);
        assertEquals(-Math.PI / 2, c.headingRad, 1e-12);
    }

    @Test
    public void badDrivesAreRefusedWithAReason() {
        assertTrue(refused("drive 40 100 0 0.9").contains("at most"));
        assertTrue(refused("drive 40 100 0 0").contains("over 0"));
        assertTrue(refused("drive 40 100 0 -0.2").contains("over 0"));
        assertTrue(refused("drive 40 NaN 0").contains("finite"));
        assertTrue(refused("drive 40 Infinity 0").contains("finite"));
        assertTrue(refused("drive 40 abc 0").contains("not a number"));
        assertTrue(refused("drive 40 100").contains("usage"));
        assertTrue(refused("drive 40 100 0 0.5 9").contains("usage"));
    }

    @Test
    public void turnHoldStopStatus() {
        assertEquals(Math.PI, Math.abs(parse("turn 180").headingRad), 1e-12);
        assertTrue(refused("turn").contains("usage"));
        assertEquals(RemoteCommand.Kind.HOLD, parse("hold").kind);
        assertEquals(RemoteCommand.Kind.STOP, parse("stop").kind);
        assertEquals(RemoteCommand.Kind.STATUS, parse("status").kind);
        assertTrue(refused("stop now").contains("nothing"));
    }

    @Test
    public void spinReadsPowerAndSeconds() {
        RemoteCommand c = parse("spin -0.7 1.5");
        assertEquals(RemoteCommand.Kind.SPIN, c.kind);
        assertEquals(-0.7, c.power, 0);
        assertEquals(1.5, c.seconds, 0);
    }

    @Test
    public void spinClipsPowerAndSeconds() {
        assertEquals(1, parse("spin 2.5 1").power, 0);
        assertEquals(-1, parse("spin -4 1").power, 0);
        assertEquals(MAX_SPIN, parse("spin 0.4 10").seconds, 0);
    }

    @Test
    public void badSpinsAreRefusedWithAReason() {
        assertTrue(refused("spin").contains("usage"));
        assertTrue(refused("spin 0.5").contains("usage"));
        assertTrue(refused("spin 0.5 1 2").contains("usage"));
        assertTrue(refused("spin fast 1").contains("not a number"));
        assertTrue(refused("spin 0.5 abc").contains("not a number"));
        assertTrue(refused("spin NaN 1").contains("finite"));
        assertTrue(refused("spin 0.5 0").contains("over 0"));
        assertTrue(refused("spin 0.5 -1").contains("over 0"));
    }

    @Test
    public void switches() {
        assertTrue(parse("intake on").on);
        assertFalse(parse("intake off").on);
        assertTrue(parse("fire ON").on);
        assertFalse(parse("fire off").on);
        assertTrue(parse("flower down").on);
        assertFalse(parse("flower up").on);
        assertTrue(refused("flower on").contains("usage"));
        assertTrue(refused("fire maybe").contains("usage"));
        assertTrue(refused("intake").contains("usage"));
    }

    @Test
    public void unknownCommandsAreRefused() {
        assertTrue(refused("teleport 1 2 3").contains("unknown command"));
    }

    @Test
    public void sticksTakeOverPastTheDeadband() {
        assertFalse(RemoteCommand.sticksMoved(0.05, -0.05, 0.1, 0.15));
        assertTrue(RemoteCommand.sticksMoved(0.12, 0.12, 0, 0.15));
        assertTrue(RemoteCommand.sticksMoved(0, 0, -0.3, 0.15));
    }

    @Test
    public void wheelVerbs() {
        RemoteCommand power = parse("wheel power 0.55");
        assertEquals(RemoteCommand.Kind.WHEEL, power.kind);
        assertEquals("power", power.word);
        assertEquals(0.55, power.value, 0);
        RemoteCommand target = parse("WHEEL TARGET 3200");
        assertEquals("target", target.word);
        assertEquals(3200, target.value, 0);
        // Not clipped by the parser: Remote Tune clips and says so.
        assertEquals(9000, parse("wheel target 9000").value, 0);
        assertEquals(-1, parse("wheel power -1").value, 0);
        assertEquals("off", parse("wheel off").word);
        assertEquals("release", parse("wheel release").word);
        assertEquals(4, parse("wheel phase 4").value, 0);
        assertEquals(0, parse("wheel phase 0").value, 0);
    }

    @Test
    public void badWheelVerbsAreRefused() {
        assertTrue(refused("wheel").contains("usage"));
        assertTrue(refused("wheel spin 3").contains("usage"));
        assertTrue(refused("wheel power").contains("usage"));
        assertTrue(refused("wheel power fast").contains("not a number"));
        assertTrue(refused("wheel target NaN").contains("finite"));
        assertTrue(refused("wheel target 3000 4000").contains("usage"));
        assertTrue(refused("wheel off now").contains("nothing"));
        assertTrue(refused("wheel release 1").contains("nothing"));
        assertTrue(refused("wheel phase 5").contains("0 to 4"));
        assertTrue(refused("wheel phase -1").contains("0 to 4"));
        assertTrue(refused("wheel phase 2.5").contains("whole"));
    }

    @Test
    public void clipMatchesShooterTunesReplies() {
        assertEquals(0.8, RemoteCommand.clip(1.2, 0.8), 0);
        assertEquals(0, RemoteCommand.clip(-3, 0.8), 0);
        assertEquals(3200, RemoteCommand.clip(3200, 4500), 0);
        assertEquals("ok power 0.8 (clipped)", RemoteCommand.clipReply("power", 1.2, 0.8));
        assertEquals("ok power 0.5", RemoteCommand.clipReply("power", 0.5, 0.5));
        assertEquals("ok target 3200.0", RemoteCommand.clipReply("target", 3200, 3200));
        assertEquals("ok target 4500.0 (clipped)", RemoteCommand.clipReply("target", 5000, 4500));
    }

    @Test
    public void trimVerbs() {
        RemoteCommand rpm = parse("trim rpm -40");
        assertEquals(RemoteCommand.Kind.TRIM, rpm.kind);
        assertEquals("rpm", rpm.word);
        assertEquals(-40, rpm.value, 0);
        assertEquals("turret", parse("trim TURRET 1.5").word);
        assertEquals(1.5, parse("trim turret 1.5").value, 0);
        assertEquals("reset", parse("trim reset").word);
        assertTrue(refused("trim").contains("usage"));
        assertTrue(refused("trim rpm").contains("usage"));
        assertTrue(refused("trim hood 3").contains("usage"));
        assertTrue(refused("trim rpm lots").contains("not a number"));
        assertTrue(refused("trim reset 0").contains("nothing"));
    }

    @Test
    public void markTakesOneToSix() {
        assertEquals(RemoteCommand.Kind.MARK, parse("mark 1").kind);
        assertEquals(6, parse("mark 6").value, 0);
        assertTrue(refused("mark 0").contains("1 to 6"));
        assertTrue(refused("mark 7").contains("1 to 6"));
        assertTrue(refused("mark 2.5").contains("whole"));
        assertTrue(refused("mark").contains("usage"));
        assertTrue(refused("mark short").contains("not a number"));
    }

    @Test
    public void newSwitches() {
        assertTrue(parse("zonefire on").on);
        assertFalse(parse("zonefire off").on);
        assertTrue(parse("unjam ON").on);
        assertFalse(parse("unjam off").on);
        assertTrue(parse("wheeloff on").on);
        assertFalse(parse("wheeloff off").on);
        assertTrue(refused("zonefire").contains("usage"));
        assertTrue(refused("unjam maybe").contains("usage"));
        assertTrue(refused("wheeloff 1").contains("usage"));
        assertEquals(RemoteCommand.Kind.CANCEL, parse("cancel").kind);
        assertTrue(refused("cancel all").contains("nothing"));
    }

    @Test
    public void upCell() {
        assertEquals(Cell.FAR, parse("upcell far").cell);
        assertEquals(Cell.AUDIENCE, parse("upcell AUDIENCE").cell);
        RemoteCommand none = parse("upcell none");
        assertEquals(RemoteCommand.Kind.UPCELL, none.kind);
        assertNull(none.cell);
        assertEquals("none", none.word);
        assertTrue(refused("upcell near").contains("usage"));
        assertTrue(refused("upcell").contains("usage"));
    }

    @Test
    public void relocalizeTakesCornerNames() {
        assertEquals(Corner.NEAR_RIGHT, parse("relocalize NEAR_RIGHT").corner);
        assertEquals(Corner.FAR_LEFT, parse("relocalize far_left").corner);
        for (Corner corner : Corner.values()) assertEquals(corner, parse("relocalize " + corner.name()).corner);
        assertTrue(refused("relocalize middle").contains("usage"));
        assertTrue(refused("relocalize").contains("usage"));
        assertTrue(refused("relocalize NEAR_LEFT now").contains("usage"));
    }

    @Test
    public void aimFrom() {
        RemoteCommand c = parse("aimfrom 30 40 90");
        assertEquals(RemoteCommand.Kind.AIMFROM, c.kind);
        assertEquals(30, c.x, 0);
        assertEquals(40, c.y, 0);
        assertEquals(Math.PI / 2, c.headingRad, 1e-12);
        assertNull(c.word);
        assertEquals("off", parse("aimfrom OFF").word);
        assertTrue(refused("aimfrom 30 40").contains("usage"));
        assertTrue(refused("aimfrom on").contains("usage"));
        assertTrue(refused("aimfrom 30 NaN 0").contains("finite"));
    }

    @Test
    public void runReadsAutosNamedCommands() {
        RemoteCommand shoot = parse("run shootAll");
        assertEquals(RemoteCommand.Kind.RUN, shoot.kind);
        assertEquals("shootAll", shoot.word);
        assertEquals(RemoteCommand.DEFAULT_TASK_SEC, shoot.seconds, 0);
        assertTrue(shoot.params.isEmpty());
        // Any case in, the auto file's spelling out.
        assertEquals("shootAllWithRetry", parse("run SHOOTALLWITHRETRY").word);
        for (String name : new String[]{"shoot", "shootPreload", "shootContinuous", "flowerDown", "flowerUp"}) {
            assertEquals(name, parse("run " + name).word);
        }

        RemoteCommand back = parse("run backUp inches=4.5 headingDeg=180 timeoutMs=1500 timeout=4");
        assertEquals("backUp", back.word);
        assertEquals(4.5, back.param("inches"), 0);
        assertEquals(180, back.param("headingDeg"), 0);
        assertEquals(1500, back.param("timeoutMs"), 0);
        assertEquals(4, back.seconds, 0);
        assertEquals(3, back.params.size());

        assertEquals(800, parse("run waitUntilFull timeoutMs=800").param("timeoutMs"), 0);
        assertEquals(200, parse("run unjam MS=200").param("ms"), 0);
        assertEquals(1000, parse("run settle timeoutMs=1000").param("timeoutMs"), 0);
        // The time limit is cut to the most allowed.
        assertEquals(RemoteCommand.MAX_TASK_SEC, parse("run shoot timeout=999").seconds, 0);
    }

    @Test
    public void badRunsAreRefusedWithAReason() {
        assertTrue(refused("run").contains("usage"));
        assertTrue(refused("run teleport").contains("can't run"));
        assertTrue(refused("run waitUntilFull").contains("needs timeoutMs"));
        assertTrue(refused("run backUp inches=4 headingDeg=180").contains("needs timeoutMs"));
        assertTrue(refused("run shoot speed=3").contains("not speed"));
        assertTrue(refused("run unjam ms=200 ms=300").contains("twice"));
        assertTrue(refused("run unjam 200").contains("key=value"));
        assertTrue(refused("run unjam =200").contains("key=value"));
        assertTrue(refused("run unjam ms=lots").contains("not a number"));
        assertTrue(refused("run unjam ms=NaN").contains("finite"));
        assertTrue(refused("run shoot timeout=0").contains("over 0"));
        assertTrue(refused("run shoot timeout=-2").contains("over 0"));
    }

    @Test
    public void unknownCommandsListTheNewVerbs() {
        String reason = refused("teleport 1 2 3");
        for (String verb : new String[]{"wheel", "trim", "mark", "zonefire", "upcell", "unjam", "relocalize",
                "aimfrom", "wheeloff", "run", "cancel"}) {
            assertTrue(verb, reason.contains(verb));
        }
    }

    @Test
    public void railWordsAreRead() {
        RemoteCommand a = parse("rail transfer2 0.6");
        assertEquals(RemoteCommand.Kind.RAIL, a.kind);
        assertEquals("transfer2", a.word);
        assertEquals(0.6, a.value, 1e-9);
        assertEquals(-0.2, parse("rail intake -0.2").value, 1e-9);
        assertEquals(1500, parse("RAIL RPM 1500").value, 1e-9);
        assertEquals("off", parse("rail off").word);
        assertEquals("release", parse("rail release").word);
    }

    @Test
    public void railRefusals() {
        assertTrue(refused("rail").contains("usage"));
        assertTrue(refused("rail spin 1").contains("usage"));
        assertTrue(refused("rail transfer").contains("usage"));
        assertTrue(refused("rail rpm -5").contains("0 or more"));
        assertTrue(refused("rail off 1").contains("nothing after"));
        assertTrue(refused("rail transfer2 NaN").contains("finite"));
    }
}
