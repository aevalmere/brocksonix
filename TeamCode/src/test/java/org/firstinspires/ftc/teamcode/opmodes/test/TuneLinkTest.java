package org.firstinspires.ftc.teamcode.opmodes.test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.io.BufferedReader;
import java.io.InputStreamReader;
import java.io.OutputStreamWriter;
import java.io.Writer;
import java.net.InetAddress;
import java.net.InetSocketAddress;
import java.net.ServerSocket;
import java.net.Socket;
import java.nio.charset.Charset;
import java.util.Arrays;

/**
 * TuneLink over a real socket on this computer: the laptop's side is a plain java.net.Socket and
 * this test's thread plays the OpMode, calling update() like a loop would.
 */
public class TuneLinkTest {
    /** Stands in for a @Configurable class. */
    public static class Knobs {
        public static double GAIN = 0.007;
        public static boolean ON = false;
        public static int COUNT = 3;
        public static double[][] TABLE = {{30, 3200}, {50, 3450}};
        public static final double FIXED = 1;
        public static String NAME = "not a number";
    }

    private static final Charset UTF8 = Charset.forName("UTF-8");
    private TuneLink link;
    private Socket socket;
    private BufferedReader in;
    private Writer out;
    private String lastCommand;

    @Before
    public void connect() throws Exception {
        Knobs.GAIN = 0.007;
        Knobs.ON = false;
        Knobs.COUNT = 3;
        Knobs.TABLE = new double[][]{{30, 3200}, {50, 3450}};
        link = new TuneLink("Unit Test", InetAddress.getLoopbackAddress(), 0).register(Knobs.class).start();
        assertTrue(link.status(), link.port() > 0);
        socket = new Socket(InetAddress.getLoopbackAddress(), link.port());
        socket.setSoTimeout(2000);
        in = new BufferedReader(new InputStreamReader(socket.getInputStream(), UTF8));
        out = new OutputStreamWriter(socket.getOutputStream(), UTF8);
        // The hello comes from the link's own threads, before any loop runs.
        assertEquals("hello tunelink 1 unit-test", in.readLine());
    }

    @After
    public void closeAll() throws Exception {
        socket.close();
        link.close();
    }

    /** Sends one line and runs loops until the reply comes back. Stream lines on the way are skipped, as the laptop's tool does. */
    private String request(String line) throws Exception {
        out.write(line + "\n");
        out.flush();
        long deadline = System.currentTimeMillis() + 2000;
        while (System.currentTimeMillis() < deadline) {
            link.update();
            if (in.ready()) {
                String reply = in.readLine();
                if (!reply.startsWith("d ")) return reply;
                continue;
            }
            Thread.sleep(2);
        }
        throw new AssertionError("no reply to " + line);
    }

    @Test
    public void getsAndSetsNumbersBooleansAndTableCells() throws Exception {
        assertEquals("ok Knobs.GAIN=0.007", request("get Knobs.GAIN"));
        assertEquals("ok Knobs.GAIN=0.0021", request("set Knobs.GAIN 0.0021"));
        assertEquals(0.0021, Knobs.GAIN, 0);
        assertEquals("ok Knobs.ON=true", request("set Knobs.ON true"));
        assertTrue(Knobs.ON);
        assertEquals("ok Knobs.COUNT=7", request("set Knobs.COUNT 7"));
        assertEquals(7, Knobs.COUNT);
        assertEquals("ok Knobs.TABLE[1][1]=3500.0", request("set Knobs.TABLE[1][1] 3500"));
        assertEquals(3500, Knobs.TABLE[1][1], 0);
        assertEquals("ok Knobs.TABLE=[[30.0,3200.0],[50.0,3500.0]]", request("get Knobs.TABLE"));
        String list = request("list Knobs");
        assertTrue(list, list.startsWith("ok Knobs "));
        assertTrue(list, list.contains(" GAIN=0.0021") && list.contains(" ON=true") && list.contains(" COUNT=7"));
        assertFalse("final and String fields stay out of the list: " + list, list.contains("FIXED") || list.contains("NAME"));
    }

    @Test
    public void refusesWhatItMayNotTouch() throws Exception {
        assertTrue(request("get Knobs.NOPE").startsWith("err unknown field"));
        assertTrue(request("get Shooter.KP").startsWith("err unknown class"));
        assertTrue(request("set Knobs.FIXED 2").startsWith("err"));
        assertTrue(request("set Knobs.NAME x").startsWith("err"));
        assertTrue(request("set Knobs.GAIN NaN").startsWith("err"));
        assertTrue(request("set Knobs.GAIN Infinity").startsWith("err"));
        assertTrue(request("set Knobs.GAIN abc").startsWith("err"));
        assertTrue(request("set Knobs.TABLE[5][0] 1").startsWith("err"));
        assertTrue(request("set Knobs.ON maybe").startsWith("err"));
        assertTrue(request("fly away").startsWith("err unknown request"));
        assertEquals(0.007, Knobs.GAIN, 0);
        // A refused line still leaves the link working.
        assertTrue(request("ping").startsWith("ok pong "));
    }

    @Test
    public void streamsRowsInTheLogFormat() throws Exception {
        link.setRowSource(new TuneLink.RowSource() {
            @Override
            public void appendRow(StringBuilder line) {
                line.append("1.2500,3200.0,3200.0,3157.1,0.6123,12.480,0,0,3");
            }
        });
        String reply = request("stream on 2");
        assertEquals("ok stream on 2 t_s,target_rpm,sent_rpm,rpm,power,volts,feeding,open_loop,phase", reply);
        for (int i = 0; i < 6; i++) link.update();
        String line = in.readLine();
        assertEquals("d 1.2500,3200.0,3200.0,3157.1,0.6123,12.480,0,0,3", line);
        assertEquals(9, line.substring(2).split(",").length);
        assertEquals("ok stream off", request("stream off"));
    }

    @Test
    public void streamsASecondRowTypeAfterTheFirst() throws Exception {
        link.setRowSource(new TuneLink.RowSource() {
            @Override
            public void appendRow(StringBuilder line) {
                line.append("1.0,2.0");
            }
        });
        link.addRowSource("m", new TuneLink.RowSource() {
            @Override
            public void appendRow(StringBuilder line) {
                line.append("3.0,4.0");
            }
        });
        assertTrue(request("stream on").startsWith("ok stream on 1"));
        link.update();
        assertEquals("d 1.0,2.0", in.readLine());
        assertEquals("m 3.0,4.0", in.readLine());
        out.write("stream off\n");
        out.flush();
    }

    @Test
    public void handsCommandsToTheOpMode() throws Exception {
        assertEquals("err this OpMode takes no commands", request("cmd power 0.5"));
        link.setCommandListener(new TuneLink.CommandListener() {
            @Override
            public String onCommand(String name, String[] args) {
                lastCommand = name + " " + Arrays.toString(args);
                return name.equals("power") ? "ok power " + args[0] : null;
            }
        });
        assertEquals("ok power 0.5", request("cmd POWER 0.5"));
        assertEquals("power [0.5]", lastCommand);
        assertTrue(request("cmd fly").startsWith("err unknown command"));
        assertEquals("cmd fly", link.lastCommand());
    }

    @Test
    public void tracksTheLaptopAndTurnsAwayASecondOne() throws Exception {
        request("ping");
        assertTrue(link.isConnected());
        assertTrue(link.secondsSinceLastLine() < 1);
        Socket second = new Socket(InetAddress.getLoopbackAddress(), link.port());
        second.setSoTimeout(2000);
        BufferedReader secondIn = new BufferedReader(new InputStreamReader(second.getInputStream(), UTF8));
        assertTrue(secondIn.readLine().startsWith("err busy"));
        second.close();
        socket.close();
        long deadline = System.currentTimeMillis() + 2000;
        while (link.isConnected() && System.currentTimeMillis() < deadline) Thread.sleep(5);
        assertFalse(link.isConnected());
        assertEquals(Double.POSITIVE_INFINITY, link.secondsSinceLastLine(), 0);
    }

    @Test
    public void closeFreesThePortAndEndsTheThreads() throws Exception {
        int port = link.port();
        link.close();
        assertFalse("threads still running after close()", link.threadsAlive());
        // The laptop sees the end of the connection.
        assertNull(in.readLine());
        // The same port binds again at once, as the next OpMode's link would.
        ServerSocket again = new ServerSocket();
        again.setReuseAddress(true);
        again.bind(new InetSocketAddress(InetAddress.getLoopbackAddress(), port));
        again.close();
        TuneLink next = new TuneLink("next", InetAddress.getLoopbackAddress(), port).start();
        assertEquals(next.status(), port, next.port());
        next.close();
        assertFalse(next.threadsAlive());
    }

    @Test
    public void theLaptopReachesTheSessionClassesButNotItsOwnLimits() {
        java.util.List<String> names = new java.util.ArrayList<>();
        for (Class<?> c : TuneLink.standardClasses()) names.add(c.getSimpleName());
        for (String wanted : new String[]{"Drive", "MainTeleOp", "FlowerIntake", "RobotCommands", "TeamZenithRobot",
                "ShootingZone", "ShooterTune", "Robot", "Shooter", "ShotTables"}) {
            org.junit.Assert.assertTrue(wanted, names.contains(wanted));
        }
        org.junit.Assert.assertFalse(names.contains("RemoteTune"));
        org.junit.Assert.assertFalse(names.contains("Geofence"));
    }
}
