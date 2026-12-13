package org.firstinspires.ftc.teamcode.opmodes.test;

import org.firstinspires.ftc.teamcode.field.ShootingZone;
import org.firstinspires.ftc.teamcode.opmodes.teleop.MainTeleOp;
import org.firstinspires.ftc.teamcode.robot.FireControl;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.commands.RobotCommands;
import org.firstinspires.ftc.teamcode.robot.shot.ShotSolver;
import org.firstinspires.ftc.teamcode.robot.shot.ShotTables;
import org.firstinspires.ftc.teamcode.robot.shot.DrivePredictor;
import org.firstinspires.ftc.teamcode.robot.shot.TurnPredictor;
import org.firstinspires.ftc.teamcode.robot.subsystems.Drive;
import org.firstinspires.ftc.teamcode.robot.subsystems.FlowerIntake;
import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.robot.subsystems.ShooterLog;
import org.firstinspires.ftc.teamcode.robot.subsystems.Storage;
import org.firstinspires.ftc.teamcode.robot.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.PanelsSettings;
import org.firstinspires.ftc.teamcode.zenith.TeamZenithRobot;

import java.io.BufferedReader;
import java.io.BufferedWriter;
import java.io.IOException;
import java.io.InputStreamReader;
import java.io.OutputStreamWriter;
import java.io.Writer;
import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.net.InetAddress;
import java.net.InetSocketAddress;
import java.net.ServerSocket;
import java.net.Socket;
import java.nio.charset.Charset;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.concurrent.ArrayBlockingQueue;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * The tune link: a laptop program (tools/tune_link.py) reads and sets tuning values on a running
 * test OpMode over Wi-Fi, and watches the flywheel, with no reinstall and no typing in Panels.
 * Test OpModes only. Robot, Main TeleOp and the autos never build one: a match must not open a
 * network port, and tools like Panels are banned at events (R704.D). With
 * PanelsSettings.EVENT_BUILD true, start() refuses and the link stays off.
 *
 * Protocol, version 1. TCP port PORT (8765), one client at a time (a second one gets
 * "err busy" and is closed). Text lines in UTF-8, each ending in '\n'. Every request gets exactly
 * one reply line, in the order sent, starting with "ok" or "err". Stream lines start with a
 * one-letter prefix and a space: "d " for shooter rows, "m " for move shot rows (Remote Tune adds
 * those). A client skips prefixes it doesn't know, so old clients keep working.
 *   on connect               robot sends "hello tunelink 1 <tag>"
 *   ping                     "ok pong <loops> <last loop ms>"
 *   get Class.FIELD          "ok Class.FIELD=<value>"
 *   get Class.FIELD[i][j]    one element of a double[] or double[][] (the shot tables)
 *   set Class.FIELD <value>  sets it, then replies like get. Also Class.FIELD[i] and [i][j].
 *   list Class               "ok Class FIELD=<value> FIELD=<value> ..." (arrays as [a,b] and [[a,b],[c,d]])
 *   stream on [everyN]       from the next loop, every Nth loop sends one row per source (default N 1)
 *   stream off               stops it. A new connection starts with the stream off.
 *   cmd <name> [args...]     handed to the OpMode's CommandListener, which replies; "err" without one
 * Class is a class's simple name, looked up in a fixed list (standardClasses), never by scanning.
 * Only public static fields that are not final, of type double, float, int, long or boolean, or
 * elements of double[] and double[][], can be read or set. NaN and infinity are refused. The
 * stream row is ShooterLog.HEADER's columns (t_s,target_rpm,...,phase), the same as the log
 * file, so tools/shooter_tune.py reads a captured stream unchanged.
 *
 * Threads: one accepts connections, and each client gets a reader and a writer. They only move
 * text lines into and out of two bounded queues. Everything that reads or changes the robot runs
 * on the OpMode's thread in update(), called once per loop: values change between loops, never
 * in the middle of one, and update() never waits. When the outgoing queue is more than half full,
 * stream lines are dropped (and counted) so replies still fit; a reply or an incoming line that
 * finds its queue full is dropped and counted too.
 *
 * Use: build it, start() it in init, call update() once per loop after the subsystems' update(),
 * and close() it in a finally after the loop so the port is freed even if the OpMode crashes.
 * The server socket uses SO_REUSEADDR, so the next OpMode can bind the port again at once.
 */
public class TuneLink {
    /** Clear of the SDK's ports (8080, 8001, 8002, 5555) and Pedro's tuner page (10158). */
    public static final int PORT = 8765;
    public static final int PROTOCOL_VERSION = 1;
    /** Lines each queue holds. */
    static final int QUEUE_SIZE = 256;
    /** Incoming lines handled per loop at most, so a flood can't make one loop long. */
    static final int MAX_LINES_PER_LOOP = 20;
    /** Longer incoming lines are refused. */
    static final int MAX_LINE_CHARS = 1000;
    private static final long JOIN_MS = 300;
    private static final Pattern TARGET = Pattern.compile("([A-Za-z_][A-Za-z0-9_]*)\\.([A-Za-z_][A-Za-z0-9_]*)((?:\\[\\d+\\])*)");
    private static final Pattern INDEX = Pattern.compile("\\[(\\d+)\\]");

    /** An OpMode's own commands ("cmd <name> [args]"). Runs on the OpMode's thread; returns the whole reply line. */
    public interface CommandListener {
        String onCommand(String name, String[] args);
    }

    /** Writes one stream row (no prefix, no line end) into line. Runs on the OpMode's thread. */
    public interface RowSource {
        void appendRow(StringBuilder line);
    }

    /**
     * The classes the link can reach, by simple name. Add a @Configurable class here to tune it live.
     * Never RemoteTune or Geofence: the laptop must not change its own limits.
     */
    public static Class<?>[] standardClasses() {
        return new Class<?>[]{Shooter.class, ShotSolver.class, ShotTables.class, TurnPredictor.class, DrivePredictor.class,
                FireControl.class, Robot.class, Turret.class, Transfer.class, Intake.class, Storage.class,
                ShooterTune.class, ShooterTest.class, ContinuousTest.class,
                Drive.class, MainTeleOp.class, FlowerIntake.class, RobotCommands.class, TeamZenithRobot.class,
                ShootingZone.class};
    }

    private final String tag;
    private final InetAddress bindAddress;
    private final int requestedPort;
    private final Map<String, Class<?>> classes = new LinkedHashMap<>();
    private final ArrayBlockingQueue<String> incoming = new ArrayBlockingQueue<>(QUEUE_SIZE);
    private final ArrayBlockingQueue<String> outgoing = new ArrayBlockingQueue<>(QUEUE_SIZE);
    private final AtomicInteger dropped = new AtomicInteger();
    private final AtomicInteger connections = new AtomicInteger();
    private final StringBuilder row = new StringBuilder(128);

    private volatile ServerSocket server;
    private volatile Socket client;
    private volatile boolean closed = false;
    private volatile long lastLineNanos = 0;
    private volatile String problem = null;
    private volatile Thread acceptThread, readThread, writeThread;

    // OpMode thread only.
    private CommandListener commands;
    /** Stream row sources and their prefixes ("d", "m"), in the order they are sent each loop. */
    private final List<String> rowPrefixes = new ArrayList<>();
    private final List<RowSource> rowSources = new ArrayList<>();
    private boolean streaming = false;
    private int streamEvery = 1;
    private int seenConnection = 0;
    private long loops = 0;
    private long lastUpdateNanos = 0;
    private double loopMs = 0;
    private String lastCommand = "none";

    /** The link a test OpMode uses: PORT on every network the robot has, with standardClasses(). tag names the OpMode in the hello line. */
    public TuneLink(String tag) {
        this(tag, null, PORT);
        for (Class<?> c : standardClasses()) register(c);
    }

    /** Desktop tests: any address and port (0 picks a free one; port() says which), no classes yet. */
    TuneLink(String tag, InetAddress bindAddress, int port) {
        this.tag = ShooterLog.cleanTag(tag);
        this.bindAddress = bindAddress;
        this.requestedPort = port;
    }

    /** Makes the class reachable under its simple name. */
    public TuneLink register(Class<?> c) {
        classes.put(c.getSimpleName(), c);
        return this;
    }

    public TuneLink setCommandListener(CommandListener listener) {
        commands = listener;
        return this;
    }

    /** The shooter rows, sent as "d <row>" (ShooterLog.HEADER's columns). */
    public TuneLink setRowSource(RowSource source) {
        return addRowSource("d", source);
    }

    /**
     * Another stream row, sent as "<prefix> <row>" after the ones before it, every streamed
     * loop. A prefix used again replaces its source. Remote Tune adds "m" (MoveShotLog.HEADER's columns).
     */
    public TuneLink addRowSource(String prefix, RowSource source) {
        int i = rowPrefixes.indexOf(prefix);
        if (i >= 0) {
            rowSources.set(i, source);
        } else {
            rowPrefixes.add(prefix);
            rowSources.add(source);
        }
        return this;
    }

    /**
     * Opens the port and starts waiting for the laptop. Writes no hardware, so it is safe in
     * init. Refuses with EVENT_BUILD. A port already taken is reported in status(), not thrown.
     */
    public TuneLink start() {
        if (PanelsSettings.EVENT_BUILD) {
            problem = "off: EVENT_BUILD (no network tools at events)";
            return this;
        }
        try {
            ServerSocket socket = new ServerSocket();
            socket.setReuseAddress(true);
            socket.bind(new InetSocketAddress(bindAddress, requestedPort), 1);
            server = socket;
        } catch (IOException e) {
            problem = "off: could not open port " + requestedPort + " (" + e.getMessage() + ")";
            return this;
        }
        acceptThread = new Thread(new Runnable() {
            @Override
            public void run() {
                acceptLoop();
            }
        }, "TuneLink accept");
        acceptThread.setDaemon(true);
        acceptThread.start();
        return this;
    }

    /** The port it listens on (the real one when started with 0), or -1 when not listening. */
    public int port() {
        ServerSocket socket = server;
        return socket == null ? -1 : socket.getLocalPort();
    }

    public boolean isConnected() {
        return client != null;
    }

    /** Seconds since the laptop last sent anything (a ping counts). Infinite with no laptop. */
    public double secondsSinceLastLine() {
        if (client == null) return Double.POSITIVE_INFINITY;
        return (System.nanoTime() - lastLineNanos) / 1e9;
    }

    /** The last request handled, pings left out. */
    public String lastCommand() {
        return lastCommand;
    }

    /** One line for the Driver Station. */
    public String status() {
        if (problem != null) return problem;
        if (server == null) return "off (not started)";
        String state = client != null ? "laptop connected" : "waiting for the laptop on port " + port();
        return state + (streaming ? ", streaming" : "") + ", " + dropped.get() + " lines dropped";
    }

    /**
     * Once per loop, on the OpMode's thread: handles what the laptop sent since the last loop
     * (at most MAX_LINES_PER_LOOP), then sends this loop's stream row. Never waits.
     */
    public void update() {
        long now = System.nanoTime();
        if (lastUpdateNanos != 0) loopMs = (now - lastUpdateNanos) / 1e6;
        lastUpdateNanos = now;
        loops++;
        int connection = connections.get();
        if (connection != seenConnection) {
            seenConnection = connection;
            streaming = false;
        }
        for (int i = 0; i < MAX_LINES_PER_LOOP; i++) {
            String line = incoming.poll();
            if (line == null) break;
            send(handle(line));
        }
        if (streaming && client != null && loops % streamEvery == 0) {
            for (int i = 0; i < rowSources.size(); i++) {
                if (outgoing.size() >= QUEUE_SIZE / 2) {
                    dropped.incrementAndGet();
                    continue;
                }
                row.setLength(0);
                row.append(rowPrefixes.get(i)).append(' ');
                rowSources.get(i).appendRow(row);
                send(row.toString());
            }
        }
    }

    /**
     * Closes the port and the laptop's connection and waits briefly for the threads to end. Safe
     * to call twice, and without start(). Call it in a finally after the OpMode's loop.
     */
    public void close() {
        closed = true;
        closeQuietly(server);
        closeQuietly(client);
        join(acceptThread);
        join(readThread);
        join(writeThread);
    }

    /** Desktop tests: true while any of the link's threads still runs. */
    boolean threadsAlive() {
        return alive(acceptThread) || alive(readThread) || alive(writeThread);
    }

    // ------------------------------------------------------------ requests (OpMode thread)

    String handle(String line) {
        String text = line.trim();
        if (text.length() > MAX_LINE_CHARS) return "err line too long";
        String[] words = text.split("\\s+");
        String verb = words[0].toLowerCase(Locale.US);
        if (!verb.equals("ping")) lastCommand = text.length() > 60 ? text.substring(0, 60) + "..." : text;
        try {
            switch (verb) {
                case "ping":
                    return String.format(Locale.US, "ok pong %d %.1f", loops, loopMs);
                case "get":
                    if (words.length != 2) return "err usage: get Class.FIELD";
                    return "ok " + words[1] + "=" + read(words[1]);
                case "set":
                    if (words.length != 3) return "err usage: set Class.FIELD value";
                    write(words[1], words[2]);
                    return "ok " + words[1] + "=" + read(words[1]);
                case "list":
                    if (words.length != 2) return "err usage: list Class";
                    return list(words[1]);
                case "stream":
                    return stream(words);
                case "cmd":
                    if (words.length < 2) return "err usage: cmd name [args]";
                    if (commands == null) return "err this OpMode takes no commands";
                    String[] args = new String[words.length - 2];
                    System.arraycopy(words, 2, args, 0, args.length);
                    String reply = commands.onCommand(words[1].toLowerCase(Locale.US), args);
                    return reply == null ? "err unknown command: " + words[1] : reply;
                case "":
                    return "err empty line";
                default:
                    return "err unknown request: " + words[0] + " (ping, get, set, list, stream, cmd)";
            }
        } catch (IllegalArgumentException e) {
            // Bad names, types or numbers from the laptop. NumberFormatException is one of these.
            return "err " + e.getMessage();
        } catch (IllegalAccessException e) {
            return "err cannot reach " + e.getMessage();
        }
    }

    private String stream(String[] words) {
        if (words.length >= 2 && words[1].equalsIgnoreCase("off")) {
            streaming = false;
            return "ok stream off";
        }
        if (words.length < 2 || !words[1].equalsIgnoreCase("on")) return "err usage: stream on|off [everyN]";
        if (rowSources.isEmpty()) return "err this OpMode has no stream";
        int every = words.length >= 3 ? Integer.parseInt(words[2]) : 1;
        if (every < 1) return "err everyN must be 1 or more";
        streamEvery = every;
        streaming = true;
        return "ok stream on " + every + " " + ShooterLog.HEADER;
    }

    private String list(String className) throws IllegalAccessException {
        Class<?> c = classes.get(className);
        if (c == null) throw new IllegalArgumentException("unknown class " + className + " (known: " + classes.keySet() + ")");
        StringBuilder out = new StringBuilder("ok ").append(className);
        for (Field field : c.getFields()) {
            int mod = field.getModifiers();
            if (!Modifier.isStatic(mod) || Modifier.isFinal(mod) || !readable(field.getType())) continue;
            out.append(' ').append(field.getName()).append('=').append(format(field.get(null)));
        }
        return out.toString();
    }

    /** One value as text, for get, set and list. */
    private String read(String target) throws IllegalAccessException {
        Matcher m = matchTarget(target);
        Field field = findField(m.group(1), m.group(2));
        int[] index = indexes(m.group(3));
        Object value = field.get(null);
        if (index.length == 0) return format(value);
        return format(element(value, index, field));
    }

    /** Sets one value. Throws IllegalArgumentException, with the reason, for anything not allowed. */
    private void write(String target, String text) throws IllegalAccessException {
        Matcher m = matchTarget(target);
        Field field = findField(m.group(1), m.group(2));
        int[] index = indexes(m.group(3));
        Class<?> type = field.getType();
        if (index.length == 0) {
            if (type == double.class) field.setDouble(null, finite(text));
            else if (type == float.class) field.setFloat(null, (float) finite(text));
            else if (type == int.class) field.setInt(null, Integer.parseInt(text));
            else if (type == long.class) field.setLong(null, Long.parseLong(text));
            else if (type == boolean.class) field.setBoolean(null, bool(text));
            else throw new IllegalArgumentException(target + " is a " + type.getSimpleName() + ": only numbers and booleans can be set");
            return;
        }
        double value = finite(text);
        Object array = field.get(null);
        if (type == double[].class && index.length == 1) {
            double[] row = (double[]) array;
            checkIndex(index[0], row.length, target);
            row[index[0]] = value;
        } else if (type == double[][].class && index.length == 2) {
            double[][] table = (double[][]) array;
            checkIndex(index[0], table.length, target);
            checkIndex(index[1], table[index[0]].length, target);
            table[index[0]][index[1]] = value;
        } else {
            throw new IllegalArgumentException(target + ": indexes only for double[] ([i]) and double[][] ([i][j])");
        }
    }

    private static Matcher matchTarget(String target) {
        Matcher m = TARGET.matcher(target);
        if (!m.matches()) throw new IllegalArgumentException("bad name " + target + " (want Class.FIELD, Class.FIELD[i] or Class.FIELD[i][j])");
        return m;
    }

    private Field findField(String className, String fieldName) {
        Class<?> c = classes.get(className);
        if (c == null) throw new IllegalArgumentException("unknown class " + className + " (known: " + classes.keySet() + ")");
        Field field;
        try {
            field = c.getField(fieldName);
        } catch (NoSuchFieldException e) {
            throw new IllegalArgumentException("unknown field " + className + "." + fieldName);
        }
        int mod = field.getModifiers();
        if (!Modifier.isStatic(mod)) throw new IllegalArgumentException(className + "." + fieldName + " is not static");
        if (Modifier.isFinal(mod)) throw new IllegalArgumentException(className + "." + fieldName + " is final: change it in the code");
        if (!readable(field.getType())) throw new IllegalArgumentException(className + "." + fieldName + " is a " + field.getType().getSimpleName() + ", not a number or boolean");
        return field;
    }

    private static int[] indexes(String text) {
        Matcher m = INDEX.matcher(text);
        int count = 0;
        while (m.find()) count++;
        int[] out = new int[count];
        m.reset();
        for (int i = 0; m.find(); i++) out[i] = Integer.parseInt(m.group(1));
        return out;
    }

    private static Object element(Object array, int[] index, Field field) {
        if (array instanceof double[] && index.length == 1) {
            double[] row = (double[]) array;
            checkIndex(index[0], row.length, field.getName());
            return row[index[0]];
        }
        if (array instanceof double[][] && index.length <= 2) {
            double[][] table = (double[][]) array;
            checkIndex(index[0], table.length, field.getName());
            if (index.length == 1) return table[index[0]];
            checkIndex(index[1], table[index[0]].length, field.getName());
            return table[index[0]][index[1]];
        }
        throw new IllegalArgumentException(field.getName() + ": indexes only for double[] ([i]) and double[][] ([i][j])");
    }

    private static void checkIndex(int i, int length, String name) {
        if (i < 0 || i >= length) throw new IllegalArgumentException(name + ": index " + i + " is outside 0 to " + (length - 1));
    }

    private static boolean readable(Class<?> type) {
        return type == double.class || type == float.class || type == int.class || type == long.class
                || type == boolean.class || type == double[].class || type == double[][].class;
    }

    private static double finite(String text) {
        double value = Double.parseDouble(text);
        if (Double.isNaN(value) || Double.isInfinite(value)) throw new IllegalArgumentException("NaN and infinity are not allowed");
        return value;
    }

    private static boolean bool(String text) {
        if (text.equalsIgnoreCase("true") || text.equals("1")) return true;
        if (text.equalsIgnoreCase("false") || text.equals("0")) return false;
        throw new IllegalArgumentException("not a boolean: " + text + " (true, false, 1 or 0)");
    }

    private static String format(Object value) {
        if (value instanceof Double) return ShooterLog.plain((Double) value);
        if (value instanceof Float) return ShooterLog.plain((Float) value);
        if (value instanceof double[]) {
            double[] row = (double[]) value;
            StringBuilder out = new StringBuilder("[");
            for (int i = 0; i < row.length; i++) out.append(i > 0 ? "," : "").append(ShooterLog.plain(row[i]));
            return out.append(']').toString();
        }
        if (value instanceof double[][]) {
            double[][] table = (double[][]) value;
            StringBuilder out = new StringBuilder("[");
            for (int i = 0; i < table.length; i++) out.append(i > 0 ? "," : "").append(format(table[i]));
            return out.append(']').toString();
        }
        return String.valueOf(value);
    }

    private void send(String line) {
        if (!outgoing.offer(line)) dropped.incrementAndGet();
    }

    // ------------------------------------------------------------ socket threads (text only)

    private void acceptLoop() {
        while (!closed) {
            Socket socket;
            try {
                socket = server.accept();
            } catch (IOException e) {
                // close() closed the server socket: that is how this thread ends.
                if (!closed) problem = "off: " + e.getMessage();
                return;
            }
            if (client != null) {
                refuse(socket);
                continue;
            }
            try {
                socket.setTcpNoDelay(true);
            } catch (IOException ignored) {
                // Only a speed setting; the link works without it.
            }
            incoming.clear();
            outgoing.clear();
            lastLineNanos = System.nanoTime();
            client = socket;
            connections.incrementAndGet();
            outgoing.offer("hello tunelink " + PROTOCOL_VERSION + " " + tag);
            final Socket connected = socket;
            Thread reader = new Thread(new Runnable() {
                @Override
                public void run() {
                    readLoop(connected);
                }
            }, "TuneLink read");
            Thread writer = new Thread(new Runnable() {
                @Override
                public void run() {
                    writeLoop(connected);
                }
            }, "TuneLink write");
            reader.setDaemon(true);
            writer.setDaemon(true);
            readThread = reader;
            writeThread = writer;
            reader.start();
            writer.start();
            if (closed) closeQuietly(socket);
        }
    }

    private void readLoop(Socket socket) {
        try {
            BufferedReader in = new BufferedReader(new InputStreamReader(socket.getInputStream(), Charset.forName("UTF-8")));
            String line;
            while (!closed && (line = in.readLine()) != null) {
                lastLineNanos = System.nanoTime();
                if (!incoming.offer(line)) dropped.incrementAndGet();
            }
        } catch (IOException e) {
            // The laptop went away or close() closed the socket: either way this connection is over.
        } finally {
            endConnection(socket);
        }
    }

    private void writeLoop(Socket socket) {
        try {
            Writer out = new BufferedWriter(new OutputStreamWriter(socket.getOutputStream(), Charset.forName("UTF-8")));
            while (!closed && client == socket) {
                String line = outgoing.poll(100, TimeUnit.MILLISECONDS);
                if (line == null) continue;
                out.write(line);
                out.write('\n');
                // Send everything queued in one go, then flush once.
                if (outgoing.isEmpty()) out.flush();
            }
        } catch (IOException e) {
            // The laptop went away.
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        } finally {
            endConnection(socket);
        }
    }

    private synchronized void endConnection(Socket socket) {
        if (client == socket) client = null;
        closeQuietly(socket);
    }

    private static void refuse(Socket socket) {
        try {
            socket.getOutputStream().write("err busy: one laptop at a time\n".getBytes(Charset.forName("UTF-8")));
        } catch (IOException ignored) {
            // It is being turned away anyway.
        }
        closeQuietly(socket);
    }

    private static void closeQuietly(java.io.Closeable c) {
        if (c == null) return;
        try {
            c.close();
        } catch (IOException ignored) {
            // Closing is all that's left to do; nothing to report.
        }
    }

    private static void join(Thread thread) {
        if (thread == null) return;
        try {
            thread.join(JOIN_MS);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        }
    }

    private static boolean alive(Thread thread) {
        return thread != null && thread.isAlive();
    }
}
