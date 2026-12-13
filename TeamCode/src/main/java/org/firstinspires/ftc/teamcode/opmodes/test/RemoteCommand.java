package org.firstinspires.ftc.teamcode.opmodes.test;

import org.firstinspires.ftc.teamcode.field.Cell;
import org.firstinspires.ftc.teamcode.field.Corner;
import org.firstinspires.ftc.teamcode.robot.shot.MoveShotLog;
import org.firstinspires.ftc.teamcode.robot.subsystems.ShooterLog;
import org.firstinspires.ftc.teamcode.util.Angles;

import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.Locale;
import java.util.Map;

/**
 * One laptop command for Remote Tune ("cmd &lt;name&gt; [args]" on the tune link), read and checked
 * before anything moves. Plain Java with no hardware, so the desktop tests check it.
 *
 *   drive x y headingDeg [speed]   field inches in the robot's real field frame (what the pose
 *                                  shows, not flipped for the alliance); speed 0 to the most allowed
 *   turn headingDeg                turn on the spot and hold
 *   spin power seconds             turn on the spot through the sticks' path at this turn power
 *                                  (-1 to 1, counter-clockwise positive, clipped), for at most the
 *                                  limit given to parse() (clipped), then turn 0 and hold
 *   hold                           hold where the robot is now
 *   stop                           cancel everything, drive power 0
 *   intake on|off, flower up|down, fire on|off
 *   status                         the pose, speed, shot and switches as key=value words
 *
 * The wheel, the shot and auto's commands:
 *   wheel power p                  open loop (Remote Tune clips it to 0..MAX_WHEEL_POWER: clip())
 *   wheel target rpm               closed loop (clipped to 0..MAX_WHEEL_RPM); 0 = off but still the laptop's
 *   wheel off | release            target 0 (coast) | back to Robot's own wheel logic
 *   wheel phase n                  0 to 4, the shooter log's phase column
 *   rail intake p | transfer p | transfer2 p   the rail's powers by hand (Remote Tune clips them to -MAX_RAIL_POWER..MAX_RAIL_POWER;
 *                                  toward the shooter positive); nothing fires while the laptop has the rail
 *   rail rpm r                     transfer2 closed loop at r RPM (0..MAX_RAIL_RPM), the transfer at its power
 *   rail off | release             all three 0 (still the laptop's) | back to Robot's own rail logic
 *   trim rpm v | turret deg | reset   sets a trim to exactly this value (not added); reset: both 0
 *   mark n                         1 to 6, MoveShotLog.MARK_SCORED to MARK_SCRAP
 *   zonefire on|off, unjam on|off, wheeloff on|off
 *   upcell far|audience|none       Robot.upCell (none = null)
 *   relocalize NEAR_LEFT|NEAR_RIGHT|FAR_LEFT|FAR_RIGHT   (Corner's names, any case)
 *   aimfrom x y headingDeg | aimfrom off     Robot.aimFrom, field frame as given (like drive)
 *   run name [key=value ...]       one of auto's named commands (RUN_NAMES) with its numbers
 *                                  (RUN_KEYS) and an optional timeout=seconds (default
 *                                  DEFAULT_TASK_SEC, at most MAX_TASK_SEC)
 *   cancel                         cancels the running task
 *
 * parse() throws IllegalArgumentException with the reason for anything else. Numbers must be
 * finite. Names and words are read in any case; word holds them as written here.
 */
public final class RemoteCommand {
    public enum Kind {
        DRIVE, TURN, SPIN, HOLD, STOP, INTAKE, FLOWER, FIRE, STATUS,
        WHEEL, TRIM, MARK, ZONEFIRE, UPCELL, UNJAM, RELOCALIZE, AIMFROM, WHEELOFF, RUN, CANCEL, RAIL
    }

    /** run: how long a task may take when no timeout= is given, and the most it may ask for, seconds. */
    public static final double DEFAULT_TASK_SEC = 10;
    public static final double MAX_TASK_SEC = 30;
    /** run: auto's named commands (TeamZenithRobot.registerCommands), as an auto file writes them. */
    public static final String[] RUN_NAMES = {"shoot", "shootAll", "shootAllWithRetry", "shootPreload",
            "shootContinuous", "flowerDown", "flowerUp", "waitUntilFull", "unjam", "backUp", "settle"};
    /** run: the numbers each name needs, in RUN_NAMES' order (the same keys an auto file gives). */
    private static final String[][] RUN_KEYS = {{}, {}, {}, {}, {}, {}, {}, {"timeoutMs"}, {"ms"},
            {"inches", "headingDeg", "timeoutMs"}, {"timeoutMs"}};

    public final Kind kind;
    /** DRIVE: the target, field inches and radians (wrapped). TURN: the heading only. */
    public final double x, y, headingRad;
    /** DRIVE: Foresight's maxPathSpeed for the path, over 0 and at most the limit given to parse(). */
    public final double speed;
    /** INTAKE and FIRE: on. FLOWER: down. */
    public final boolean on;
    /** SPIN: the turn power (-1 to 1, counter-clockwise positive) and how long, seconds. RUN: seconds is its time limit. */
    public final double power, seconds;
    /**
     * WHEEL: "power", "target", "off", "release" or "phase". TRIM: "rpm", "turret" or "reset".
     * RUN: the command's name as RUN_NAMES writes it. AIMFROM: "off" or null. Null for the rest.
     */
    public final String word;
    /** WHEEL power, target (as asked, not clipped) and phase; TRIM rpm and turret; MARK. NaN for the rest. */
    public final double value;
    /** RELOCALIZE: the corner. */
    public final Corner corner;
    /** UPCELL: the cell, or null for none. */
    public final Cell cell;
    /** RUN: its numbers by key (RUN_KEYS), without timeout. Empty for the rest. */
    public final Map<String, Double> params;

    private RemoteCommand(Kind kind, double x, double y, double headingRad, double speed, boolean on) {
        this(kind, x, y, headingRad, speed, on, 0, 0);
    }

    private RemoteCommand(Kind kind, double x, double y, double headingRad, double speed, boolean on,
                          double power, double seconds) {
        this(kind, x, y, headingRad, speed, on, power, seconds, null, Double.NaN, null, null,
                Collections.<String, Double>emptyMap());
    }

    /** WHEEL, TRIM and MARK: a word and a number. */
    private RemoteCommand(Kind kind, String word, double value) {
        this(kind, Double.NaN, Double.NaN, Double.NaN, 0, false, 0, 0, word, value, null, null,
                Collections.<String, Double>emptyMap());
    }

    private RemoteCommand(Kind kind, double x, double y, double headingRad, double speed, boolean on,
                          double power, double seconds, String word, double value, Corner corner, Cell cell,
                          Map<String, Double> params) {
        this.word = word;
        this.value = value;
        this.corner = corner;
        this.cell = cell;
        this.params = params;
        this.kind = kind;
        this.x = x;
        this.y = y;
        this.headingRad = headingRad;
        this.speed = speed;
        this.on = on;
        this.power = power;
        this.seconds = seconds;
    }

    /**
     * Reads one command. maxSpeed is the fastest a drive may ask for (Remote Tune's
     * MAX_REMOTE_SPEED, never above 1); a drive without a speed gets it. maxSpinSec is the
     * longest a spin may run (MAX_SPIN_SEC); a longer one is cut to it.
     */
    public static RemoteCommand parse(String name, String[] args, double maxSpeed, double maxSpinSec) {
        String verb = name == null ? "" : name.toLowerCase(Locale.US);
        switch (verb) {
            case "drive": {
                if (args.length != 3 && args.length != 4) throw new IllegalArgumentException("usage: drive x y headingDeg [speed]");
                double x = number(args[0], "x");
                double y = number(args[1], "y");
                double heading = Math.toRadians(number(args[2], "heading"));
                double speed = maxSpeed;
                if (args.length == 4) {
                    speed = number(args[3], "speed");
                    if (speed <= 0 || speed > maxSpeed) {
                        throw new IllegalArgumentException(String.format(Locale.US, "speed must be over 0 and at most %.2f", maxSpeed));
                    }
                }
                return new RemoteCommand(Kind.DRIVE, x, y, Angles.wrapRadians(heading), speed, false);
            }
            case "turn": {
                if (args.length != 1) throw new IllegalArgumentException("usage: turn headingDeg");
                double heading = Math.toRadians(number(args[0], "heading"));
                return new RemoteCommand(Kind.TURN, Double.NaN, Double.NaN, Angles.wrapRadians(heading), 0, false);
            }
            case "spin": {
                if (args.length != 2) throw new IllegalArgumentException("usage: spin power seconds");
                double power = Math.max(-1, Math.min(1, number(args[0], "power")));
                double seconds = number(args[1], "seconds");
                if (seconds <= 0) throw new IllegalArgumentException("seconds must be over 0");
                seconds = Math.min(seconds, maxSpinSec);
                return new RemoteCommand(Kind.SPIN, Double.NaN, Double.NaN, Double.NaN, 0, false, power, seconds);
            }
            case "hold":
                return noArgs(Kind.HOLD, verb, args);
            case "stop":
                return noArgs(Kind.STOP, verb, args);
            case "status":
                return noArgs(Kind.STATUS, verb, args);
            case "intake":
                return onOff(Kind.INTAKE, verb, args, "on", "off");
            case "fire":
                return onOff(Kind.FIRE, verb, args, "on", "off");
            case "flower":
                return onOff(Kind.FLOWER, verb, args, "down", "up");
            case "zonefire":
                return onOff(Kind.ZONEFIRE, verb, args, "on", "off");
            case "unjam":
                return onOff(Kind.UNJAM, verb, args, "on", "off");
            case "wheeloff":
                return onOff(Kind.WHEELOFF, verb, args, "on", "off");
            case "cancel":
                return noArgs(Kind.CANCEL, verb, args);
            case "wheel":
                return wheel(args);
            case "rail":
                return rail(args);
            case "trim":
                return trim(args);
            case "mark": {
                if (args.length != 1) throw new IllegalArgumentException("usage: mark 1..6 (1 scored, 2 ahead, 3 behind, 4 short, 5 long, 6 scrap)");
                int mark = whole(args[0], "mark");
                if (mark < MoveShotLog.MARK_SCORED || mark > MoveShotLog.MARK_SCRAP) {
                    throw new IllegalArgumentException("mark must be 1 to 6 (1 scored, 2 ahead, 3 behind, 4 short, 5 long, 6 scrap)");
                }
                return new RemoteCommand(Kind.MARK, null, mark);
            }
            case "upcell": {
                if (args.length != 1) throw new IllegalArgumentException("usage: upcell far|audience|none");
                String word = args[0].toLowerCase(Locale.US);
                Cell cell;
                if (word.equals("far")) cell = Cell.FAR;
                else if (word.equals("audience")) cell = Cell.AUDIENCE;
                else if (word.equals("none")) cell = null;
                else throw new IllegalArgumentException("usage: upcell far|audience|none");
                return new RemoteCommand(Kind.UPCELL, Double.NaN, Double.NaN, Double.NaN, 0, false, 0, 0,
                        word, Double.NaN, null, cell, Collections.<String, Double>emptyMap());
            }
            case "relocalize": {
                String usage = "usage: relocalize NEAR_LEFT|NEAR_RIGHT|FAR_LEFT|FAR_RIGHT";
                if (args.length != 1) throw new IllegalArgumentException(usage);
                Corner corner = null;
                for (Corner c : Corner.values()) {
                    if (c.name().equalsIgnoreCase(args[0])) corner = c;
                }
                if (corner == null) throw new IllegalArgumentException(usage);
                return new RemoteCommand(Kind.RELOCALIZE, Double.NaN, Double.NaN, Double.NaN, 0, false, 0, 0,
                        null, Double.NaN, corner, null, Collections.<String, Double>emptyMap());
            }
            case "aimfrom": {
                if (args.length == 1 && args[0].equalsIgnoreCase("off")) {
                    return new RemoteCommand(Kind.AIMFROM, Double.NaN, Double.NaN, Double.NaN, 0, false, 0, 0,
                            "off", Double.NaN, null, null, Collections.<String, Double>emptyMap());
                }
                if (args.length != 3) throw new IllegalArgumentException("usage: aimfrom x y headingDeg | aimfrom off");
                double x = number(args[0], "x");
                double y = number(args[1], "y");
                double heading = Math.toRadians(number(args[2], "heading"));
                return new RemoteCommand(Kind.AIMFROM, x, y, Angles.wrapRadians(heading), 0, false);
            }
            case "run":
                return run(args);
            default:
                throw new IllegalArgumentException("unknown command " + name
                        + " (drive, turn, spin, hold, stop, intake, flower, fire, status, wheel, trim, mark,"
                        + " zonefire, upcell, unjam, relocalize, aimfrom, wheeloff, run, cancel, rail)");
        }
    }

    /**
     * A wheel value clipped to 0..max, for Remote Tune's reply. clipReply gives Shooter Tune's
     * reply text: "ok power 1.0 (clipped)".
     */
    public static double clip(double asked, double max) {
        return Math.max(0, Math.min(max, asked));
    }

    public static String clipReply(String word, double asked, double clipped) {
        return "ok " + word + " " + ShooterLog.plain(clipped) + (clipped != asked ? " (clipped)" : "");
    }

    /** run: a number by its key. Throws if the command has no such key (a bug, since parse() checked them). */
    public double param(String key) {
        Double value = params.get(key);
        if (value == null) throw new IllegalStateException(word + " has no " + key);
        return value;
    }

    private static RemoteCommand wheel(String[] args) {
        String usage = "usage: wheel power p | target rpm | off | release | phase 0..4";
        if (args.length == 0) throw new IllegalArgumentException(usage);
        String word = args[0].toLowerCase(Locale.US);
        switch (word) {
            case "power":
            case "target":
                if (args.length != 2) throw new IllegalArgumentException("usage: wheel " + word + (word.equals("power") ? " p" : " rpm"));
                return new RemoteCommand(Kind.WHEEL, word, number(args[1], word));
            case "off":
            case "release":
                if (args.length != 1) throw new IllegalArgumentException("wheel " + word + " takes nothing after it");
                return new RemoteCommand(Kind.WHEEL, word, Double.NaN);
            case "phase": {
                if (args.length != 2) throw new IllegalArgumentException("usage: wheel phase 0..4");
                int phase = whole(args[1], "phase");
                if (phase < 0 || phase > 4) throw new IllegalArgumentException("phase must be 0 to 4");
                return new RemoteCommand(Kind.WHEEL, word, phase);
            }
            default:
                throw new IllegalArgumentException(usage);
        }
    }

    /** rail intake p | transfer p | transfer2 p | rpm r | off | release. Powers -1..1 (clipped by Remote Tune), rpm 0 or more. */
    private static RemoteCommand rail(String[] args) {
        String usage = "usage: rail intake p | transfer p | transfer2 p | rpm r | off | release";
        if (args.length == 0) throw new IllegalArgumentException(usage);
        String word = args[0].toLowerCase(Locale.US);
        switch (word) {
            case "intake":
            case "transfer":
            case "transfer2":
            case "rpm":
                if (args.length != 2) throw new IllegalArgumentException("usage: rail " + word + (word.equals("rpm") ? " r" : " p"));
                double value = number(args[1], word);
                if (word.equals("rpm") && value < 0) throw new IllegalArgumentException("rpm must be 0 or more");
                return new RemoteCommand(Kind.RAIL, word, value);
            case "off":
            case "release":
                if (args.length != 1) throw new IllegalArgumentException("rail " + word + " takes nothing after it");
                return new RemoteCommand(Kind.RAIL, word, Double.NaN);
            default:
                throw new IllegalArgumentException(usage);
        }
    }

    private static RemoteCommand trim(String[] args) {
        String usage = "usage: trim rpm v | trim turret deg | trim reset";
        if (args.length == 0) throw new IllegalArgumentException(usage);
        String word = args[0].toLowerCase(Locale.US);
        if (word.equals("reset")) {
            if (args.length != 1) throw new IllegalArgumentException("trim reset takes nothing after it");
            return new RemoteCommand(Kind.TRIM, word, 0);
        }
        if (!word.equals("rpm") && !word.equals("turret")) throw new IllegalArgumentException(usage);
        if (args.length != 2) throw new IllegalArgumentException(usage);
        return new RemoteCommand(Kind.TRIM, word, number(args[1], word));
    }

    private static RemoteCommand run(String[] args) {
        if (args.length == 0) {
            throw new IllegalArgumentException("usage: run name [key=value ...] [timeout=s] (" + joined(RUN_NAMES) + ")");
        }
        int which = -1;
        for (int i = 0; i < RUN_NAMES.length; i++) {
            if (RUN_NAMES[i].equalsIgnoreCase(args[0])) which = i;
        }
        if (which < 0) {
            throw new IllegalArgumentException("can't run " + args[0] + " (" + joined(RUN_NAMES) + ")");
        }
        String name = RUN_NAMES[which];
        String[] keys = RUN_KEYS[which];
        Map<String, Double> params = new LinkedHashMap<>();
        double timeout = DEFAULT_TASK_SEC;
        for (int i = 1; i < args.length; i++) {
            int equals = args[i].indexOf('=');
            if (equals <= 0) throw new IllegalArgumentException("expected key=value, got " + args[i]);
            String key = args[i].substring(0, equals);
            double value = number(args[i].substring(equals + 1), key);
            if (key.equalsIgnoreCase("timeout")) {
                if (value <= 0) throw new IllegalArgumentException("timeout must be over 0");
                timeout = Math.min(value, MAX_TASK_SEC);
                continue;
            }
            String known = null;
            for (String k : keys) {
                if (k.equalsIgnoreCase(key)) known = k;
            }
            if (known == null) {
                throw new IllegalArgumentException(name + " takes " + (keys.length == 0 ? "no numbers" : joined(keys))
                        + " (and timeout=s), not " + key);
            }
            if (params.containsKey(known)) throw new IllegalArgumentException(known + " given twice");
            params.put(known, value);
        }
        for (String k : keys) {
            if (!params.containsKey(k)) throw new IllegalArgumentException(name + " needs " + k + "=");
        }
        return new RemoteCommand(Kind.RUN, Double.NaN, Double.NaN, Double.NaN, 0, false, 0, timeout,
                name, Double.NaN, null, null, Collections.unmodifiableMap(params));
    }

    /** Driver 1 is steering: either stick past the deadband (the turn stick's x counts, its y doesn't). */
    public static boolean sticksMoved(double leftX, double leftY, double rightX, double deadband) {
        return Math.hypot(leftX, leftY) > deadband || Math.abs(rightX) > deadband;
    }

    private static RemoteCommand noArgs(Kind kind, String verb, String[] args) {
        if (args.length != 0) throw new IllegalArgumentException(verb + " takes nothing after it");
        return new RemoteCommand(kind, Double.NaN, Double.NaN, Double.NaN, 0, false);
    }

    private static RemoteCommand onOff(Kind kind, String verb, String[] args, String yes, String no) {
        if (args.length != 1) throw new IllegalArgumentException("usage: " + verb + " " + yes + "|" + no);
        String word = args[0].toLowerCase(Locale.US);
        if (word.equals(yes)) return new RemoteCommand(kind, Double.NaN, Double.NaN, Double.NaN, 0, true);
        if (word.equals(no)) return new RemoteCommand(kind, Double.NaN, Double.NaN, Double.NaN, 0, false);
        throw new IllegalArgumentException("usage: " + verb + " " + yes + "|" + no);
    }

    /** The words with commas between (String.join needs a newer Android than the Control Hub's). */
    private static String joined(String[] words) {
        StringBuilder text = new StringBuilder();
        for (String word : words) {
            if (text.length() > 0) text.append(", ");
            text.append(word);
        }
        return text.toString();
    }

    /** A whole number, like "4" (not "4.5"). */
    private static int whole(String text, String what) {
        double value = number(text, what);
        if (value != Math.rint(value)) throw new IllegalArgumentException(what + " must be a whole number: " + text);
        return (int) value;
    }

    private static double number(String text, String what) {
        double value;
        try {
            value = Double.parseDouble(text);
        } catch (NumberFormatException e) {
            throw new IllegalArgumentException(what + " is not a number: " + text);
        }
        if (Double.isNaN(value) || Double.isInfinite(value)) throw new IllegalArgumentException(what + " must be a finite number");
        return value;
    }
}
