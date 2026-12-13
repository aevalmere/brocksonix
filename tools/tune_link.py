#!/usr/bin/env python3
"""Live shooter tuning over the tune link (TuneLink.java): sets gains on the running robot,
watches the wheel, and sets the next ones, with no reinstall and no typing in Panels.

    python tools/tune_link.py get Shooter.KP
    python tools/tune_link.py set Shooter.KP 0.002
    python tools/tune_link.py list Shooter
    python tools/tune_link.py watch [--seconds N] [--out file.csv]
    python tools/tune_link.py autotune [--rounds 3] [--yes]
    python tools/tune_link.py brake [--high 3925 --low 3100 --levels 0,-0.2,-0.5,-1]
    python tools/tune_link.py --selftest              # no robot: a fake robot on this computer
Options: --host (default 192.168.43.1, the robot's Wi-Fi), --port (8765), --adb-forward (through
adb over USB: forwards the port and talks to localhost).

autotune needs Shooter Tune running with REMOTE on (ShooterTune.REMOTE: Panels, Triangle, or
"set ShooterTune.REMOTE true"). It measures the gains on the robot now (the baseline), runs the
open-loop staircase and coast-down, fits the wheel and works out KF, KV, KP and KI with
shooter_tune.py's rule, then tries them and KP around them, round by round, keeping the best
score. It never goes past the 6 dB / 45 deg loop margins of the fitted wheel. At the end the best
gains are left set on the robot, the wheel is off, and the Java lines to paste are printed. Ctrl-C
or any error turns the wheel off and puts the original gains back. Every captured stream is
saved under .claude/shooterlogs/ in ShooterLog's format, so shooter_tune.py reads it too.

brake (same OpMode, REMOTE on) drops the target from --high to --low at each Shooter.MIN_POWER in
--levels, times how long the wheel takes to come down, and says which level to use. It puts
MIN_POWER back as it was.

The same autotune runs against Remote Tune as "python tools/remote_tune.py shooter": there the wheel
commands go as "wheel target ...", "wheel power ...", "wheel off", "wheel phase ...", and the wheel is
released to the robot's own logic at the end.

The protocol is in TuneLink.java's class comment. Stdlib and numpy only.
"""
import argparse
import math
import queue
import socket
import subprocess
import sys
import tempfile
import threading
import time
from datetime import datetime
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import shooter_tune as st  # noqa: E402  (needs the path above)

DEFAULT_HOST = "192.168.43.1"
DEFAULT_PORT = 8765                 # TuneLink.PORT
PING_EVERY_S = 0.5                  # the robot turns the wheel off after 2 s of silence
REPLY_TIMEOUT_S = 3.0
GAIN_KEYS = ("KF", "KV", "KP", "KI")
STEP_TARGETS = (2500, 3200, 3750, 3200, 2500)
# ShooterTune.OPEN_LOOP_POWERS plus two steps up to full power; the robot clips them to its MAX_REMOTE_POWER (1.0 since Dec 12 2026).
STAIRCASE_POWERS = (0.30, 0.40, 0.50, 0.60, 0.70, 0.85, 1.00)
STAIRCASE_STEP_S = 4.0
COAST_S = 5.0
LOW_RPM = 300                       # each test starts with the wheel coasted down below this


class LinkError(Exception):
    pass


# ---------------------------------------------------------------- the connection

class Link:
    """One connection to a robot's TuneLink. Replies ("ok ..." or "err ...") are matched to requests in
    order. Stream rows are kept apart: "d ..." shooter rows in latest/capture, "m ..." move shot rows
    (Remote Tune) in latest_m/capture_m, "t ..." transfer2 rows (Shooter Test) in latest_t/capture_t; any other line is skipped, so a newer robot's new row types
    can't be mistaken for replies. A thread pings so the robot's REMOTE_TIMEOUT_SEC never runs out."""

    def __init__(self, host, port, connect_timeout=5.0):
        try:
            self.sock = socket.create_connection((host, port), timeout=connect_timeout)
        except OSError as e:
            raise LinkError(f"cannot reach {host}:{port} ({e}). Is a test OpMode with the tune link running, "
                            "and is this laptop on the robot's Wi-Fi (or use --adb-forward)?")
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.reader = self.sock.makefile("r", encoding="utf-8", newline="\n")
        self.hello = self.reader.readline().strip()
        if not self.hello.startswith("hello tunelink"):
            raise LinkError(f"not a tune link: {self.hello or 'no hello'}")
        self.sock.settimeout(None)
        self.tag = self.hello.split()[-1]
        self.replies = queue.Queue()
        self.lock = threading.Lock()
        self.closed = False
        self.capture = None             # list of rows while capturing
        self.latest = None              # the newest stream row, as floats
        self.rows_seen = 0
        self.capture_m = None           # list of move shot rows while capturing
        self.latest_m = None            # the newest move shot row, as floats
        self.capture_t = None           # list of transfer2 rows (Shooter Test) while capturing
        self.latest_t = None            # the newest transfer2 row, as floats
        self.last_sent = time.monotonic()
        self.ping_error = None
        threading.Thread(target=self._read, daemon=True).start()
        threading.Thread(target=self._ping, daemon=True).start()

    def _read(self):
        try:
            for line in self.reader:
                line = line.rstrip("\n")
                if line.startswith("d "):
                    try:
                        row = [float(x) for x in line[2:].split(",")]
                    except ValueError:
                        continue
                    self.latest = row
                    self.rows_seen += 1
                    if self.capture is not None:
                        self.capture.append(row)
                elif line.startswith("m "):
                    try:
                        row = [float(x) for x in line[2:].split(",")]
                    except ValueError:
                        continue
                    self.latest_m = row
                    if self.capture_m is not None:
                        self.capture_m.append(row)
                elif line.startswith("t "):
                    try:
                        row = [float(x) for x in line[2:].split(",")]
                    except ValueError:
                        continue
                    self.latest_t = row
                    if self.capture_t is not None:
                        self.capture_t.append(row)
                elif line.startswith("ok") or line.startswith("err"):
                    self.replies.put(line)
        except OSError:
            pass
        self.closed = True
        self.replies.put(None)

    def _ping(self):
        while not self.closed:
            time.sleep(0.1)
            if time.monotonic() - self.last_sent >= PING_EVERY_S:
                try:
                    self.request("ping")
                except LinkError as e:
                    self.ping_error = str(e)
                    return

    def request(self, line, timeout=REPLY_TIMEOUT_S):
        """Sends one line and returns its reply line (ok or err)."""
        with self.lock:
            if self.closed:
                raise LinkError("the robot closed the link (OpMode stopped?)")
            try:
                self.sock.sendall((line + "\n").encode("utf-8"))
            except OSError as e:
                raise LinkError(f"send failed: {e}")
            self.last_sent = time.monotonic()
            try:
                reply = self.replies.get(timeout=timeout)
            except queue.Empty:
                raise LinkError(f"no reply to '{line}' in {timeout:.0f} s")
            if reply is None:
                raise LinkError("the robot closed the link (OpMode stopped?)")
            return reply

    def ok(self, line):
        """request(), but an "err" reply raises. Returns the text after "ok "."""
        reply = self.request(line)
        if not reply.startswith("ok"):
            raise LinkError(f"{line}: {reply}")
        return reply[3:]

    def get(self, name):
        return parse_value(self.ok(f"get {name}").partition("=")[2])

    def set(self, name, value):
        return parse_value(self.ok(f"set {name} {plain(value)}").partition("=")[2])

    def list(self, cls):
        words = self.ok(f"list {cls}").split()[1:]
        return {k: parse_value(v) for k, _, v in (w.partition("=") for w in words)}

    def cmd(self, text):
        return self.ok(f"cmd {text}")

    def close(self):
        self.closed = True
        try:
            self.sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        self.sock.close()


def parse_value(text):
    if text in ("true", "false"):
        return text == "true"
    try:
        return float(text)
    except ValueError:
        return text


def plain(value):
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, float):
        return repr(value)
    return str(value)


def connect(args):
    host, port = args.host, args.port
    if args.adb_forward:
        adb = st.find_adb()
        if adb is None:
            raise LinkError("adb not found. Install Android platform-tools, or set ANDROID_HOME.")
        done = subprocess.run([adb, "forward", f"tcp:{port}", f"tcp:{port}"], capture_output=True, text=True, timeout=20)
        if done.returncode != 0:
            raise LinkError(f"adb forward failed: {done.stderr.strip() or done.stdout.strip()}")
        host = "127.0.0.1"
    return Link(host, port)


# ---------------------------------------------------------------- captures

def robot_time(link):
    return link.latest[0] if link.latest else None


def wait_robot(link, seconds, until=None):
    """Waits until the robot's clock (the stream's t_s) moved on by seconds, or until(row) is true.
    The robot's clock, not ours, so the fake robot in --selftest can run faster than real time."""
    deadline = time.monotonic() + max(10.0, seconds * 3)
    while link.latest is None:
        if time.monotonic() > deadline or link.closed:
            raise LinkError("no stream rows from the robot")
        time.sleep(0.01)
    t0 = link.latest[0]
    while link.latest[0] - t0 < seconds:
        if until is not None and until(link.latest):
            return
        if link.closed:
            raise LinkError("the robot closed the link (OpMode stopped?)")
        if link.ping_error:
            raise LinkError(link.ping_error)
        if time.monotonic() > deadline:
            raise LinkError("the stream stopped (robot loop stuck, or Wi-Fi dropped)")
        time.sleep(0.01)


def meta_lines(link, tag):
    """The '#' lines a ShooterLog file starts with, read from the robot now."""
    shooter = link.list("Shooter")
    meta = {k: shooter.get(k, st.DEFAULTS[k]) for k in ("KF", "KV", "KP", "KI", "KD", "MIN_POWER", "RPM_TOLERANCE")}
    meta["NOMINAL_VOLTS"] = st.DEFAULTS["NOMINAL_VOLTS"]
    meta["RAMP_DOWN_RPM_PER_SEC"] = shooter.get("RAMP_DOWN_RPM_PER_SEC", st.DEFAULTS["RAMP_DOWN_RPM_PER_SEC"])
    return [f"# {k}={plain(float(v))}" for k, v in meta.items()] + [f"# tag={tag}"]


def csv_lines(meta, rows):
    out = list(meta) + [",".join(st.COLUMNS)]
    for r in rows:
        out.append(f"{r[0]:.4f},{r[1]:.1f},{r[2]:.1f},{r[3]:.1f},{r[4]:.4f},{r[5]:.3f},{int(r[6])},{int(r[7])},{int(r[8])}")
    return out


def save_capture(lines, label, folder=None):
    folder = Path(folder or st.LOCAL_LOG_DIR)
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / f"shooter-{datetime.now():%Y%m%d-%H%M%S}-live-{label}.csv"
    n = 1
    while path.exists():
        n += 1
        path = folder / f"shooter-{datetime.now():%Y%m%d-%H%M%S}-live-{label}-{n}.csv"
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return path


# ---------------------------------------------------------------- watch

def watch(link, seconds, out, every):
    meta = meta_lines(link, "watch")
    link.capture = []
    link.ok(f"stream on {every}")
    start = time.monotonic()
    try:
        while seconds is None or time.monotonic() - start < seconds:
            time.sleep(0.2)
            r = link.latest
            if r:
                print(f"\r t {r[0]:8.2f} s  target {r[1]:5.0f}  rpm {r[3]:5.0f}  power {r[4]:5.2f}  "
                      f"{r[5]:5.2f} V  feeding {int(r[6])}  phase {int(r[8])}  rows {len(link.capture)}   ",
                      end="", flush=True)
            if link.closed:
                print("\nthe robot closed the link")
                break
    except KeyboardInterrupt:
        pass
    print()
    rows, link.capture = link.capture, None
    if not link.closed:
        link.request("stream off")
    lines = csv_lines(meta, rows)
    if out:
        Path(out).parent.mkdir(parents=True, exist_ok=True)
        Path(out).write_text("\n".join(lines) + "\n", encoding="utf-8")
        path = Path(out)
    else:
        path = save_capture(lines, "watch")
    print(f"{len(rows)} rows saved to {path}")
    return path, rows


# ---------------------------------------------------------------- feed

def feed_test(link, rpm, seconds):
    """Holds one target in phase 4 so the intake collects and the driver's RB feeds, and saves the
    capture. Needs Shooter Tune with REMOTE on. The laptop never feeds: only RB does."""
    if link.get("ShooterTune.REMOTE") is not True:
        raise LinkError("turn REMOTE on first (Triangle in Shooter Tune)")
    meta = meta_lines(link, "live-feed")
    link.ok("stream on 1")
    link.capture = []
    try:
        link.cmd("phase 4")
        link.cmd(f"target {rpm}")
        print(f"holding {rpm:.0f} RPM for {seconds:.0f} s: the intake is on, push balls in, hold RB to fire")
        wait_robot(link, seconds)
    finally:
        rows, link.capture = link.capture, None
        if not link.closed:
            link.request("cmd off")
            link.request("cmd phase 0")
            link.request("stream off")
    path = save_capture(csv_lines(meta, rows), "feed")
    print(f"{len(rows)} rows saved to {path}")
    return path


# ---------------------------------------------------------------- brake

BRAKE_LEVELS = (0.0, -0.2, -0.5, -1.0)
BRAKE_TOL_RPM = 30


def brake_test(link, high, low, levels, reps=2, hold=4.0, out=print, prefix=""):
    """How fast the wheel comes down from high to low RPM at each Shooter.MIN_POWER (0 coasts, below
    0 brakes). Closed loop with the gains on the robot. Prints a table and the level it would pick:
    the gentlest one within 0.1 s of the fastest that dips no further under the target than coasting
    does (one reading step allowed). MIN_POWER is put back to what it was; nothing is left changed.
    Needs Shooter Tune with REMOTE on (or Remote Tune with prefix "wheel ")."""
    if not prefix and link.get("ShooterTune.REMOTE") is not True:
        raise LinkError("turn REMOTE on first (Triangle in Shooter Tune)")
    original = float(link.get("Shooter.MIN_POWER"))
    results = []
    try:
        link.ok("stream on 1")
        link.cmd(prefix + "phase 3")
        for level in levels:
            level = min(0.0, max(-1.0, float(level)))
            link.set("Shooter.MIN_POWER", level)
            times, lowest, sag = [], [], []
            for _ in range(reps):
                link.cmd(f"{prefix}target {high}")
                wait_robot(link, hold)
                link.capture = []
                link.cmd(f"{prefix}target {low}")
                wait_robot(link, hold)
                rows, link.capture = link.capture, None
                if not rows:
                    raise LinkError("no stream rows during the drop")
                t0 = rows[0][0]
                reached = next((r[0] - t0 for r in rows if r[3] - low <= BRAKE_TOL_RPM), None)
                times.append(hold if reached is None else reached)
                lowest.append(min(r[3] for r in rows))
                sag.append(rows[0][5] - min(r[5] for r in rows))
            results.append({"min_power": level, "time_s": sum(times) / len(times), "lowest_rpm": min(lowest),
                            "sag_v": max(sag)})
            out(f"   MIN_POWER {level:5.2f}: {results[-1]['time_s']:.2f} s to within {BRAKE_TOL_RPM} RPM of {low:.0f}, "
                f"lowest {results[-1]['lowest_rpm']:.0f}, battery down {results[-1]['sag_v']:.2f} V")
    finally:
        link.capture = None
        if not link.closed:
            link.request(f"cmd {prefix}off")
            link.request(f"cmd {prefix}phase 0")
            link.request(f"set Shooter.MIN_POWER {original}")
            link.request("stream off")
    fastest = min(r["time_s"] for r in results)
    floor = max((r["lowest_rpm"] for r in results if r["min_power"] == 0.0), default=low - BRAKE_TOL_RPM) - st.STEP_RPM / 2
    good = [r for r in results if r["time_s"] <= fastest + 0.1 and r["lowest_rpm"] >= floor]
    pick = max(good or results, key=lambda r: r["min_power"]) if good else min(results, key=lambda r: r["time_s"])
    out(f"MIN_POWER is back at {original:g} on the robot. Pick: {pick['min_power']:g} "
        f"({pick['time_s']:.2f} s). To use it: set Shooter.MIN_POWER {pick['min_power']:g}, then copy it into Shooter.java.")
    return {"results": results, "pick": pick, "original": original}


# ---------------------------------------------------------------- autotune

def cost_of(sc, tol):
    """One number to rank runs, lower is better: mean |error| (counts slow rises too), plus half the
    overshoot, the steady error, and chatter (power std x 1000, so 0.05 costs 50 RPM). A step that
    never got within tolerance adds 300."""
    if not sc["steps"]:
        return math.inf
    missed = sum(1 for s in sc["steps"] if abs(s["start_rpm"] - s["target"]) > tol and "rise" not in s)
    return (sc["mae"] + 0.5 * (sc["overshoot"] or 0) + abs(sc["ss_err"] or 0)
            + 1000 * (sc["chatter"] or 0) + 300 * missed)


def coast_down(link, prefix=""):
    link.cmd(prefix + "off")
    wait_robot(link, 25.0, until=lambda r: r[3] < LOW_RPM)


def set_gains(link, gains):
    for k in GAIN_KEYS:
        link.set(f"Shooter.{k}", float(gains[k]))


def run_steps(link, gains, label, targets, hold, saved, prefix=""):
    """Sets the gains, runs the closed-loop steps from a coasted wheel, and scores the capture.
    prefix goes before each wheel command: "" for Shooter Tune, "wheel " for Remote Tune."""
    coast_down(link, prefix)
    set_gains(link, gains)
    meta = meta_lines(link, f"live-{label}")
    link.cmd(prefix + "phase 3")
    link.capture = []
    for target in targets:
        link.cmd(f"{prefix}target {target}")
        wait_robot(link, hold)
    rows, link.capture = link.capture, None
    link.cmd(prefix + "off")
    link.cmd(prefix + "phase 0")
    lines = csv_lines(meta, rows)
    saved.append(save_capture(lines, label))
    log = st.parse_log(lines, label)
    sc = st.score(log, gains["RPM_TOLERANCE"])
    return {"label": label, "gains": dict(gains), "score": sc, "cost": cost_of(sc, gains["RPM_TOLERANCE"]), "log": log}


def run_staircase(link, powers, step_s, coast_s, saved, prefix=""):
    """Open-loop staircase (phase 1) and coast-down (phase 2), like Shooter Tune's automatic run."""
    coast_down(link, prefix)
    meta = meta_lines(link, "live-staircase")
    link.cmd(prefix + "phase 1")
    link.capture = []
    for p in powers:
        link.cmd(f"{prefix}power {p}")
        wait_robot(link, step_s)
    link.cmd(prefix + "phase 2")
    link.cmd(prefix + "power 0")
    wait_robot(link, coast_s)
    rows, link.capture = link.capture, None
    link.cmd(prefix + "off")
    link.cmd(prefix + "phase 0")
    lines = csv_lines(meta, rows)
    saved.append(save_capture(lines, "staircase"))
    return st.parse_log(lines, "staircase")


def summary(run):
    sc = run["score"]
    return (f"cost {run['cost']:6.0f} | rise {st.fmt(sc['rise'], ' s', 2)} | overshoot {st.fmt(sc['overshoot'], ' RPM')}"
            f" | steady {st.fmt(sc['ss_err'], '', 0)} +/- {st.fmt(sc['ss_std'], ' RPM')} | chatter {st.fmt(sc['chatter'], '', 3)}"
            f" | mean |error| {st.fmt(sc['mae'], ' RPM')}")


def gains_text(g):
    return f"KF {g['KF']:.4f} KV {g['KV']:.7f} KP {g['KP']:.5f} KI {g['KI']:.5f}"


def autotune(link, args, out=print, prefix="", limits=None):
    """The whole live tune. Returns a dict of what it did; raises LinkError to refuse or on trouble.
    Against Shooter Tune (the default) the wheel commands are bare ("target 3200") and its REMOTE and
    limits are read from the robot. remote_tune.py's "shooter" runs it against Remote Tune with
    prefix "wheel " ("wheel target 3200") and that OpMode's limits passed in, since RemoteTune
    isn't on the link's class list."""
    if limits is None:
        remote = link.get("ShooterTune.REMOTE")
        if remote is not True:
            raise LinkError("ShooterTune.REMOTE is off: run Shooter Tune on the robot and turn REMOTE on "
                            "(Triangle, Panels, or: python tools/tune_link.py set ShooterTune.REMOTE true)")
        limits = link.list("ShooterTune")
    targets = [min(t, limits.get("MAX_REMOTE_RPM", 4500)) for t in args.targets]
    powers = [min(p, limits.get("MAX_REMOTE_POWER", 1.0)) for p in STAIRCASE_POWERS]
    shooter = link.list("Shooter")
    original = dict(st.DEFAULTS)
    original.update({k: float(v) for k, v in shooter.items() if k in st.DEFAULTS})
    if not args.yes:
        out(f"The wheel will spin up to {max(targets):.0f} RPM and run open loop up to power {max(powers):.2f}, "
            "for a few minutes. Stand clear of the wheel; Circle on gamepad1 kills it.")
        if input("Type yes to start: ").strip().lower() != "yes":
            raise LinkError("not started")
    saved, runs = [], []
    finished = False
    show = st.JSON_ONLY
    try:
        link.ok("stream on 1")
        out(f"original gains: {gains_text(original)}" + (f" (KD {original['KD']:g} stays as it is)" if original["KD"] else ""))
        out("baseline: the original gains, closed-loop steps " + ", ".join(f"{t:.0f}" for t in targets))
        base = run_steps(link, original, "baseline", targets, args.hold, saved, prefix)
        runs.append(base)
        out("   " + summary(base))

        out(f"round 0: open-loop staircase {', '.join(f'{p:.2f}' for p in powers)} and a {COAST_S:.0f} s coast-down")
        plant_log = run_staircase(link, powers, STAIRCASE_STEP_S, COAST_S, saved, prefix)
        st.JSON_ONLY = not args.verbose
        m = st.fit_plant(plant_log)
        if m is None:
            raise LinkError("the staircase gave nothing to fit (check the stream and the encoder)")
        rule, pick = st.recommend(plant_log, m, original, base["score"], args)
        st.JSON_ONLY = show
        T = float(np.median(np.diff(plant_log["t_s"])))
        out(f"   wheel: G {m['G']:.1f} RPM/V, c {m['c']:.0f} RPM, tau {m['tau']:.3f} s, delay {m['theta'] * 1000:.0f} ms, "
            f"fit {m['rmse']:.0f} RPM RMS")
        out(f"   rule: {gains_text(rule)} (KP set by {pick['limit']}, {pick['gm']:.1f} dB, {pick['pm']:.0f} deg)")

        def margins(kp):
            gm, pm, _ = st.loop_margins(kp, pick["K"], m["tau"], m["theta"], T)
            return gm, pm

        def with_kp(g, factor):
            new = dict(g)
            new["KP"] = g["KP"] * factor
            if g["KI"] > 0:
                new["KI"] = g["KI"] * factor
            return new

        center = rule
        for r in range(1, args.rounds + 1):
            if r == 1:
                cands = [("rule", rule)]
            else:
                spread = 0.5 ** (r - 2)
                cands = [(f"KP x{f:.2f}", with_kp(center, f)) for f in (0.7 ** spread, 1.4 ** spread)]
            out(f"round {r}:")
            for name, g in cands:
                gm, pm = margins(g["KP"])
                if not st.margins_ok(gm, pm):
                    out(f"   {name}: KP {g['KP']:.5f} skipped, past the loop margins ({gm:.1f} dB, {pm:.0f} deg)")
                    continue
                run = run_steps(link, g, f"round{r}-{name.replace(' ', '').replace('.', '_')}", targets, args.hold, saved,
                                prefix)
                run["name"] = f"round {r} {name}"
                prev = runs[-1]
                runs.append(run)
                out(f"   {name}: {gains_text(g)}")
                out(f"      {summary(run)}")
                out(f"      vs previous run {run['cost'] - prev['cost']:+.0f}, vs original {run['cost'] - base['cost']:+.0f}"
                    f" (lower is better)")
            tried = [x for x in runs if x is not base]
            if tried:
                center = min(tried, key=lambda x: x["cost"])["gains"]
        best = min(runs, key=lambda x: x["cost"])
        coast_down(link, prefix)
        set_gains(link, best["gains"])
        finished = True
    finally:
        st.JSON_ONLY = show
        try:
            if not link.closed:
                link.cmd(prefix + "off")
                if not finished:
                    set_gains(link, original)
                link.request("stream off")
        except LinkError:
            pass
        link.capture = None

    out("")
    out("BEFORE / AFTER (closed-loop steps; within RPM_TOLERANCE counts as there)")
    rows = [("cost (lower is better)", None, 0), ("rise (s)", "rise", 2), ("overshoot (RPM)", "overshoot", 0),
            ("settle (s)", "settle", 2), ("steady error (RPM)", "ss_err", 0), ("steady +/- (RPM)", "ss_std", 0),
            ("chatter (power)", "chatter", 3), ("mean |error| (RPM)", "mae", 0)]
    out(f"   {'':24}{'original':>10}{'best':>10}")
    for label, key, d in rows:
        a = base["cost"] if key is None else base["score"][key]
        b = best["cost"] if key is None else best["score"][key]
        out(f"   {label:24}{st.fmt(a, '', d):>10}{st.fmt(b, '', d):>10}")
    if best is base:
        out("The original gains scored best: they are left as they were.")
    else:
        out(f"Best: {best.get('name', best['label'])}. Set on the robot now (lost at app restart). Paste into Shooter.java:")
    for key in GAIN_KEYS:
        fmt = "{:.7f}" if key == "KV" else "{:.5f}"
        out(f"    public static double {key} = {fmt.format(best['gains'][key])};".ljust(48)
            + f"// was {original[key]:g}")
    out(f"captures saved: {len(saved)} files in {Path(saved[0]).parent if saved else st.LOCAL_LOG_DIR}")
    return {"original": original, "base": base, "best": best, "runs": runs, "model": m, "rule": rule, "saved": saved}


# ---------------------------------------------------------------- self-test: a fake robot

class FakeRobot:
    """Speaks the tune link protocol on localhost like Shooter Tune with REMOTE on, over
    shooter_tune.py's simulated wheel and the robot's own controller. Its clock runs speed times
    faster than real time; its silence timeout is in real seconds, like the robot's."""

    def __init__(self, plant, gains, speed=25.0, dt=0.005, remote=True):
        self.server = socket.socket()
        self.server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.server.bind(("127.0.0.1", 0))
        self.server.listen(1)
        self.port = self.server.getsockname()[1]
        self.plant, self.speed, self.dt = plant, speed, dt
        self.fields = {
            "Shooter": {"KF": gains["KF"], "KV": gains["KV"], "KP": gains["KP"], "KI": gains["KI"], "KD": 0.0,
                        "MIN_POWER": 0.0, "RPM_TOLERANCE": 90.0, "RAMP_DOWN_RPM_PER_SEC": 3000.0, "LOG": True},
            "ShooterTune": {"REMOTE": remote, "MAX_REMOTE_POWER": 1.0, "MAX_REMOTE_RPM": 4500.0,
                            "REMOTE_TIMEOUT_SEC": 2.0},
        }
        self.mode, self.power_cmd, self.target_cmd, self.phase = "off", 0.0, 0.0, 0
        self.stop = False
        self.inbox = queue.Queue()
        self.conn = None
        self.last_line = time.monotonic()
        self.streaming, self.every = False, 1
        self.loops = 0
        self.notes = []
        threading.Thread(target=self._accept, daemon=True).start()
        threading.Thread(target=self._run, daemon=True).start()

    def _accept(self):
        while not self.stop:
            try:
                conn, _ = self.server.accept()
            except OSError:
                return
            if self.conn is not None:
                conn.sendall(b"err busy: one laptop at a time\n")
                conn.close()
                continue
            self.conn = conn
            self.streaming = False
            self.last_line = time.monotonic()
            conn.sendall(b"hello tunelink 1 fake-shooter-tune\n")
            threading.Thread(target=self._read, args=(conn,), daemon=True).start()

    def _read(self, conn):
        try:
            for line in conn.makefile("r", encoding="utf-8"):
                self.last_line = time.monotonic()
                self.inbox.put(line.strip())
        except OSError:
            pass
        if self.conn is conn:
            self.conn = None

    def _send(self, text):
        conn = self.conn
        if conn is not None:
            try:
                conn.sendall((text + "\n").encode("utf-8"))
            except OSError:
                self.conn = None

    def _handle(self, line):
        words = line.split()
        if not words:
            return "err empty line"
        verb = words[0]
        if verb == "ping":
            return f"ok pong {self.loops} {self.dt * 1000:.1f}"
        if verb in ("get", "set"):
            cls, _, name = words[1].partition(".") if len(words) > 1 else ("", "", "")
            if cls not in self.fields or name not in self.fields[cls]:
                return f"err unknown field {words[1] if len(words) > 1 else ''}"
            if verb == "set":
                old = self.fields[cls][name]
                if isinstance(old, bool):
                    if words[2] not in ("true", "false"):
                        return "err not a boolean"
                    self.fields[cls][name] = words[2] == "true"
                else:
                    try:
                        v = float(words[2])
                    except ValueError:
                        return f"err not a number: {words[2]}"
                    if not math.isfinite(v):
                        return "err NaN and infinity are not allowed"
                    self.fields[cls][name] = v
            return f"ok {words[1]}={plain(self.fields[cls][name])}"
        if verb == "list":
            cls = words[1] if len(words) > 1 else ""
            if cls not in self.fields:
                return f"err unknown class {cls}"
            return "ok " + cls + "".join(f" {k}={plain(v)}" for k, v in self.fields[cls].items())
        if verb == "stream":
            self.streaming = words[1] == "on"
            self.every = int(words[2]) if len(words) > 2 else 1
            return f"ok stream {words[1]}"
        if verb == "cmd":
            if not self.fields["ShooterTune"]["REMOTE"]:
                return "err REMOTE is off (ShooterTune.REMOTE)"
            name, args = words[1], words[2:]
            lim = self.fields["ShooterTune"]
            if name == "off":
                self.mode = "off"
            elif name == "power":
                self.mode, self.power_cmd = "power", min(max(float(args[0]), 0.0), lim["MAX_REMOTE_POWER"])
            elif name == "target":
                self.target_cmd = min(max(float(args[0]), 0.0), lim["MAX_REMOTE_RPM"])
                self.mode = "target" if self.target_cmd > 0 else "off"
            elif name == "phase":
                self.phase = int(args[0])
            else:
                return f"err unknown command {name}"
            return f"ok {name}"
        return f"err unknown request: {verb}"

    def _run(self):
        p, dt = self.plant, self.dt
        w, sent, integral, power, volts = 0.0, 0.0, 0.0, 0.0, p["V0"]
        delay = max(1, round(p["extra"] / dt))
        window = round(0.05 / dt)
        hist = [0.0] * (window + delay + 1)
        sim_t = 0.0
        start = time.monotonic()
        while not self.stop:
            goal = (time.monotonic() - start) * self.speed
            while sim_t < goal and not self.stop:
                rpm = round(sum(hist[-(window + delay):-delay]) / window / st.STEP_RPM) * st.STEP_RPM
                for _ in range(20):
                    try:
                        line = self.inbox.get_nowait()
                    except queue.Empty:
                        break
                    self._send(self._handle(line))
                silent = time.monotonic() - self.last_line > self.fields["ShooterTune"]["REMOTE_TIMEOUT_SEC"]
                if self.mode != "off" and (self.conn is None or silent):
                    self.mode = "off"
                    self.notes.append("timeout" if self.conn is not None else "disconnected")
                g = dict(st.DEFAULTS)
                g.update({k: v for k, v in self.fields["Shooter"].items() if k in st.DEFAULTS})
                open_loop = self.mode == "power"
                target = self.target_cmd if self.mode == "target" else 0.0
                if open_loop:
                    power, sent, integral = self.power_cmd, 0.0, 0.0
                else:
                    sent = st.next_sent(target, sent, rpm, dt, g["RAMP_DOWN_RPM_PER_SEC"])
                    power, integral = st.controller_power(g, sent, rpm, volts, integral, dt)
                volts = p["V0"] - p["R"] * power
                self.state = {"rpm": rpm, "mode": self.mode, "w": w}
                if self.streaming and self.loops % self.every == 0:
                    self._send(f"d {sim_t:.4f},{target:.1f},{sent:.1f},{rpm:.1f},{power:.4f},{volts:.3f},0,"
                               f"{int(open_loop)},{self.phase}")
                w = st.wheel_step(w, power * volts, dt, p)
                hist.append(w)
                del hist[0]
                sim_t += dt
                self.loops += 1
            time.sleep(0.002)

    def close(self):
        self.stop = True
        self.server.close()
        if self.conn is not None:
            try:
                self.conn.close()
            except OSError:
                pass


def selftest(args):
    # Captures go to a scratch folder, not the real logs in .claude/shooterlogs/.
    st.LOCAL_LOG_DIR = Path(tempfile.mkdtemp(prefix="tune_link_selftest_"))
    plant = dict(G=470, c=140, tau=0.6, extra=0.012, coast_k=0.20, coast_b=110, V0=12.6, R=0.8)
    true_kv = 1 / (12 * plant["G"])
    detuned = {"KF": 0.0, "KV": 0.8 * true_kv, "KP": 0.002, "KI": 0.0}
    checks = []

    def check(label, ok, detail=""):
        checks.append(ok)
        print(f"   {'PASS' if ok else 'FAIL'}  {label}" + (f" ({detail})" if detail else ""))

    print("get / set / list / errors")
    robot = FakeRobot(plant, detuned)
    try:
        link = Link("127.0.0.1", robot.port)
        check("hello", link.hello.startswith("hello tunelink 1"), link.hello)
        check("get Shooter.KP", abs(link.get("Shooter.KP") - 0.002) < 1e-12)
        check("set Shooter.KP", abs(link.set("Shooter.KP", 0.0025) - 0.0025) < 1e-12 and robot.fields["Shooter"]["KP"] == 0.0025)
        link.set("Shooter.KP", 0.002)
        check("list Shooter", set(GAIN_KEYS) <= set(link.list("Shooter")))
        check("NaN refused", link.request("set Shooter.KP nan").startswith("err"))
        check("unknown field refused", link.request("get Shooter.NOPE").startswith("err"))

        print("watch")
        link.cmd("target 2000")
        out = Path(st.LOCAL_LOG_DIR) / "watch.csv"
        path, rows = watch(link, 1.0, str(out), 1)
        log = st.read_log(path)
        check("watch CSV reads in shooter_tune", len(log["t_s"]) > 50 and log["meta"].get("tag") == "watch",
              f"{len(log['t_s'])} rows")
        check("stream row has ShooterLog's 9 columns", rows and len(rows[0]) == len(st.COLUMNS))
        link.cmd("off")

        print("safety: a silent laptop")
        link.cmd("power 0.3")
        link.close()
        time.sleep(0.3)
        check("disconnect turns the wheel off", robot.mode == "off" and robot.notes[-1:] == ["disconnected"], str(robot.notes))
        raw = socket.create_connection(("127.0.0.1", robot.port))
        raw.makefile("r").readline()
        raw.sendall(b"cmd power 0.3\n")
        time.sleep(2.6)
        check("2 s of silence turns the wheel off", robot.mode == "off" and robot.notes[-1:] == ["timeout"], str(robot.notes))
        raw.close()
        time.sleep(0.2)

        print("autotune refuses with REMOTE off")
        robot.fields["ShooterTune"]["REMOTE"] = False
        link = Link("127.0.0.1", robot.port)
        try:
            autotune(link, args, out=lambda *_: None)
            check("refused", False)
        except LinkError as e:
            check("refused", "REMOTE" in str(e), str(e)[:60])
        link.close()
        time.sleep(0.2)
        robot.fields["ShooterTune"]["REMOTE"] = True

        print("autotune on the fake robot (detuned gains: KV 20% low, KP 0.002)")
        link = Link("127.0.0.1", robot.port)
        t0 = time.monotonic()
        res = autotune(link, args, out=lambda text="": print("   | " + text))
        link.close()
        best, base, m = res["best"], res["base"], res["model"]
        print(f"   ({time.monotonic() - t0:.0f} s real)")
        check("best scores no worse than the baseline", best["cost"] <= base["cost"],
              f"{best['cost']:.0f} vs {base['cost']:.0f}")
        check("best is better than the detuned baseline", best["cost"] < 0.8 * base["cost"],
              f"{best['cost']:.0f} vs {base['cost']:.0f}")
        check("fit G within 5%", abs(m["G"] / plant["G"] - 1) < 0.05, f"{m['G']:.1f} vs {plant['G']}")
        check("best gains left on the robot", all(abs(robot.fields["Shooter"][k] - best["gains"][k]) < 1e-12 for k in GAIN_KEYS))
        check("wheel off at the end", robot.mode == "off")
        check("captures saved", len(res["saved"]) >= 3 and all(Path(p).exists() for p in res["saved"]), str(len(res["saved"])))
        cap = st.read_log(res["saved"][0])

        print("brake test on the fake robot")
        link = Link("127.0.0.1", robot.port)
        before = robot.fields["Shooter"]["MIN_POWER"]
        br = brake_test(link, 3600, 2800, [0.0, -0.3], reps=1, out=lambda text="": print("   | " + text))
        link.close()
        check("braking comes down faster than coasting", br["results"][1]["time_s"] < br["results"][0]["time_s"],
              f"{br['results'][1]['time_s']:.2f} vs {br['results'][0]['time_s']:.2f} s")
        check("MIN_POWER put back, wheel off", robot.fields["Shooter"]["MIN_POWER"] == before and robot.mode == "off")
        check("a saved capture scores in shooter_tune", st.score(cap, 90)["steps"] != [])
    finally:
        robot.close()
    ok = all(checks)
    print(f"captures kept in {st.LOCAL_LOG_DIR}")
    print("SELFTEST " + ("PASSED" if ok else "FAILED"))
    return ok


# ---------------------------------------------------------------- main

def main():
    ap = argparse.ArgumentParser(description="Live shooter tuning over the robot's tune link (TuneLink.java).")
    ap.add_argument("verb", nargs="?", choices=["get", "set", "list", "watch", "feed", "autotune", "brake"])
    ap.add_argument("words", nargs="*", help="get NAME | set NAME VALUE | list CLASS")
    ap.add_argument("--host", default=DEFAULT_HOST)
    ap.add_argument("--port", type=int, default=DEFAULT_PORT)
    ap.add_argument("--adb-forward", action="store_true", help="use adb forward and localhost (USB)")
    ap.add_argument("--seconds", type=float, help="watch: stop after this long (default: Ctrl-C); feed: how long (default 60)")
    ap.add_argument("--rpm", type=float, default=3450, help="feed: the target to hold")
    ap.add_argument("--out", help="watch: CSV file (default: .claude/shooterlogs/)")
    ap.add_argument("--every", type=int, default=1, help="watch: one row every N robot loops")
    ap.add_argument("--rounds", type=int, default=3, help="autotune: rounds after the fit (default 3)")
    ap.add_argument("--targets", type=lambda s: [float(x) for x in s.split(",")], default=list(STEP_TARGETS),
                    help="autotune: closed-loop targets, comma-separated (default 2500,3200,3750,3200,2500)")
    ap.add_argument("--hold", type=float, default=3.0, help="autotune: seconds at each target")
    ap.add_argument("--high", type=float, default=3925, help="brake: the RPM to drop from")
    ap.add_argument("--low", type=float, default=3100, help="brake: the RPM to drop to")
    ap.add_argument("--levels", type=lambda s: [float(x) for x in s.split(",")], default=list(BRAKE_LEVELS),
                    help="brake: the MIN_POWER values to try (default 0,-0.2,-0.5,-1)")
    ap.add_argument("--yes", action="store_true", help="autotune: don't ask before spinning the wheel")
    ap.add_argument("--verbose", action="store_true", help="autotune: print shooter_tune's full fit report")
    ap.add_argument("--aggressive", action="store_true", help="the KP rule's fastest setting (shooter_tune --aggressive)")
    ap.add_argument("--lambda", dest="lam", type=float, help="the KP rule's closed-loop time constant, seconds")
    ap.add_argument("--noise-frac", type=float, default=0.25, help="the KP rule's noise cap (shooter_tune --noise-frac)")
    ap.add_argument("--selftest", action="store_true", help="run against a fake robot on this computer")
    args = ap.parse_args()
    if args.selftest:
        args.yes = True
        sys.exit(0 if selftest(args) else 1)
    if args.verb is None:
        ap.print_help()
        sys.exit(2)
    try:
        link = connect(args)
    except LinkError as e:
        print(e)
        sys.exit(2)
    try:
        if args.verb == "get" and len(args.words) == 1:
            print(link.request(f"get {args.words[0]}"))
        elif args.verb == "set" and len(args.words) == 2:
            print(link.request(f"set {args.words[0]} {args.words[1]}"))
        elif args.verb == "list" and len(args.words) == 1:
            print(link.request(f"list {args.words[0]}"))
        elif args.verb == "watch":
            watch(link, args.seconds, args.out, args.every)
        elif args.verb == "feed":
            feed_test(link, args.rpm, args.seconds or 60.0)
        elif args.verb == "brake":
            print(f"connected: {link.hello}")
            brake_test(link, args.high, args.low, args.levels)
        elif args.verb == "autotune":
            print(f"connected: {link.hello}")
            autotune(link, args)
        else:
            ap.print_help()
            sys.exit(2)
    except LinkError as e:
        print(f"stopped: {e}")
        sys.exit(1)
    except KeyboardInterrupt:
        print("\nstopped (Ctrl-C): wheel off, original gains back")
        sys.exit(1)
    finally:
        link.close()


if __name__ == "__main__":
    main()
