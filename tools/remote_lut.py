#!/usr/bin/env python3
"""The shot-table plan ("python tools/remote_tune.py lut"): ShotTables.SHOT_RPM filled from real shots,
TUNING_GUIDE step 7, with Remote Tune on the robot. The human only judges shots and adjusts the RPM; this
tool drives to each stop, records what scored, writes the table row on the robot at once, and moves on.

How it goes:
1. It reads the live table (list ShotTables: SHOT_RPM, SHOT_MIN_DISTANCE, SHOT_MAX_DISTANCE, AIM_SHIFT_IN),
   the turret's limits (list Turret) and status (cell on the robot's half, goal, fence margin).
2. Plan: one stop per table row by default, evenly spaced from SHOT_MIN_DISTANCE + 1 to SHOT_MAX_DISTANCE - 1
   (--stops N, or --distances a,b,c). Each stop is a pose on the robot's half whose distance to the aim point
   (ShotTables.shiftedAim, mirrored here) is that distance: angles off the cell's front near --angle (15 deg)
   first, both sides, wider until the outline keeps the fence margin + 2 in. and the straight way from the
   last stop is clear (else the robot's own QuickPath curve is left to try). The heading points the turret
   at the middle of its travel (Turret.minDeg() to maxDeg()), so the robot faces about away from the cell
   and drives forward from one stop to the next, near to far. A distance with no pose inside the fence on
   this half is left out and said so. The plan is printed and waits for Enter (--yes skips).
   Before the first drive it sends wheel release, wheeloff off, aimfrom off and upcell none, so the robot shoots
   at the cell on its half with its own wheel.
3. Each stop: status checks (started, trusted, not killed, driver 1 not driving; a refusal offers retry,
   skip or quit), drive there (--speed 0.6, at most 0.7 unless --fast: this robot tips when it stops hard
   from fast backward travel), wait until it is still, trim rpm (the last scored stop's trim), intake on,
   fire on (--no-fire: driver 1's RB fires). One status line refreshes about 5 times a second.
4. Judging. Gamepad 2 marks as in Move Shot Tune (read from the "m" rows' mark column) or keys here:
     Enter or g  scored          + / -   trim by the step     [ / ]   trim by 10
     s  skip this stop          b  back to the previous stop  r  redo this stop
     f  fire on/off             i  intake on/off              q  quit (progress kept, --resume goes on)
   short (4): trim up by the step; long (5): down. The step starts at --step (40) and halves each time the
   direction flips, never under 10; short and long marks are kept as bounds, and a step never jumps past
   one (it goes to the middle instead). scored (1) counts toward --confirm (1; with 2, two at one trim).
   scrap (6) forgets this stop's last mark. Driver 2's right stick trims too; a new trim restarts the count.
   A key's mark counts at once (its copy in the "m" rows is skipped), since a dropped stream row would lose it.
   A relocalize resets the robot's trims to 0; this tool sees the 0 and sends the stop's trim again.
5. Scored: the record (distance = median over the volley's feeding rows, the RPM target, the wheel RPM at
   each counted shot, trim, volts, pose, angle off front, bounds, time) goes into that table row on the
   robot at once, written in an order that keeps the distances increasing at every moment; then fire
   off, progress saved to .claude/lut/lut-<stamp>.json, and on to the next stop. A skipped stop keeps the
   old table's value at its planned distance.
6. Any way out (done, q, Ctrl-C, an error): fire off, intake off, trim reset, stop. The "m" rows are saved
   like a drill's. At the end: old -> new per row, flags (more than 250 RPM from the old table, an RPM
   that dips or bumps against its neighbours, scored with no shot counted, battery under 12.0 V), and the
   SHOT_RPM block for ShotTables.java. --write patches that block in place (asks y/N unless --yes).

Stdlib and numpy only.
"""
import json
import math
import queue
import re
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import remote_tune as rt  # noqa: E402  (needs the path above)
import sotm_tune as sot  # noqa: E402
import tune_link as tl  # noqa: E402

REPO = Path(__file__).resolve().parent.parent
LUT_DIR = REPO / ".claude" / "lut"
SHOT_TABLES_JAVA = REPO / "TeamCode" / "src" / "main" / "java" / "org" / "firstinspires" / "ftc" / "teamcode" / \
    "robot" / "shot" / "ShotTables.java"
CELL_SWITCH_BAND = 6.0          # Field.CELL_SWITCH_BAND
HALF_EXTRA = 2.0                # stops stay this much past that band, so the cell can't flip
EXTRA_MARGIN = 2.0              # stops keep the robot's fence margin plus this
DEFAULT_SPEED, SAFE_SPEED = 0.6, 0.7
DEFAULT_STEP, MIN_STEP = 40.0, 10.0
ANGLE_STEP, MAX_ANGLE = 3.0, 88.0
STILL_IN_PER_SEC, STILL_DEG_PER_SEC = 2.0, 10.0
LIVE_EVERY_S = 0.2              # the status line, about 5 times a second
FLAG_JUMP_RPM, FLAG_BUMP_RPM, FLAG_LOW_VOLTS = 250.0, 150.0, 12.0
# Turret.java's statics, used when the robot's list Turret doesn't have them.
TURRET_DEFAULTS = {"CENTER_POSITION": 0.462, "DEG_PER_POSITION": 90 / 0.186, "REVERSED": False, "TURRET2_REVERSED": True,
                   "TURRET2_OFFSET": 0.015, "MIN_SERVO_POSITION": 0.0, "MAX_SERVO_POSITION": 0.98}
MARK_KEYS = {"\r": 1, "\n": 1, "g": 1}
ECHO_WAIT_S = 3.0               # a key's mark is counted at once; its copy in the "m" rows is skipped this long


class Quit(Exception):
    """The human chose quit at a prompt."""


# ---------------------------------------------------------------- geometry

def turret_limits(turret):
    """Turret.minDeg() and maxDeg() from Turret's statics (list Turret), as the Java works them out."""
    def num(k):
        v = turret.get(k, TURRET_DEFAULTS[k])
        return float(v) if not isinstance(v, bool) else v
    low, high = min(max(num("MIN_SERVO_POSITION"), 0.0), 1.0), min(max(num("MAX_SERVO_POSITION"), 0.0), 1.0)
    off, rev2 = num("TURRET2_OFFSET"), bool(turret.get("TURRET2_REVERSED", TURRET_DEFAULTS["TURRET2_REVERSED"]))
    min_pos = max(low, 1 + off - high if rev2 else low - off)
    max_pos = min(high, 1 + off - low if rev2 else high - off)
    scale = max(abs(num("DEG_PER_POSITION")), 1.0)
    sign = -1.0 if bool(turret.get("REVERSED", TURRET_DEFAULTS["REVERSED"])) else 1.0
    a = sign * (min_pos - num("CENTER_POSITION")) * scale
    b = sign * (max_pos - num("CENTER_POSITION")) * scale
    return min(a, b), max(a, b)


def aim_point(x, y, goal, shift):
    return sot.shifted_aim(x, y, goal[0], goal[1], shift)


def aim_distance(x, y, goal, shift):
    ax, ay = aim_point(x, y, goal, shift)
    return math.hypot(ax - x, ay - y)


def pose_at(goal, front, side, theta_deg, dist, shift):
    """The spot theta_deg off the cell's front, on side (+1 toward +x), whose distance to the aim point is dist."""
    th = math.radians(theta_deg)
    ux, uy = side * math.sin(th), front * math.cos(th)
    lo, hi = 0.0, dist + 2 * sot.CELL_OPENING_HALF_WIDTH
    for _ in range(60):
        mid = (lo + hi) / 2
        if aim_distance(goal[0] + mid * ux, goal[1] + mid * uy, goal, shift) < dist:
            lo = mid
        else:
            hi = mid
    r = (lo + hi) / 2
    return goal[0] + r * ux, goal[1] + r * uy


def heading_for(x, y, goal, shift, turret_mid_deg):
    """The heading that puts the turret at turret_mid_deg when it points at the aim point."""
    ax, ay = aim_point(x, y, goal, shift)
    return rt.wrap(math.atan2(ay - y, ax - x) - math.radians(turret_mid_deg))


def lookup(table, d):
    return sot.lookup(table, d)


def candidates(angle, prefer_side):
    """(theta, side) near angle first, both sides, the side nearer the last stop first."""
    seen = []
    k = 0
    while True:
        thetas = [angle + k * ANGLE_STEP, angle - k * ANGLE_STEP] if k else [angle]
        thetas = [t for t in thetas if 0 <= t <= MAX_ANGLE]
        if not thetas and angle + k * ANGLE_STEP > MAX_ANGLE and angle - k * ANGLE_STEP < 0:
            return seen
        for t in thetas:
            for side in (prefer_side, -prefer_side):
                if (t, side) not in seen and not (t == 0 and side == -prefer_side):
                    seen.append((t, side))
        k += 1


def plan_distances(table_min, table_max, n=None, distances=None, rows=10):
    if distances:
        return sorted(float(d) for d in distances)
    n = n or rows
    lo, hi = table_min + 1, table_max - 1
    if n == 1:
        return [round((lo + hi) / 2, 1)]
    return [round(lo + (hi - lo) * k / (n - 1), 1) for k in range(n)]


def find_pose(goal, d, shift, mid, margin, angle, prev, prefer=1.0):
    """(pose, theta, way) for one distance, or None. prev None: only the pose itself is checked.
    prefer: the side of the cell (+1 toward +x) tried first at each angle."""
    front = 1.0 if goal[1] > rt.SIZE / 2 else -1.0
    fallback = None
    for theta, side in candidates(angle, prefer):
        x, y = pose_at(goal, front, side, theta, d, shift)
        if front * (y - rt.SIZE / 2) < CELL_SWITCH_BAND + HALF_EXTRA:
            continue
        pose = (x, y, heading_for(x, y, goal, shift, mid))
        if rt.check_pose(pose, margin + EXTRA_MARGIN):
            continue
        if prev is None or rt.check_move(prev, pose, rt.TURN_FINISH, margin) is None:
            return pose, theta, "straight"
        if fallback is None:
            fallback = (pose, theta, "curve (the robot's QuickPath)")
    return fallback


def plan_stops(st, distances, shift, limits, margin, angle=15.0):
    """Stops near to far: [{distance, pose (x, y, heading deg), angle, way, length}], and the left-out distances.
    Planned twice, each side of the cell first; the plan with the fewest left out, then the fewest curves,
    then the least driving wins (staying on one side keeps the drives short and off the FLOWERS)."""
    plans = [plan_side(st, distances, shift, limits, margin, angle, side) for side in (1.0, -1.0)]
    return min(plans, key=lambda p: (len(p[1]), sum(s["way"] != "straight" for s in p[0]), sum(s["length"] for s in p[0])))


def plan_side(st, distances, shift, limits, margin, angle, prefer):
    goal = (st["goal_x"], st["goal_y"])
    mid = (limits[0] + limits[1]) / 2
    prev = rt.pose_of(st)
    stops, missing = [], []
    for d in sorted(distances):
        pick = find_pose(goal, d, shift, mid, margin, angle, prev, prefer)
        if pick is None:
            missing.append(d)
            continue
        pose, theta, way = pick
        stops.append({"distance": d, "pose": [round(pose[0], 2), round(pose[1], 2), round(math.degrees(pose[2]), 1)],
                      "angle": theta, "way": way, "length": round(math.hypot(pose[0] - prev[0], pose[1] - prev[1]), 1),
                      "status": "pending", "record": None})
        prev = pose
    return stops, missing


def farthest_reachable(st, shift, limits, margin, low, high, angle=15.0):
    """The farthest whole inch with a pose inside the fence on this half (for the plan's note)."""
    goal, mid = (st["goal_x"], st["goal_y"]), (limits[0] + limits[1]) / 2
    for d in range(int(high), int(low) - 1, -1):
        if find_pose(goal, float(d), shift, mid, margin, angle, None) or                 find_pose(goal, float(d), shift, mid, margin, angle, None, -1.0):
            return float(d)
    return None


# ---------------------------------------------------------------- the table

def assign_rows(stop_distances, old):
    """Which table row each stop writes: rows in order, nearest old distances (fewest inches moved)."""
    n, m = len(stop_distances), len(old)
    if n > m:
        raise rt.Refused(f"{n} stops but SHOT_RPM has {m} rows, and Panels or the link can't add rows: "
                         f"use --stops {m} or fewer, or add rows to ShotTables.java and reinstall")
    inf = math.inf
    cost = [[inf] * (m + 1) for _ in range(n + 1)]
    take = [[False] * (m + 1) for _ in range(n + 1)]
    for j in range(m + 1):
        cost[0][j] = 0.0
    for i in range(1, n + 1):
        for j in range(1, m + 1):
            skip = cost[i][j - 1]
            use = cost[i - 1][j - 1] + abs(old[j - 1][0] - stop_distances[i - 1])
            if use <= skip:
                cost[i][j], take[i][j] = use, True
            else:
                cost[i][j] = skip
    rows, i, j = [], n, m
    while i > 0:
        if take[i][j]:
            rows.append(j - 1)
            i -= 1
        j -= 1
    return rows[::-1]


def desired_table(old, stops):
    """The table the robot should have now: measured rows, skipped rows (the old table at the planned
    distance), and every other row as it was, moved (and re-read from the old table) only where it
    would break the increasing order. Returns (rows, kinds, notes)."""
    rows = [list(map(float, r)) for r in old]
    kinds = ["kept"] * len(rows)
    notes = []
    for s in stops:
        j = s["row"]
        if s["status"] == "done":
            rows[j] = [float(s["record"]["distance"]), float(round(s["record"]["rpm_target"]))]
            kinds[j] = "measured"
        elif s["status"] == "skipped":
            rows[j] = [float(s["distance"]), float(round(lookup(old, s["distance"])))]
            kinds[j] = "skipped"
    fixed = [j for j in range(len(rows)) if kinds[j] != "kept"]
    for a, b in zip(fixed, fixed[1:]):
        if rows[b][0] <= rows[a][0]:
            notes.append(f"row {b}: {rows[b][0]:.1f} in. moved to {rows[a][0] + 0.1:.1f} to stay after row {a}")
            rows[b][0] = round(rows[a][0] + 0.1, 1)
    bounds = [-math.inf] + [rows[j][0] for j in fixed] + [math.inf]
    edges = [-1] + fixed + [len(rows)]
    for seg in range(len(edges) - 1):
        lo_row, hi_row = edges[seg], edges[seg + 1]
        lo, hi = bounds[seg], bounds[seg + 1]
        free = list(range(lo_row + 1, hi_row))
        inside = [j for j in free if lo < rows[j][0] < hi]
        below = [j for j in free if rows[j][0] <= lo]
        above = [j for j in free if rows[j][0] >= hi]
        first_in = rows[inside[0]][0] if inside else hi
        last_in = rows[inside[-1]][0] if inside else lo
        for group, a, b in ((below, lo, first_in), (above, last_in, hi)):
            if not group:
                continue
            if math.isinf(b):
                b = a + len(group) + 1
            if math.isinf(a):
                a = b - len(group) - 1
            for k, j in enumerate(group):
                d = round(a + (b - a) * (k + 1) / (len(group) + 1), 1)
                if not a < d < b:
                    d = round(a + (b - a) * (k + 1) / (len(group) + 1), 3)
                rows[j] = [d, float(round(lookup(old, d)))]
                kinds[j] = "resampled"
    return rows, kinds, notes


def increasing(rows):
    return all(b[0] > a[0] for a, b in zip(rows, rows[1:]))


def table_writes(live, want):
    """Single-cell writes [(row, column, value)] that take the live table to want, the distances
    increasing after every one of them (Robot warns and LookupTable misreads an out-of-order table).
    A row's value goes right after its distance."""
    cur = [list(r) for r in live]
    n = len(cur)
    writes = []
    for _ in range(4 * n + 4):
        todo = [j for j in range(n) if abs(cur[j][0] - want[j][0]) > 1e-9]
        if not todo:
            break
        moved = False
        for j in todo:
            lo = cur[j - 1][0] if j > 0 else -math.inf
            hi = cur[j + 1][0] if j < n - 1 else math.inf
            if lo < want[j][0] < hi:
                cur[j][0] = want[j][0]
                writes.append((j, 0, want[j][0]))
                if abs(cur[j][1] - want[j][1]) > 1e-9:
                    cur[j][1] = want[j][1]
                    writes.append((j, 1, want[j][1]))
                moved = True
        if not moved:
            raise ValueError("no order of writes keeps the table increasing")
    for j in range(n):
        if abs(cur[j][1] - want[j][1]) > 1e-9:
            cur[j][1] = want[j][1]
            writes.append((j, 1, want[j][1]))
    return writes


def read_table(link):
    tables = link.list("ShotTables")
    table = json.loads(tables["SHOT_RPM"]) if isinstance(tables.get("SHOT_RPM"), str) else None
    if not table:
        raise rt.Refused("the robot didn't list ShotTables.SHOT_RPM (is ShotTables on TuneLink's class list?)")
    return [[float(d), float(v)] for d, v in table], tables


def push_table(link, want, out):
    """Writes want to the robot's SHOT_RPM, cell by cell, in an order that keeps it increasing."""
    live, _ = read_table(link)
    if len(live) != len(want):
        raise rt.Refused(f"the robot's SHOT_RPM has {len(live)} rows, the plan {len(want)}: was ShotTables.java changed?")
    writes = table_writes(live, want)
    for j, c, v in writes:
        got = link.set(f"ShotTables.SHOT_RPM[{j}][{c}]", float(v))
        if not isinstance(got, float) or abs(got - v) > 1e-6:
            raise rt.Refused(f"the robot answered {got} to SHOT_RPM[{j}][{c}] = {v}")
    return writes


# ---------------------------------------------------------------- progress

def new_session_path(folder):
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / f"lut-{datetime.now():%Y%m%d-%H%M%S}.json"
    n = 1
    while path.exists():
        n += 1
        path = folder / f"lut-{datetime.now():%Y%m%d-%H%M%S}-{n}.json"
    return path


def save_session(session):
    path = Path(session["path"])
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(session, indent=1), encoding="utf-8")
    tmp.replace(path)


def newest_unfinished(folder):
    for path in sorted(Path(folder).glob("lut-*.json"), key=lambda p: p.name, reverse=True):
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            continue
        if not data.get("finished"):
            data["path"] = str(path)
            return data
    return None


# ---------------------------------------------------------------- keys

class KeyReader:
    """The laptop keys, never blocking: msvcrt on Windows, else whole lines typed and Enter (each character
    is a key, an empty line is Enter)."""

    def __init__(self):
        try:
            import msvcrt
            self.msvcrt = msvcrt
        except ImportError:
            self.msvcrt = None
            self.lines = queue.Queue()
            threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        for line in sys.stdin:
            self.lines.put(line.rstrip("\n"))

    def poll(self, ctx=None):
        keys = []
        if self.msvcrt:
            while self.msvcrt.kbhit():
                ch = self.msvcrt.getwch()
                if ch in ("\x00", "\xe0"):
                    self.msvcrt.getwch()
                    continue
                if ch == "\x03":
                    raise KeyboardInterrupt
                keys.append(ch)
            return keys
        while True:
            try:
                line = self.lines.get_nowait()
            except queue.Empty:
                return keys
            keys.extend(list(line) or ["\r"])

    def ask(self, prompt):
        if self.msvcrt:
            return input(prompt)
        print(prompt, end="", flush=True)
        return self.lines.get()


class Screen:
    """One refreshing status line, and whole lines printed above it."""

    def __init__(self, out=print, live=True):
        self.out, self.live, self.width = out, live, 0

    def line(self, text):
        if not self.live:
            return
        pad = max(0, self.width - len(text))
        print("\r" + text + " " * pad, end="", flush=True)
        self.width = len(text)

    def say(self, text=""):
        if self.live and self.width:
            print("\r" + " " * self.width + "\r", end="")
            self.width = 0
        self.out(text)


# ---------------------------------------------------------------- one stop

def not_ready(st):
    if not st.get("started"):
        return "Remote Tune is not started (press Start on the Driver Station)"
    if not st.get("trusted"):
        return "the pose is not trusted (driver 2 relocalizes in a corner)"
    if st.get("killed"):
        return "killed: driver 1 pressed Circle (Circle again to release)"
    if st.get("driver"):
        return "driver 1 is driving (let go of the sticks)"
    return None


def robot_trim_change(ours, robots):
    """What a status rpm_trim that differs from the trim this tool set means: "reset" when it reads 0 (Robot.relocalize
    resets every trim: driver 2's relocalize buttons, or "do relocalize"), "moved" for anything else (driver 2's right
    stick or Panels), None when they agree."""
    if not (isinstance(robots, float) and math.isfinite(robots)) or abs(robots - ours) <= 0.5:
        return None
    return "reset" if abs(robots) < 0.05 else "moved"


def num(st, key):
    v = st.get(key, math.nan)
    return v if isinstance(v, float) else math.nan


def fmt(v, digits=0):
    return f"{v:.{digits}f}" if isinstance(v, float) and math.isfinite(v) else "--"


# Column positions in a streamed "m" row. Only the first 22 are read, so a row from a robot app before Dec 13 2026
# (22 columns) and one since (26) both work (sot.row_ok).
COL = {c: i for i, c in enumerate(sot.COLUMNS)}


def volley_record(rows, st, goal, trim, ctx):
    """What a scored stop keeps: distance and RPM target (medians over the feeding rows), the wheel RPM at each
    counted shot, and the rest from status."""
    feeding = [r for r in rows if sot.row_ok(r) and r[COL["feeding"]] >= 0.5
               and math.isfinite(r[COL["distance"]])]
    shot_rpms = []
    for a, b in zip(rows, rows[1:]):
        if sot.row_ok(a) and sot.row_ok(b) and b[COL["shots"]] > a[COL["shots"]]:
            shot_rpms.append(round(a[COL["rpm"]], 0))
    if feeding:
        # Only rows at the latest RPM target: a volley still in the air when the trim changed is left out.
        latest = feeding[-1][COL["rpm_target"]]
        feeding = [r for r in feeding if abs(r[COL["rpm_target"]] - latest) < 15]
        distance = float(np.median([r[COL["distance"]] for r in feeding]))
        rpm_target = float(np.median([r[COL["rpm_target"]] for r in feeding]))
    else:
        distance, rpm_target = num(st, "dist"), num(st, "rpm_target")
    x, y = st["x"], st["y"]
    return {"distance": round(distance, 1), "rpm_target": round(rpm_target, 1), "shot_rpms": shot_rpms,
            "shots": len(shot_rpms), "feeding_rows": len(feeding), "trim": trim, "volts": num(st, "volts"),
            "pose": [round(x, 2), round(y, 2), round(st["h"], 1)],
            "angle_off_front": round(sot.angle_off_front(x, y, goal[0], goal[1]), 1),
            "bounds": [ctx["lo"], ctx["hi"]], "step": ctx["step"], "marks": list(ctx["marks"]),
            "time": datetime.now().isoformat(timespec="seconds")}


def drive_to_stop(link, stop, speed, margin, scale, screen, ask):
    """Status checks and the drive; a refusal offers retry, skip or quit. Returns "ok" or "skip"; raises Quit."""
    pose = stop["pose"]
    while True:
        try:
            st = rt.status(link)
            why = not_ready(st)
            if why:
                raise rt.Refused(why)
            rt.goto(link, tuple(pose), speed, margin, scale, out=lambda *_: None)
            deadline = time.monotonic() + 3.0 / scale
            while time.monotonic() < deadline:
                st = rt.status(link)
                if math.hypot(st.get("vx", 0.0), st.get("vy", 0.0)) < STILL_IN_PER_SEC and \
                        abs(st.get("omega", 0.0)) < STILL_DEG_PER_SEC:
                    break
                time.sleep(0.05)
            return "ok"
        except rt.Refused as e:
            screen.say(f"   can't drive to stop at {stop['distance']:.1f} in.: {e}")
            answer = ask("   [r]etry, [s]kip this stop, [q]uit? ").strip().lower()[:1]
            if answer == "s":
                return "skip"
            if answer == "q":
                raise Quit()


def run_stop(link, session, k, args, screen, keys, ask, scale):
    """One stop: drive, fire, judge. Returns ("done", record) | ("skip", None) | ("back"|"redo"|"quit", None)."""
    stop = session["stops"][k]
    n = len(session["stops"])
    speed, margin, goal = session["speed"], session["margin"], tuple(session["goal"])
    screen.say(f"stop {k + 1}/{n}: {stop['distance']:.1f} in., driving to {fmt_pose(stop['pose'])}")
    if drive_to_stop(link, stop, speed, margin, scale, screen, ask) == "skip":
        return "skip", None
    trim = 0.0 if stop["status"] == "done" else float(session.get("trim", 0.0))
    rt.send(link, f"trim rpm {trim:.0f}", lambda *_: None)
    rt.send(link, "intake on", lambda *_: None)
    fire = not args.no_fire
    if fire:
        rt.send(link, "fire on", lambda *_: None)
    screen.say(f"   at the stop. trim {trim:+.0f}. Drop balls in; gamepad 2 marks, or keys: Enter scored, + - step, "
               "[ ] 10, s skip, b back, r redo, f fire, i intake, q quit")
    ctx = {"step": float(args.step), "dir": 0, "lo": None, "hi": None, "scored": 0, "marks": [], "history": [], "echo": [],
           "trim": trim, "start": len(link.capture_m or []), "seen": len(link.capture_m or []), "last": "none",
           "intake": True, "fire": fire, "stop": k, "stops": n, "distance": stop["distance"]}

    def set_trim(value, why):
        value = float(round(value))
        rt.send(link, f"trim rpm {value:.0f}", lambda *_: None)
        ctx["trim"], ctx["scored"], ctx["start"] = value, 0, len(link.capture_m or [])
        screen.say(f"   {why}: trim {value:+.0f} (step {ctx['step']:.0f})")

    def push():
        ctx["history"].append({k2: ctx[k2] for k2 in ("step", "dir", "lo", "hi", "scored", "trim", "start")})

    def apply_mark(mark):
        """One mark, from gamepad 2 or a key. Returns True once the stop is scored enough."""
        name = sot.MARK_NAMES.get(mark, str(mark))
        t = ctx["trim"]
        if mark == 6:
            if not ctx["history"]:
                screen.say("   scrap: no mark to forget at this stop")
                return False
            last = ctx["history"].pop()
            forgotten = ctx["marks"].pop() if ctx["marks"] else "?"
            old_trim = ctx["trim"]
            ctx.update(last)
            if ctx["trim"] != old_trim:
                rt.send(link, f"trim rpm {ctx['trim']:.0f}", lambda *_: None)
            screen.say(f"   scrap: forgot '{forgotten}', trim {ctx['trim']:+.0f}")
            ctx["last"] = "scrap"
            return False
        push()
        ctx["marks"].append(name)
        ctx["last"] = name
        if mark == 1:
            ctx["scored"] += 1
            return ctx["scored"] >= args.confirm
        if mark in (4, 5):
            direction = 1 if mark == 4 else -1
            if mark == 4:
                ctx["lo"] = t if ctx["lo"] is None else max(ctx["lo"], t)
            else:
                ctx["hi"] = t if ctx["hi"] is None else min(ctx["hi"], t)
            if ctx["dir"] and direction != ctx["dir"]:
                ctx["step"] = max(MIN_STEP, ctx["step"] / 2)
            ctx["dir"] = direction
            new = t + direction * ctx["step"]
            if direction > 0 and ctx["hi"] is not None and new >= ctx["hi"]:
                new = (t + ctx["hi"]) / 2
            if direction < 0 and ctx["lo"] is not None and new <= ctx["lo"]:
                new = (t + ctx["lo"]) / 2
            set_trim(new, f"{name} at {t:+.0f}")
        else:
            screen.say(f"   {name}: noted (no RPM change)")
        return False

    last_show = 0.0
    while True:
        st = rt.status(link)
        robot_trim = num(st, "rpm_trim")
        change = robot_trim_change(ctx["trim"], robot_trim)
        if change == "reset":
            # A relocalize put every trim back to 0: this stop's trim goes back on.
            rt.send(link, f"trim rpm {ctx['trim']:.0f}", lambda *_: None)
            screen.say(f"   the robot's trim was reset (relocalize): set back to {ctx['trim']:+.0f}")
        elif change == "moved":
            # Driver 2's right stick (or Panels) moved the trim: start the count again at the new trim.
            push()
            ctx["trim"], ctx["scored"], ctx["start"] = round(robot_trim, 1), 0, len(link.capture_m or [])
            screen.say(f"   trim moved on the robot: {ctx['trim']:+.0f}")
        rows = link.capture_m or []
        new_rows, ctx["seen"] = rows[ctx["seen"]:], len(rows)
        now = time.monotonic()
        ctx["echo"] = [e for e in ctx["echo"] if e[1] > now]
        for r in new_rows:
            if sot.row_ok(r) and r[COL["mark"]] >= 1:
                mark = int(r[COL["mark"]])
                if ctx["echo"] and ctx["echo"][0][0] == mark:
                    ctx["echo"].pop(0)      # a key's own mark, already counted
                    continue
                if apply_mark(mark):
                    record = volley_record(rows[ctx["start"]:], st, goal, ctx["trim"], ctx)
                    return "done", record
        for key in keys.poll({"stop": k, "status": st, "ctx": ctx}):
            if key in MARK_KEYS or key in "456":
                mark = MARK_KEYS.get(key) or int(key)
                # Counted here at once: a stream row can be dropped (TuneLink drops rows when the Wi-Fi falls
                # behind), so the key doesn't wait for its mark to come back. The copy in the rows is skipped.
                reply = link.request(f"cmd mark {mark}")
                if reply.startswith("ok"):
                    ctx["echo"].append((mark, time.monotonic() + ECHO_WAIT_S))
                if apply_mark(mark):
                    return "done", volley_record(rows[ctx["start"]:], st, goal, ctx["trim"], ctx)
            elif key in "+-[]":
                delta = {"+": ctx["step"], "-": -ctx["step"], "[": -10.0, "]": 10.0}[key]
                push()
                ctx["marks"].append(f"key {key}")
                set_trim(ctx["trim"] + delta, f"key {key}")
            elif key == "s":
                return "skip", None
            elif key == "b":
                return "back", None
            elif key == "r":
                return "redo", None
            elif key == "q":
                return "quit", None
            elif key == "f":
                ctx["fire"] = not ctx["fire"]
                rt.send(link, "fire " + ("on" if ctx["fire"] else "off"), lambda *_: None)
                screen.say(f"   fire {'on' if ctx['fire'] else 'off'}")
            elif key == "i":
                ctx["intake"] = not ctx["intake"]
                rt.send(link, "intake " + ("on" if ctx["intake"] else "off"), lambda *_: None)
                screen.say(f"   intake {'on' if ctx['intake'] else 'off'}")
        now = time.monotonic()
        if now - last_show >= LIVE_EVERY_S:
            last_show = now
            screen.line(f" stop {k + 1}/{n}  dist {fmt(num(st, 'dist'), 1)}  table {fmt(num(st, 'table_rpm'))}  "
                        f"trim {ctx['trim']:+.0f}  target {fmt(num(st, 'rpm_target'))}  wheel {fmt(num(st, 'rpm'))}  "
                        f"aimed {int(bool(st.get('aimed')))} ready {int(bool(st.get('wheel_ready')))}  "
                        f"balls {fmt(num(st, 'balls'))}  shots {fmt(num(st, 'shots'))}  "
                        f"scored {ctx['scored']}/{args.confirm}  last {ctx['last']}")
        time.sleep(0.05 / max(scale, 1.0) if scale > 1 else 0.05)


def fmt_pose(p):
    return f"({p[0]:.1f}, {p[1]:.1f}, {p[2]:.0f} deg)"


# ---------------------------------------------------------------- report and Java

def java_rows(text):
    """SHOT_RPM's rows in ShotTables.java: [(distance, rpm, comment)], and the block's (start, end) lines."""
    lines = text.splitlines()
    start = next((i for i, l in enumerate(lines) if re.search(r"double\[\]\[\]\s+SHOT_RPM\s*=\s*\{", l)), None)
    if start is None:
        raise ValueError("no 'double[][] SHOT_RPM = {' in the file")
    end = next((i for i in range(start + 1, len(lines)) if lines[i].strip().startswith("};")), None)
    if end is None:
        raise ValueError("SHOT_RPM's closing '};' not found")
    rows = []
    for l in lines[start + 1:end]:
        m = re.match(r"\s*\{\s*([-\d.]+)\s*,\s*([-\d.]+)\s*\},?\s*(//.*)?$", l)
        if m:
            rows.append((float(m.group(1)), float(m.group(2)), (m.group(3) or "").strip()))
    return rows, (start, end)


def date_text(when=None):
    when = when or datetime.now()
    return f"{when:%b} {when.day} {when.year}"


def row_comment(kind, record, old_comment, when):
    if kind == "measured":
        r = record
        shots = (f"{r['shots']} shots at {min(r['shot_rpms']):.0f} to {max(r['shot_rpms']):.0f} RPM"
                 if r["shot_rpms"] else "no shot counted")
        return (f"// measured {when} (Remote Tune lut): trim {r['trim']:+.0f}, {shots}, "
                f"{fmt(r['volts'], 2)} V, {r['angle_off_front']:.0f} deg off the front")
    if kind == "skipped":
        return f"// skipped {when} (Remote Tune lut): the old table at this distance"
    if kind == "resampled":
        return f"// moved {when} (Remote Tune lut) to keep the table in order: the old table at this distance"
    return old_comment


def java_block(rows, kinds, stops_by_row, old_comments, when):
    out = ["    public static double[][] SHOT_RPM = {"]
    for j, (d, v) in enumerate(rows):
        rec = stops_by_row.get(j, {}).get("record")
        comment = row_comment(kinds[j], rec, old_comments.get(j, ""), when)
        out.append(f"            {{{d:.1f}, {v:.0f}}},   {comment}".rstrip())
    out.append("    };")
    return out


def patch_java(path, block):
    text = Path(path).read_text(encoding="utf-8")
    _, (start, end) = java_rows(text)
    lines = text.splitlines()
    new = lines[:start] + block + lines[end + 1:]
    Path(path).write_text("\n".join(new) + ("\n" if text.endswith("\n") else ""), encoding="utf-8")


def flags(rows, kinds, old, stops_by_row):
    out = []
    for j, (d, v) in enumerate(rows):
        if kinds[j] != "measured":
            continue
        rec = stops_by_row[j]["record"]
        was = lookup(old, d)
        if abs(v - was) > FLAG_JUMP_RPM:
            out.append(f"row {j} ({d:.1f} in.): {v:.0f} is {v - was:+.0f} RPM from the old table there: check it again")
        if 0 < j < len(rows) - 1:
            (d0, v0), (d1, v1) = rows[j - 1], rows[j + 1]
            line = v0 + (v1 - v0) * (d - d0) / (d1 - d0)
            if (v < v0 and v < v1 or v > v0 and v > v1) and abs(v - line) > FLAG_BUMP_RPM:
                out.append(f"row {j} ({d:.1f} in.): {v:.0f} {'dips under' if v < line else 'bumps over'} its "
                           f"neighbours ({v0:.0f}, {v1:.0f}) by {abs(v - line):.0f} RPM: an odd shot?")
        if not rec["shots"]:
            out.append(f"row {j} ({d:.1f} in.): scored with no shot counted (was it judged on a real volley?)")
        if isinstance(rec["volts"], float) and math.isfinite(rec["volts"]) and rec["volts"] < FLAG_LOW_VOLTS:
            out.append(f"row {j} ({d:.1f} in.): battery {rec['volts']:.2f} V, under {FLAG_LOW_VOLTS:.1f}: "
                       "the wheel may have needed more than a full battery will")
    return out


def report(session, out, java_path, write, yes, ask):
    old = session["old_table"]
    rows, kinds, notes = desired_table(old, session["stops"])
    by_row = {s["row"]: s for s in session["stops"]}
    out("")
    out("SHOT_RPM, old -> new:")
    for j, ((d0, v0), (d, v)) in enumerate(zip(old, rows)):
        out(f"   row {j}: {d0:5.1f} in. {v0:5.0f}  ->  {d:5.1f} in. {v:5.0f}   ({kinds[j]})")
    for n in notes:
        out(f"   note: {n}")
    fl = flags(rows, kinds, old, by_row)
    out("FLAGS:" if fl else "flags: none")
    for f in fl:
        out(f"   {f}")
    old_comments = {}
    try:
        src_rows, _ = java_rows(Path(java_path).read_text(encoding="utf-8"))
        for j, (d, v) in enumerate(old):
            hit = next((c for sd, sv, c in src_rows if abs(sd - d) < 1e-6 and abs(sv - v) < 0.5), "")
            old_comments[j] = hit
    except (OSError, ValueError):
        pass
    block = java_block(rows, kinds, by_row, old_comments, date_text())
    out("")
    out(f"Paste into {Path(java_path).name} (or run again with --write):")
    for line in block:
        out(line)
    written = False
    if write:
        if yes or ask(f"   write this block into {java_path}? [y/N] ").strip().lower() == "y":
            patch_java(java_path, block)
            written = True
            out(f"   written: {java_path} (only the SHOT_RPM initializer changed)")
        else:
            out("   not written")
    return {"rows": rows, "kinds": kinds, "flags": fl, "block": block, "written": written}


# ---------------------------------------------------------------- the whole plan

def print_plan(session, missing, reach, out):
    s = session
    out(f"LUT plan: ShotTables.SHOT_RPM, {len(s['stops'])} stops near to far at the {s['cell']} cell "
        f"({s['goal'][0]:.2f}, {s['goal'][1]:.2f}), alliance {s['alliance']}, speed {s['speed']:.2f}, "
        f"fence {s['margin']:.1f} in. (+{EXTRA_MARGIN:.0f} at the stops)")
    out(f"   heading: the turret at {s['turret_mid']:.0f} deg, the middle of its {s['turret_limits'][0]:.0f} to "
        f"{s['turret_limits'][1]:.0f} deg travel, so the robot faces about away from the cell and drives forward")
    out(f"   aim shift {s['shift']:.1f} in., shots fire from {s['min']:.0f} to {s['max']:.0f} in., "
        f"step {s['step']:.0f} RPM, confirm {s['confirm']}, " + ("hands-free fire" if s["fire"] else "driver 1's RB fires"))
    out("   stop   dist  row  old row (in, rpm)  table there   pose (x, y, heading)        off front   drive")
    for i, st in enumerate(s["stops"]):
        d0, v0 = s["old_table"][st["row"]]
        out(f"   {i + 1:>3}  {st['distance']:5.1f}  {st['row']:>3}   {d0:5.1f}, {v0:5.0f}       "
            f"{lookup(s['old_table'], st['distance']):5.0f}      {fmt_pose(st['pose']):<26}  {st['angle']:5.0f} deg  "
            f"{st['length']:5.1f} in. {st['way']}" + (f"   [{st['status']}]" if st["status"] != "pending" else ""))
    for d in missing:
        out(f"   left out: {d:.1f} in. has no pose inside the fence on this half"
            + (f" (the farthest here is about {reach:.0f} in.)" if reach else ""))
    unassigned = sorted(set(range(len(s["old_table"]))) - {st["row"] for st in s["stops"]})
    if unassigned:
        out("   rows kept as they are (no stop): " + ", ".join(str(j) for j in unassigned))


def lut(link, args, out=print, ask=None, keys=None, scale=1.0, folder=None, java_path=None, live=True):
    """The shot-table plan. Returns the session dict (with "report" when anything was scored)."""
    folder = Path(folder or LUT_DIR)
    java_path = java_path or getattr(args, "java_file", None) or SHOT_TABLES_JAVA
    keys = keys or KeyReader()
    ask = ask or keys.ask
    screen = Screen(out, live)
    link.request("ping")
    st = rt.status(link)
    why = not_ready(st)
    if why:
        raise rt.Refused(why)
    margin = float(st.get("margin", rt.DEFAULT_MARGIN))
    cap = 1.0 if args.fast else SAFE_SPEED
    speed = min(args.speed or DEFAULT_SPEED, cap, st.get("max_speed", 1.0))
    live_table, tables = read_table(link)
    session = newest_unfinished(folder) if args.resume else None
    if args.resume and session is None:
        out(f"   no unfinished plan in {folder}: starting a new one")
    if session is not None:
        if session.get("cell") != st.get("cell") or session.get("alliance") != st.get("alliance"):
            raise rt.Refused(f"the saved plan is for the {session.get('cell')} cell on {session.get('alliance')}; the robot "
                             f"is at the {st.get('cell')} cell on {st.get('alliance')}: drive to that half or start a new plan")
        session["speed"] = speed
        missing, reach = [], None
        out(f"resuming {session['path']}")
    else:
        smin, smax = float(tables.get("SHOT_MIN_DISTANCE", rt.SHOT_MIN)), float(tables.get("SHOT_MAX_DISTANCE", rt.SHOT_MAX))
        shift = float(tables.get("AIM_SHIFT_IN", 2.0))
        try:
            turret = link.list("Turret")
        except tl.LinkError:
            turret = {}
        limits = turret_limits(turret)
        dists = plan_distances(smin, smax, args.stops, args.distances, len(live_table))
        stops, missing = plan_stops(st, dists, shift, limits, margin, args.angle)
        if not stops:
            raise rt.Refused("no stop fits inside the fence on this half: drive to the other half or lower the distances")
        rows = assign_rows([s["distance"] for s in stops], live_table)
        for s, r in zip(stops, rows):
            s["row"] = r
        reach = farthest_reachable(st, shift, limits, margin, smin, smax) if missing else None
        session = {"version": 1, "path": str(new_session_path(folder)), "started": datetime.now().isoformat(timespec="seconds"),
                   "finished": False, "alliance": st.get("alliance"), "cell": st.get("cell"),
                   "goal": [st["goal_x"], st["goal_y"]], "old_table": live_table, "min": smin, "max": smax, "shift": shift,
                   "turret_limits": list(limits), "turret_mid": (limits[0] + limits[1]) / 2, "margin": margin,
                   "speed": speed, "step": float(args.step), "confirm": int(args.confirm), "fire": not args.no_fire,
                   "trim": 0.0, "index": 0, "stops": stops}
    print_plan(session, missing, reach, out)
    if not args.yes:
        ask("   Field clear, everyone outside it, someone at the Driver Station ready to press Stop? "
            "Enter to start, Ctrl-C to stop. ")
    save_session(session)
    # Anything that would stop a shot or aim it elsewhere goes back to normal: the robot's own wheel, no auto
    # battery savers (wheelOff, aimFrom), and no up cell (one on the other half makes the robot pass, not shoot).
    for text in ("wheel release", "wheeloff off", "aimfrom off", "upcell none"):
        rt.send(link, text, lambda *_: None)
    link.capture_m = []
    link.ok("stream on")
    quit_early = False
    try:
        if any(s["status"] != "pending" for s in session["stops"]):
            want, _, _ = desired_table(session["old_table"], session["stops"])
            push_table(link, want, out)
            out("   the robot's SHOT_RPM set to the saved progress")
        k = next((i for i, s in enumerate(session["stops"]) if s["status"] == "pending"), len(session["stops"]))
        revisit = None
        while k < len(session["stops"]):
            stop = session["stops"][k]
            if stop["status"] != "pending" and revisit != k:
                k += 1
                continue
            session["index"] = k
            try:
                what, record = run_stop(link, session, k, args, screen, keys, ask, scale)
            except Quit:
                what, record = "quit", None
            revisit = None
            if what == "done":
                stop["status"], stop["record"] = "done", record
                session["trim"] = record["trim"]
                want, _, notes = desired_table(session["old_table"], session["stops"])
                writes = push_table(link, want, out)
                rt.send(link, "fire off", lambda *_: None)
                save_session(session)
                screen.say(f"   SCORED at {record['distance']:.1f} in.: row {stop['row']} = {want[stop['row']][1]:.0f} RPM "
                           f"(trim {record['trim']:+.0f}, {record['shots']} shots, {len(writes)} cells written), saved")
                for n in notes:
                    screen.say(f"   note: {n}")
                k += 1
            elif what == "skip":
                stop["status"], stop["record"] = "skipped", None
                want, _, _ = desired_table(session["old_table"], session["stops"])
                push_table(link, want, out)
                rt.send(link, "fire off", lambda *_: None)
                save_session(session)
                screen.say(f"   skipped {stop['distance']:.1f} in.: row {stop['row']} keeps the old table there "
                           f"({want[stop['row']][1]:.0f} RPM)")
                k += 1
            elif what == "back":
                rt.send(link, "fire off", lambda *_: None)
                k = max(0, k - 1)
                revisit = k
                screen.say(f"   back to stop {k + 1}")
            elif what == "redo":
                rt.send(link, "fire off", lambda *_: None)
                revisit = k
                screen.say(f"   redo stop {k + 1}")
            else:
                quit_early = True
                break
        session["finished"] = all(s["status"] != "pending" for s in session["stops"])
    finally:
        screen.say("")
        for text in ("fire off", "intake off", "trim reset", "stop"):
            try:
                rt.send(link, text, lambda *_: None)
            except (rt.Refused, tl.LinkError) as e:
                out(f"   '{text}' failed: {e}")
        try:
            link.request("stream off")
        except tl.LinkError:
            pass
        rows, link.capture_m = link.capture_m or [], None
        save_session(session)
        try:
            path = rt.save_moveshot(rt.meta_lines(link, "lut", st.get("alliance", "?")), rows, "lut",
                                    getattr(args, "folder", None))
            out(f"   saved {len(rows)} move shot rows to {path}")
        except (tl.LinkError, OSError) as e:
            out(f"   move shot rows not saved: {e}")
        out(f"   progress: {session['path']}" + ("" if session["finished"] else "  (unfinished: --resume goes on)"))
    if quit_early:
        scored = sum(s["status"] == "done" for s in session["stops"])
        out(f"   quit: {scored} scored row(s) are on the robot now (lost at app restart); lut --resume goes on"
            if scored else "   quit: nothing scored yet; lut --resume goes on from the first stop")
    if any(s["status"] == "done" for s in session["stops"]):
        session["report"] = report(session, out, java_path, args.write, args.yes, ask)
    return session


# ---------------------------------------------------------------- self-test (run by remote_tune.py --selftest)

class ScriptedHuman:
    """Stands in for the people at the field: judges each finished volley against a made-up best RPM (truth),
    marks it on gamepad 2 (the fake robot's mark) or with the laptop keys, and skips or quits where the
    script says. script: {stop index: "gamepad" | "gamepad-scrap" | "keys" | "skip" | "quit"}."""

    def __init__(self, robot, script, truth):
        self.robot, self.script, self.truth = robot, script, truth
        self.acted_t, self.scrapped, self.log = -1.0, set(), []

    def poll(self, ctx):
        k = ctx["stop"]
        how = self.script.get(k, "gamepad")
        if how == "skip":
            return ["s"]
        if how == "quit":
            return ["q"]
        robot = self.robot
        now = robot.sim.t
        if how == "gamepad-scrap" and k not in self.scrapped:
            # A wrong "long" first, then scrap: the trim must come back.
            if not self.log or self.log[-1][0] != ("wrong", k):
                self.log.append((("wrong", k), now))
                robot.pending_marks.append(5)
                self.acted_t = now
                return []
            if now - self.acted_t > 0.5:
                self.scrapped.add(k)
                robot.pending_marks.append(6)
                self.acted_t = now
            return []
        done = [v for v in robot.volleys if v["t"] > self.acted_t + 0.5 and v["end"] < now - 0.1
                and abs(v["trim"] - robot.trim_rpm) < 0.5]
        if not done:
            return []
        v = done[-1]
        diff = v["rpm_target"] - self.truth(v["distance"])
        mark = 4 if diff < -25 else 5 if diff > 25 else 1
        self.acted_t = now
        self.log.append((k, round(v["distance"], 1), round(v["rpm_target"]), mark))
        if how == "keys":
            return [{4: "+", 5: "-", 1: "g"}[mark]]
        robot.pending_marks.append(mark)
        return []

    def ask(self, prompt):
        return "q"


def selftest_lut(robot_class, check, folder):
    """lut end to end on the fake robot: plan, marks and keys, a scrap, a skip, quit and resume, the table's write
    order, the Java block and --write on a copy of ShotTables.java."""
    from types import SimpleNamespace
    import random
    print("lut: the table's write order")
    rng = random.Random(3)
    ok = True
    for _ in range(300):
        n = rng.randint(2, 9)
        live = sorted(rng.sample(range(20, 100), n))
        want = sorted(rng.sample(range(20, 100), n))
        live = [[float(d), 3000.0] for d in live]
        want = [[float(d), float(rng.randint(3000, 4000))] for d in want]
        cur = [list(r) for r in live]
        for j, c, v in table_writes(live, want):
            cur[j][c] = v
            ok = ok and increasing(cur)
        ok = ok and cur == want
    check("300 random tables: every write keeps the distances increasing, and ends at the target", ok)
    check("a trim at 0 on the robot is a relocalize's reset, anything else driver 2's stick",
          robot_trim_change(40.0, 0.0) == "reset" and robot_trim_change(40.0, 55.5) == "moved"
          and robot_trim_change(40.0, 40.2) is None and robot_trim_change(0.0, 0.0) is None
          and robot_trim_change(40.0, math.nan) is None)
    old = [[30.0, 3365], [33.0, 3245], [38.0, 3195], [50.0, 3260], [69.0, 3705], [82.2, 3845]]
    stops = [{"row": 2, "status": "done", "distance": 40, "record": {"distance": 55.0, "rpm_target": 3300}}]
    rows, kinds, _ = desired_table(old, stops)
    check("a measured row past its neighbours moves them (re-read from the old table), in order",
          increasing(rows) and kinds[3] == "resampled" and abs(rows[3][1] - lookup(old, rows[3][0])) < 1, str(rows))

    old_table = [list(map(float, r)) for r in sot.DEFAULTS["SHOT_RPM"]]

    def truth(d):
        return lookup(old_table, d) + (60 if d < 38 else 130 if d < 50 else -45)

    java = Path(folder) / "ShotTables.java"
    java.write_text(SHOT_TABLES_JAVA.read_text(encoding="utf-8"), encoding="utf-8")
    original = java.read_text(encoding="utf-8")
    lut_folder = Path(folder) / "lut"
    base = dict(fast=False, speed=None, stops=5, distances=None, angle=15.0, step=40.0, confirm=1, no_fire=False,
                yes=True, write=True, java_file=str(java), folder=str(folder))
    robot = robot_class()
    lines = []
    try:
        link = tl.Link("127.0.0.1", robot.port)
        human = ScriptedHuman(robot, {0: "gamepad-scrap", 1: "keys", 2: "skip", 3: "quit"}, truth)
        t0 = time.monotonic()
        first = lut(link, SimpleNamespace(resume=False, **base), out=lines.append, ask=human.ask, keys=human,
                    scale=robot.speed, folder=lut_folder, java_path=java, live=False)
        link.close()
        plan = [l for l in lines if l.startswith("LUT plan") or l.startswith("   ")][:16]
        print("   | " + "\n   | ".join(l for l in lines[:lines.index(next(l for l in lines if l.startswith("stop 1/")))]
                                     if l and not l.startswith("resuming")))
        statuses = [s["status"] for s in first["stops"]]
        check(f"run 1: scored, scored (keys), skipped, quit ({time.monotonic() - t0:.0f} s real)",
              statuses[:4] == ["done", "done", "skipped", "pending"] and not first["finished"], str(statuses))
        check("run 1: progress saved, unfinished", Path(first["path"]).exists()
              and not json.loads(Path(first["path"]).read_text(encoding="utf-8"))["finished"])
        check("the plan left out what doesn't fit and said so", any("left out" in l for l in plan) or len(first["stops"]) == 5)
        cmds = robot.commands
        after = cmds[cmds.index("trim rpm -40"):] if "trim rpm -40" in cmds else []
        check("scrap put the trim back", "trim rpm 0" in after)
        rec0, rec1 = first["stops"][0]["record"], first["stops"][1]["record"]
        sent = [c for c in cmds if c.startswith("trim rpm")]
        check("the trim carries to the next stop", f"trim rpm {rec0['trim']:.0f}" in sent[sent.index("trim rpm 0") + 1:],
              f"stop 1 scored at {rec0['trim']:+.0f}")
        check("keys + and g worked (stop 2 scored above the carried trim)", rec1["trim"] > rec0["trim"]
              and "key +" in rec1["marks"], str(rec1["marks"]))
        check("every exit: fire off, intake off, trim reset, stop", cmds[-4:] == ["fire off", "intake off", "trim reset", "stop"],
              str(cmds[-4:]))
        check("skipped stop: the old table's value at its planned distance",
              abs(json.loads(robot.fields["ShotTables"]["SHOT_RPM"])[first["stops"][2]["row"]][1]
                  - round(lookup(old_table, first["stops"][2]["distance"]))) < 0.5)

        lines.clear()
        link = tl.Link("127.0.0.1", robot.port)
        human.script = {3: "gamepad"}
        second = lut(link, SimpleNamespace(resume=True, **base), out=lines.append, ask=human.ask, keys=human,
                     scale=robot.speed, folder=lut_folder, java_path=java, live=False)
        link.close()
        check("run 2 (--resume): the same file, the rest scored, finished", second["path"] == first["path"]
              and second["finished"] and second["stops"][3]["status"] == "done")
        done = [s for s in second["stops"] if s["status"] == "done"]
        check("each scored row within 30 RPM of the truth",
              all(abs(s["record"]["rpm_target"] - truth(s["record"]["distance"])) <= 30 for s in done),
              ", ".join(f"{s['record']['distance']:.1f} in. {s['record']['rpm_target']:.0f} vs {truth(s['record']['distance']):.0f}"
                        for s in done))
        check("the robot's table was never out of order", not robot.order_broken and len(robot.table_history) > 4,
              f"{len(robot.table_history)} writes, broken {robot.order_broken[:3]}")
        rep = second["report"]
        live_now = json.loads(robot.fields["ShotTables"]["SHOT_RPM"])
        check("the robot's table is the report's", all(abs(a[0] - b[0]) < 1e-6 and abs(a[1] - b[1]) < 0.5
                                                       for a, b in zip(live_now, rep["rows"])))
        block = "\n".join(rep["block"])
        check("Java block: a measured comment per scored row, one skipped",
              block.count("(Remote Tune lut): trim") == len(done) and block.count("// skipped") == 1, block)
        patched = java.read_text(encoding="utf-8")
        rows, (a, b) = java_rows(patched)
        _, (a0, b0) = java_rows(original)
        o_lines, p_lines = original.splitlines(), patched.splitlines()
        check("--write: SHOT_RPM in the file is the new table, nothing else changed",
              rep["written"] and [(round(d, 1), round(v)) for d, v, _ in rows] == [(round(d, 1), round(v)) for d, v in rep["rows"]]
              and o_lines[:a0] == p_lines[:a] and o_lines[b0 + 1:] == p_lines[b + 1:])
        check("the session's move shot rows saved", any("remote-lut" in p.name for p in Path(folder).glob("moveshot-*.csv")))
        print("   | " + "\n   | ".join(l for l in lines if l.startswith("SHOT_RPM") or l.startswith("   row")
                                     or l.startswith("FLAGS") or l.startswith("flags")))
    finally:
        robot.close()
