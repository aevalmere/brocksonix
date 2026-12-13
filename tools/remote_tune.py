#!/usr/bin/env python3
"""Remote Tune from the laptop, over the tune link (the "Remote Tune" OpMode, RemoteTune.java): drive the
robot through tuning drills, tune the flywheel, fill the shot table, or send it any command.

    python tools/remote_tune.py status
    python tools/remote_tune.py goto X Y H [--speed 0.5]      # field inches and degrees, the pose's frame
    python tools/remote_tune.py turn H
    python tools/remote_tune.py stop
    python tools/remote_tune.py do <cmd words...>             # any command, prints the reply: do run shootAll
    python tools/remote_tune.py drill lag [--from x,y,h --to x,y,h] [--reps 6] [--speed 0.6]
    python tools/remote_tune.py drill spin [--at x,y] [--reps 4]
    python tools/remote_tune.py drill turnmodel [--at x,y] [--reps 2] [--seconds 1.5] [--dwell 1.0]
    python tools/remote_tune.py drill across|radial [--reps 5] [--fire] [--yes]
    python tools/remote_tune.py apply [--yes]                 # set the last drill's recommendations
    python tools/remote_tune.py shooter [--rounds 3] [--yes]  # flywheel autotune through "wheel ..." commands
    python tools/remote_tune.py lut [--stops N | --distances a,b,c] [--resume] [--write] [--yes]
    python tools/remote_tune.py session                       # guided: checks, shooter, lut, drills
    python tools/remote_tune.py --selftest                    # no robot: a fake robot on this computer
Options: --host (192.168.43.1), --port (8765), --adb-forward, --speed, --dwell; python tools/remote_tune.py -h
lists them all.

Before anything moves: Remote Tune running and started, the field clear, everyone outside it, driver 2
has relocalized, and someone at the Driver Station ready to press Stop (that is the stop). Driver 1's
sticks take over at once, Circle kills (Circle again to release). RemoteTune.REQUIRE_DEAD_MAN and
REQUIRE_FIRE_ARM are off by default; only with REQUIRE_DEAD_MAN on (Panels) does driver 1 hold RT
through a drill, and only with REQUIRE_FIRE_ARM on does driver 1 arm remote fire (Square). Pass --speed
0.7 or less: at full speed this robot tips when it brakes from driving backward. One second without a
line from the laptop (it pings) or a lost link: the robot holds, fire and intake go off, a laptop wheel
override goes back to the robot's own wheel logic, and a running task is cancelled.

do:     "do <words>" sends "cmd <words>" and prints the reply, e.g. do run shootAll, do run backUp inches=4
        headingDeg=180, do cancel, do wheel target 3200, do wheel release, do trim rpm 40, do mark 1,
        do zonefire on, do upcell far, do relocalize NEAR_RIGHT, do aimfrom 60 120 90, do wheeloff on.
        Always accepted: status, stop, fire off, intake off, wheel off, wheel release, cancel,
        zonefire off, unjam off. Anything else is refused before Start and while killed; hold, drive,
        turn, spin, intake on, flower, fire on, relocalize and run backUp also while driver 1 drives.
shooter: tune_link.py's autotune (baseline, staircase, fit, rounds; see tune_link.py) on Remote Tune:
        "wheel power/target/off/phase" instead of Shooter Tune's bare verbs, wheel released at the end,
        on an error and on Ctrl-C. Same options as tune_link autotune (--rounds, --targets, --hold, ...).
lut:    the shot table, ShotTables.SHOT_RPM (TUNING_GUIDE step 7): the tool drives to one stop per row,
        near to far, fires what the human drops in, and the human only judges (gamepad 2 marks or keys:
        Enter scored, + - by the step, [ ] by 10, s skip, b back, r redo, f fire, i intake, q quit).
        Short/long marks bisect the trim; a scored stop is written into the robot's table at once and
        saved to .claude/lut/ (--resume goes on). At the end: old -> new, flags, and the Java block
        (--write patches ShotTables.java). Details in tools/remote_lut.py.
session: status checks, then shooter (asked, default no), lut (default yes), then each drill offered.

lag:    back and forth between two poses at full acceleration with hard stops: Pedro's velocity
        lag (VELOCITY_LATENCY_SEC) and the MotionPredictor search in sotm_tune.py.
spin:   turns on the spot, left and right (Pedro turns: the log's turn_power stays NaN).
turnmodel: spins on the spot through the sticks' path ("cmd spin"), at turn power 0.4, 0.7 and 1.0,
        each way, --seconds each, then stands still --dwell: fills turn_power, so sotm_tune.py's A4
        fits TurnPredictor (MAX_TURN_RATE_DEG_PER_SEC, TURN_TIME_CONSTANT_SEC).
across: passes across the front of the cell on the robot's half; radial: toward and away from it.
        The line comes from the cell (Remote Tune's status) and the same geofence as the robot's,
        is printed, and waits for Enter unless --yes. With --fire, driver 2 marks each volley as in
        Move Shot Tune.
After each drill the "m" rows streamed by the robot are saved as a move-shot log in
.claude/moveshotlogs/ and sotm_tune.py analyzes them; its recommendations are kept for "apply",
which shows each old -> new value and sets it on the robot (ShotSolver., TurnPredictor., DrivePredictor.,
ShotTables.). The robot streams 26 columns per "m" row since Dec 13 2026 (22 before): both are taken, and
captures are saved with all 26 (an old row's last four as nan, nan, nan, 0).
Every drill pings first, sends stop at the end however it ends (Ctrl-C too), and prints why the
robot refused a command. The robot checks everything again itself; this tool's checks only give the
reason sooner.

Status keys (cmd status; every number is read as a float): x y h vx vy omega motion busy left trusted nan
started armed fire_armed fire intake flower killed driver alliance cell goal_x goal_y margin max_speed
dist rpm_target rpm rpm_trim turret_trim table_rpm aimed wheel_ready feeding shots balls volts
wheel (ROBOT|POWER|TARGET|OFF) zonefire upcell task last_task loop_ms, and note last.

Stdlib and numpy only.
"""
import argparse
import json
import math
import queue
import socket
import sys
import tempfile
import threading
import time
from datetime import datetime
from pathlib import Path
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import sotm_tune as sot  # noqa: E402  (needs the path above)
import tune_link as tl  # noqa: E402

# remote_lut imports this file as "remote_tune"; run as a script it is "__main__". One module either way,
# so an exception raised there (Refused) is the same class caught here.
sys.modules.setdefault("remote_tune", sys.modules[__name__])

# Field.java, AgateFlow.java and FieldZones.java.
SIZE = 141.5
ROBOT_FRONT, ROBOT_BACK, ROBOT_HALF_WIDTH = 7.99, 5.72, 5.87
RED_HIVE_X = 58.0
ROBOT_HEIGHT, FRAME_WIDTH, FRAME_DEPTH, FOOT_BAR_WIDTH, PIVOT_HEIGHT, LEG_THICKNESS = \
    12.73597, 49.46, 38.95, 2.0, 43.95, 1.2
FLOWER_ALONG_WALL, FLOWER_DEPTH, FLOWER_WIDTH = 47.3, 4.9, 6.7
SHOT_MIN, SHOT_MAX = 30.0, 82.0          # ShotTables.SHOT_MIN_DISTANCE / SHOT_MAX_DISTANCE
DEFAULT_MARGIN = 6.0                     # RemoteTune.FENCE_MARGIN_IN
TURN_FINISH = 0.8                        # RemoteTune.TURN_FINISH
START_SLACK = 0.05                       # Geofence.START_SLACK
STEP_IN, STEP_RAD = 1.0, math.radians(5)
RECS_FILE = "remote-recommendations.json"
MAX_SPIN_SEC, SPIN_LEAD_SEC, SPIN_COAST_SEC = 3.0, 0.25, 1.0   # RemoteTune's
TURNMODEL_POWERS = (0.4, 0.7, 1.0)
ARRIVED_IN, ARRIVED_DEG = 3.0, 12.0
WHEEL_MAX_POWER, WHEEL_MAX_RPM = 1.0, 4500.0   # RemoteTune.MAX_WHEEL_POWER, MAX_WHEEL_RPM (not on the link's list)
RUN_NAMES = ("shoot", "shootAll", "shootAllWithRetry", "shootPreload", "shootContinuous", "flowerDown", "flowerUp",
             "waitUntilFull", "unjam", "backUp", "settle")   # TeamZenithRobot's named commands


class Refused(Exception):
    """The robot (or this tool's own fence check) said no. The message is the reason."""


# ---------------------------------------------------------------- the geofence (Geofence.java)

def rect(x1, y1, x2, y2):
    return [(x1, y1), (x2, y1), (x2, y2), (x1, y2)]


def spin_180(poly):
    """Alliance.fromRed for blue: a 180 degree spin about the field center."""
    return [(SIZE - x, SIZE - y) for x, y in poly]


def frame_end():
    """FieldZones.frameEnd for the red end."""
    center = SIZE / 2
    up = ROBOT_HEIGHT / PIVOT_HEIGHT
    pivot = center - RED_HIVE_X
    legs_out = FRAME_WIDTH / 2 + (pivot - FRAME_WIDTH / 2) * up
    legs_in = legs_out - LEG_THICKNESS
    spread = FRAME_DEPTH / 2 * (1 - up)
    outside = center - FRAME_WIDTH / 2
    inside = outside + FOOT_BAR_WIDTH
    legs = center - legs_in
    bar_front, bar_back = center - FRAME_DEPTH / 2, center + FRAME_DEPTH / 2
    leg_front, leg_back = center - spread, center + spread
    return [(outside, bar_front), (inside, bar_front), (legs, leg_front), (legs, leg_back),
            (inside, bar_back), (outside, bar_back)]


def field_zones():
    half = FLOWER_WIDTH / 2
    red_wall = rect(0, FLOWER_ALONG_WALL - half, FLOWER_DEPTH, FLOWER_ALONG_WALL + half)
    far_wall = rect(FLOWER_ALONG_WALL - half, SIZE - FLOWER_DEPTH, FLOWER_ALONG_WALL + half, SIZE)
    return [("HIVE frame, red end", frame_end()), ("HIVE frame, blue end", spin_180(frame_end())),
            ("FLOWER, red wall", red_wall), ("FLOWER, far wall", far_wall),
            ("FLOWER, blue wall", spin_180(red_wall)), ("FLOWER, audience wall", spin_180(far_wall))]


ZONES = field_zones()


def outline(x, y, h):
    """The robot's rectangle, counter-clockwise, like Zone.outlineDistance."""
    c, s = math.cos(h), math.sin(h)
    along = (ROBOT_FRONT, -ROBOT_BACK, -ROBOT_BACK, ROBOT_FRONT)
    across = (ROBOT_HALF_WIDTH, ROBOT_HALF_WIDTH, -ROBOT_HALF_WIDTH, -ROBOT_HALF_WIDTH)
    return [(x + a * c - b * s, y + a * s + b * c) for a, b in zip(along, across)]


def _seg_dist(p, a, b):
    ex, ey = b[0] - a[0], b[1] - a[1]
    t = max(0.0, min(1.0, ((p[0] - a[0]) * ex + (p[1] - a[1]) * ey) / (ex * ex + ey * ey)))
    return math.hypot(p[0] - a[0] - t * ex, p[1] - a[1] - t * ey)


def poly_room(a, b):
    """Room between two convex polygons; negative: how deep they overlap (separating axes)."""
    gap = -math.inf
    for p in (a, b):
        for i in range(len(p)):
            (x1, y1), (x2, y2) = p[i], p[(i + 1) % len(p)]
            length = math.hypot(x2 - x1, y2 - y1)
            if length < 1e-12:
                continue
            nx, ny = (y2 - y1) / length, -(x2 - x1) / length
            pa = [q[0] * nx + q[1] * ny for q in a]
            pb = [q[0] * nx + q[1] * ny for q in b]
            gap = max(gap, min(pb) - max(pa), min(pa) - max(pb))
    if gap <= 0:
        return gap
    best = math.inf
    for p, q in ((a, b), (b, a)):
        for pt in p:
            for i in range(len(q)):
                best = min(best, _seg_dist(pt, q[i], q[(i + 1) % len(q)]))
    return best


def rooms(x, y, h):
    """(name, room) for the four walls and every zone, at this pose."""
    box = outline(x, y, h)
    out = [("wall red", min(p[0] for p in box)), ("wall blue", min(SIZE - p[0] for p in box)),
           ("wall audience", min(p[1] for p in box)), ("wall far", min(SIZE - p[1] for p in box))]
    return out + [(name, poly_room(box, poly)) for name, poly in ZONES]


def bad(pose):
    return pose is None or not all(math.isfinite(v) for v in pose)


def check_pose(pose, margin):
    """None if the whole outline at pose (x, y, heading radians) keeps margin from everything; else why."""
    if bad(pose):
        return "the target has a NaN"
    for name, room in rooms(*pose):
        if room < margin:
            return f"the robot there would be {room:.1f} in. from {name} (needs {margin:.1f})"
    return None


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def check_move(start, end, turn_finish, margin):
    """Geofence.checkMove: a straight line, turning the short way, done by turn_finish of the way."""
    if bad(start):
        return "the robot's pose has a NaN"
    why = check_pose(end, margin)
    if why:
        return why
    dx, dy = end[0] - start[0], end[1] - start[1]
    turn = wrap(end[2] - start[2])
    steps = max(1, math.ceil(max(math.hypot(dx, dy) / STEP_IN, abs(turn) / STEP_RAD)))
    first = dict(rooms(*start))
    floors = {n: (r - START_SLACK if r < margin else margin) for n, r in first.items()}
    for i in range(1, steps + 1):
        t = i / steps
        h = start[2] + turn * min(1.0, t / max(turn_finish, 1e-6))
        for name, room in rooms(start[0] + t * dx, start[1] + t * dy, h):
            if room < floors[name]:
                if first[name] < margin:
                    return f"the robot starts {first[name]:.1f} in. from {name} and the way there comes closer ({room:.1f})"
                return f"the way there passes {room:.1f} in. from {name} (needs {margin:.1f})"
    return None


def check_spin(pose, margin):
    """Geofence.checkSpin: a whole turn on the spot at pose."""
    if bad(pose):
        return "the robot's pose has a NaN"
    first = dict(rooms(*pose))
    floors = {n: (r - START_SLACK if r < margin else margin) for n, r in first.items()}
    steps = math.ceil(2 * math.pi / STEP_RAD)
    for i in range(1, steps + 1):
        for name, room in rooms(pose[0], pose[1], pose[2] + 2 * math.pi * i / steps):
            if room < floors[name]:
                if first[name] < margin:
                    return f"the robot starts {first[name]:.1f} in. from {name} and a spin on the spot comes closer ({room:.1f})"
                return f"a spin on the spot comes {room:.1f} in. from {name} (needs {margin:.1f})"
    return None


# ---------------------------------------------------------------- talking to Remote Tune

def parse_status(reply):
    """'ok status x=1 y=2 ... note=free text' -> dict (numbers as floats)."""
    text = reply[3:] if reply.startswith("ok ") else reply
    text, _, note = text.partition(" note=")
    out = {"note": note}
    for word in text.split()[1:]:
        k, _, v = word.partition("=")
        out[k] = tl.parse_value(v)
    return out


def status(link):
    reply = link.request("cmd status")
    if not reply.startswith("ok"):
        raise Refused(f"status refused: {reply} (is Remote Tune the OpMode running?)")
    return parse_status(reply)


def pose_of(st):
    return (st["x"], st["y"], math.radians(st["h"]))


def send(link, text, out=print):
    """One command; an "err" reply raises Refused with the robot's reason."""
    reply = link.request(f"cmd {text}")
    if not reply.startswith("ok"):
        raise Refused(f"the robot refused '{text}': {reply[4:] if reply.startswith('err ') else reply}")
    out(f"   {text}: {reply[3:]}")
    return reply


def wait_idle(link, seconds, scale=1.0):
    """Polls status until the drive or turn is over. scale: robot seconds per real second (the fake)."""
    deadline = time.monotonic() + max(5.0, seconds / scale * 2)
    while True:
        st = status(link)
        if not st.get("busy"):
            return st
        if time.monotonic() > deadline:
            raise Refused(f"still busy after {seconds:.0f} s: {st.get('note')}")
        time.sleep(0.05)


def goto(link, pose_deg, speed, margin, scale=1.0, out=print):
    """Drives to (x, y, heading degrees) and waits. Raises Refused if refused or it didn't get there."""
    st = status(link)
    target = (pose_deg[0], pose_deg[1], math.radians(pose_deg[2]))
    here = pose_of(st)
    why = check_pose(target, margin)
    if why:
        raise Refused(f"not sent (fence): {why}")
    send(link, f"drive {pose_deg[0]:.2f} {pose_deg[1]:.2f} {pose_deg[2]:.1f} {speed:.2f}", out)
    length = math.hypot(target[0] - here[0], target[1] - here[1])
    st = wait_idle(link, 2.0 + length / (40 * speed), scale)
    miss = math.hypot(st["x"] - target[0], st["y"] - target[1])
    if miss > ARRIVED_IN or abs(wrap(math.radians(st["h"]) - target[2])) > math.radians(ARRIVED_DEG):
        raise Refused(f"did not get there ({miss:.1f} in. off, heading {st['h']:.0f} deg): {st.get('note')}")
    return st


def stand_still(link, seconds, scale=1.0):
    """Waits seconds of robot time, asking for status all the while so the robot's silence stop doesn't trip."""
    end = time.monotonic() + seconds / scale
    while time.monotonic() < end:
        status(link)
        time.sleep(0.05)


def turn_to(link, heading_deg, margin, scale=1.0, out=print):
    st = status(link)
    here = pose_of(st)
    why = check_move(here, (here[0], here[1], math.radians(heading_deg)), 1.0, margin)
    if why:
        raise Refused(f"not sent (fence): {why}")
    send(link, f"turn {heading_deg:.1f}", out)
    st = wait_idle(link, 4.0, scale)
    if abs(wrap(math.radians(st["h"] - heading_deg))) > math.radians(ARRIVED_DEG):
        raise Refused(f"did not finish the turn: {st.get('note')}")
    return st


# ---------------------------------------------------------------- drill lines

def cell_frame(st):
    """The cell on the robot's half (status goal_x, goal_y), the way its opening faces along y
    (+1 for the far cell), and the way toward the field's middle along x."""
    goal = (st["goal_x"], st["goal_y"])
    out_y = 1.0 if st.get("cell") == "FAR" else -1.0
    in_x = 1.0 if goal[0] < SIZE / 2 else -1.0
    return goal, out_y, in_x


def in_range(p, goal):
    return SHOT_MIN + 2 <= math.hypot(p[0] - goal[0], p[1] - goal[1]) <= SHOT_MAX - 2


def line_ok(a, b, goal, margin):
    return (check_pose(a, margin) is None and check_pose(b, margin) is None and in_range(a, goal) and in_range(b, goal)
            and check_move(a, b, TURN_FINISH, margin) is None and check_move(b, a, TURN_FINISH, margin) is None)


def across_line(st, margin):
    """A line along x in front of the cell, both ends in shooting range and inside the fence."""
    goal, out_y, _ = cell_frame(st)
    h = 0.0
    for d in (40, 38, 42, 36, 44, 34, 46, 32, 48, 50):
        y = goal[1] + out_y * d
        for span in (36, 32, 28, 24, 20, 16):
            a, b = (goal[0] - span, y, h), (goal[0] + span, y, h)
            if line_ok(a, b, goal, margin):
                return a, b
    return None


def radial_line(st, margin):
    """A line straight out from the cell at 45 degrees toward the field's middle, facing the cell."""
    goal, out_y, in_x = cell_frame(st)
    ux, uy = in_x * math.sqrt(0.5), out_y * math.sqrt(0.5)
    h = math.atan2(-uy, -ux)
    for near in (34, 36, 38, 40):
        for far in (64, 60, 56, 52, 48):
            a = (goal[0] + ux * far, goal[1] + uy * far, h)
            b = (goal[0] + ux * near, goal[1] + uy * near, h)
            if line_ok(a, b, goal, margin):
                return a, b
    return None


def deg(p):
    return (p[0], p[1], math.degrees(p[2]))


def parse_pose(text, n=3):
    parts = [float(v) for v in text.split(",")]
    if len(parts) != n:
        raise argparse.ArgumentTypeError(f"want {n} numbers like 30,100" + (",0" if n == 3 else ""))
    return tuple(parts)


# ---------------------------------------------------------------- saving and analysis

def meta_lines(link, label, alliance):
    """The '#' lines MoveShotLog writes (Robot.recordMoveShot's settings), read from the robot now."""
    solver, tp = link.list("ShotSolver"), link.list("TurnPredictor")
    turret, tables, shooter = link.list("Turret"), link.list("ShotTables"), link.list("Shooter")

    def table(value):
        return ";".join(f"{d}:{v}" for d, v in json.loads(value))

    meta = {k: solver[k] for k in ("LEAD", "PREDICT", "TURRET_LATENCY_SEC", "RELEASE_LATENCY_SEC", "VELOCITY_LATENCY_SEC",
                                   "USE_ACCEL", "ACCEL_FILTER", "MAX_ACCEL", "MAX_ANGULAR_ACCEL", "LEAD_ITERATIONS")
            if k in solver}
    # The Dec 13 2026 ShotSolver's settings (Robot.recordMoveShot's order). A robot app from before then has none of
    # them, and sotm_tune then replays the capture with the old solver, as it should.
    meta.update({k: solver[k] for k in sot.NEW_KEYS if not k.startswith("DP_") and k in solver})
    try:
        drive = link.list("DrivePredictor")
    except Exception:           # an app from before Dec 13 2026: TuneLink doesn't list it
        drive = {}
    for k in ("ENABLED", "MAX_FORWARD_SPEED", "MAX_STRAFE_SPEED", "TIME_CONSTANT_SEC"):
        if k in drive and "MOTION_GATE" in meta:
            meta["DP_" + k] = drive[k]
    for k in ("ENABLED", "LEAD_SEC", "MAX_TURN_RATE_DEG_PER_SEC", "TURN_TIME_CONSTANT_SEC"):
        if k in tp:
            meta["TP_" + k] = tp[k]
    if "TURRET_DEG_PER_SEC" in turret:
        meta["TURRET_DEG_PER_SEC"] = turret["TURRET_DEG_PER_SEC"]
    if "AIM_SHIFT_IN" in tables:
        meta["AIM_SHIFT_IN"] = tables["AIM_SHIFT_IN"]
    for k in ("SHOT_RPM", "SHOT_FLIGHT_TIME"):
        if k in tables:
            meta[k] = table(tables[k])
    if "RPM_TOLERANCE" in shooter:
        meta["RPM_TOLERANCE"] = shooter["RPM_TOLERANCE"]
    lines = [f"# {k}={tl.plain(v) if not isinstance(v, str) else v}" for k, v in meta.items()]
    return lines + [f"# alliance={alliance}", f"# tag=remote-{label}"]


def number(v, decimals):
    return f"{v:.{decimals}f}" if math.isfinite(v) else "nan"


def save_moveshot(meta, rows, label, folder=None):
    folder = Path(folder or sot.LOCAL_LOG_DIR)
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / f"moveshot-{datetime.now():%Y%m%d-%H%M%S}-remote-{label}.csv"
    n = 1
    while path.exists():
        n += 1
        path = folder / f"moveshot-{datetime.now():%Y%m%d-%H%M%S}-remote-{label}-{n}.csv"
    lines = list(meta) + [",".join(sot.COLUMNS)]
    for r in rows:
        # 26 columns from a robot app since Dec 13 2026, 22 from an older one (the last four filled in).
        if not sot.row_ok(r):
            continue
        lines.append(",".join(number(v, sot.LOG_DECIMALS[c]) if c in sot.LOG_DECIMALS else str(int(v) if math.isfinite(v) else 0)
                              for c, v in zip(sot.COLUMNS, sot.full_row(r))))
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return path


def plain_json(v):
    if isinstance(v, (np.bool_, bool)):
        return bool(v)
    if isinstance(v, (np.integer,)):
        return int(v)
    if isinstance(v, (np.floating, float)):
        return float(v)
    if isinstance(v, (list, tuple)):
        return [plain_json(x) for x in v]
    return v


def analyze(path, out=print, folder=None):
    """sotm_tune's analysis on one capture; keeps its recommendations for apply. Returns them and sotm_tune's result."""
    result = sot.analyze(path, SimpleNamespace(plot=False))
    recs = [{k: plain_json(v) for k, v in r.items()} for r in result["recommendations"]]
    keep = Path(folder or sot.LOCAL_LOG_DIR) / RECS_FILE
    keep.write_text(json.dumps({"log": str(path), "recommendations": recs}, indent=1), encoding="utf-8")
    out("")
    out(f"RECOMMENDED ({len(recs)}), kept in {keep} for 'apply':")
    for r in recs:
        out(f"   {r['cls']}.{r['name']}: {r['old']} -> {r['new']}   ({r['why']}; {r['confidence']})")
        alt = r.get("alternative")
        if alt:
            out(f"      or instead (not both, and not set by apply): {alt['cls']}.{alt['name']}: {alt['old']} -> {alt['new']}")
    if not recs:
        out("   nothing to change from this drill")
    return recs, result


def apply(link, yes, folder=None, out=print, ask=input):
    """Sets the kept recommendations on the robot, showing the robot's value now -> the new one."""
    keep = Path(folder or sot.LOCAL_LOG_DIR) / RECS_FILE
    if not keep.exists():
        raise Refused(f"no recommendations yet ({keep}): run a drill first")
    recs = json.loads(keep.read_text(encoding="utf-8"))["recommendations"]
    done = 0
    for r in recs:
        name = f"{r['cls']}.{r['name']}"
        if isinstance(r["new"], list):
            now = json.loads(link.get(name))
            pairs = [(i, d, new) for i, ((d, new), (d_now, _)) in enumerate(zip(r["new"], now)) if abs(d - d_now) < 1e-6]
            if len(pairs) != len(r["new"]):
                out(f"   {name}: skipped, the robot's table has different distances now")
                continue
            out(f"   {name}: " + ", ".join(f"{d}: {now[i][1]} -> {new}" for i, d, new in pairs) + f"   ({r['why']})")
            alt = r.get("alternative")
            if alt:
                out(f"      (the one-number alternative, {alt['cls']}.{alt['name']} = {alt['new']}, is not set: one or the other)")
            if yes or ask("   set it? [y/N] ").strip().lower() == "y":
                for i, _, new in pairs:
                    link.set(f"{name}[{i}][1]", float(new))
                done += 1
            continue
        now = link.get(name)
        out(f"   {name}: {now} -> {r['new']}   ({r['why']}; {r['confidence']})")
        if yes or ask("   set it? [y/N] ").strip().lower() == "y":
            link.set(name, r["new"] if isinstance(r["new"], bool) else float(r["new"]))
            done += 1
    out(f"   set {done} of {len(recs)}. Copy the values into the Java once they score (Panels and the link forget them at restart).")
    return done


# ---------------------------------------------------------------- drills

def drill(link, args, out=print, ask=input, scale=1.0):
    """Runs one drill: ping, checks, the moves, stop (always), then save and analyze."""
    link.request("ping")
    st = status(link)
    margin = float(st.get("margin", DEFAULT_MARGIN))
    speed = min(args.speed or 0.7, st.get("max_speed", 0.6))  # 0.7: full speed tips this robot
    if not st.get("started"):
        raise Refused("press Start on the Driver Station first")
    if not st.get("trusted"):
        raise Refused("the pose is not trusted: driver 2 relocalizes in a corner first")
    if st.get("killed"):
        raise Refused("killed: driver 1 pressed Circle")
    if not st.get("armed"):
        out("   RemoteTune.REQUIRE_DEAD_MAN is on and driver 1 is not holding RT: the robot will refuse to move.")
    kind = args.words[0] if args.words else ""
    reps = args.reps or {"lag": 6, "spin": 4, "turnmodel": 2, "across": 5, "radial": 5}.get(kind, 5)
    plan = plan_drill(kind, args, st, margin)
    out(f"{kind} drill, {reps} reps at speed {speed:.2f}, fence {margin:.1f} in.: {plan['text']}")
    if plan.get("ask") and not args.yes:
        ask("   Field clear, everyone outside, someone at the Driver Station ready to press Stop"
            + (", driver 1 holding RT (REQUIRE_DEAD_MAN is on)" if not st.get("armed") else "")
            + "? Enter to start, Ctrl-C to stop. ")
    link.capture_m = []
    link.ok("stream on")
    ok = False
    try:
        plan["run"](link, reps, speed, margin, scale, out)
        ok = True
    finally:
        try:
            send(link, "fire off", lambda *_: None)
        except (Refused, tl.LinkError):
            pass  # a dead link or a refusal: the stop below (or the robot's 1 s silence) still ends it
        try:
            send(link, "stop", out)
        except (Refused, tl.LinkError) as e:
            out(f"   stop failed: {e} (press Circle or Stop on the Driver Station)")
        try:
            link.request("stream off")
        except tl.LinkError:
            pass  # the link is gone; a new connection starts with the stream off anyway
        rows, link.capture_m = link.capture_m or [], None
        # Saved here, so a drill that stops early (a refusal, a time limit) still keeps its rows.
        path = save_moveshot(meta_lines(link, kind, st.get("alliance", "?")), rows, kind, args.folder)
        out(f"   saved {len(rows)} rows to {path}")
    recs, result = analyze(path, out, args.folder) if ok and rows else ([], {})
    return {"path": path, "rows": len(rows), "recommendations": recs, "turn": result.get("turn", {})}


def dwell_of(args, default):
    value = getattr(args, "dwell", None)
    return default if value is None else value


def plan_drill(kind, args, st, margin):
    here = pose_of(st)
    fire = bool(getattr(args, "fire", False))

    def back_and_forth(a, b):
        def run(link, reps, speed, margin, scale, out):
            goto(link, deg(a), speed, margin, scale, out)
            for i in range(reps):
                out(f"   rep {i + 1} of {reps}")
                for p in (b, a):
                    if fire:
                        send(link, "fire on", out)
                    # Stand still before going back the other way: straight from one full-power
                    # sprint into the opposite one tipped the robot (Dec 10 2026).
                    time.sleep(dwell_of(args, 0.5) / scale)
                    goto(link, deg(p), speed, margin, scale, out)
                    if fire:
                        send(link, "fire off", out)
        return run

    if kind == "lag":
        line = (args.from_pose and args.to_pose) and (
            (args.from_pose[0], args.from_pose[1], math.radians(args.from_pose[2])),
            (args.to_pose[0], args.to_pose[1], math.radians(args.to_pose[2])))
        line = line or across_line(st, margin)
        if not line:
            raise Refused("no safe lag line found: give --from and --to")
        why = check_move(line[0], line[1], TURN_FINISH, margin) or check_move(line[1], line[0], TURN_FINISH, margin)
        if why:
            raise Refused(f"lag line refused (fence): {why}")
        fire = False
        return {"text": f"{fmt_pose(line[0])} <-> {fmt_pose(line[1])}", "ask": True, "run": back_and_forth(*line)}
    if kind == "spin":
        at = args.at or (here[0], here[1])
        h0 = here[2]
        amp = math.radians(135)
        for h in (h0 + amp, h0 - amp):
            why = check_move((at[0], at[1], h0), (at[0], at[1], h), 1.0, margin)
            if why:
                raise Refused(f"spin refused (fence): {why}")

        def run(link, reps, speed, margin, scale, out):
            if math.hypot(at[0] - here[0], at[1] - here[1]) > 1:
                goto(link, (at[0], at[1], math.degrees(h0)), speed, margin, scale, out)
            for i in range(reps):
                out(f"   rep {i + 1} of {reps}")
                for h in (h0 + amp, h0, h0 - amp, h0):
                    turn_to(link, math.degrees(wrap(h)), margin, scale, out)
        return {"text": f"turns of 135 deg either way at ({at[0]:.1f}, {at[1]:.1f})", "ask": True, "run": run}
    if kind == "turnmodel":
        at = args.at or (here[0], here[1])
        h0 = here[2]
        seconds = min(getattr(args, "seconds", None) or 1.5, MAX_SPIN_SEC)
        dwell = dwell_of(args, 1.0)
        why = check_spin((at[0], at[1], h0), margin)
        if why:
            raise Refused(f"turnmodel refused (fence): {why}")

        def run(link, reps, speed, margin, scale, out):
            if math.hypot(at[0] - here[0], at[1] - here[1]) > 1:
                goto(link, (at[0], at[1], math.degrees(h0)), speed, margin, scale, out)
            for i in range(reps):
                out(f"   rep {i + 1} of {reps}")
                for power in TURNMODEL_POWERS:
                    for sign in (1, -1):
                        send(link, f"spin {sign * power:.2f} {seconds:.2f}", out)
                        wait_idle(link, SPIN_LEAD_SEC + seconds + SPIN_COAST_SEC + 1.0, scale)
                        # Standing still between spins: no full-power reversal straight into the next one.
                        stand_still(link, dwell, scale)
        return {"text": (f"spins on the spot at ({at[0]:.1f}, {at[1]:.1f}), turn power "
                         + ", ".join(f"{p:.1f}" for p in TURNMODEL_POWERS)
                         + f" each way, {seconds:.1f} s each, {dwell:.1f} s still between"), "ask": True, "run": run}
    if kind in ("across", "radial"):
        line = across_line(st, margin) if kind == "across" else radial_line(st, margin)
        if not line:
            raise Refused(f"no safe {kind} line for the {st.get('cell')} cell inside the fence")
        goal = (st["goal_x"], st["goal_y"])
        text = (f"{fmt_pose(line[0])} <-> {fmt_pose(line[1])}, cell at ({goal[0]:.1f}, {goal[1]:.1f})"
                + (", fire held through each pass (driver 1: Square arms it; driver 2 marks volleys)" if fire else ""))
        return {"text": text, "ask": True, "run": back_and_forth(*line)}
    raise Refused(f"unknown drill '{kind}' (lag, spin, turnmodel, across, radial)")


def fmt_pose(p):
    return f"({p[0]:.1f}, {p[1]:.1f}, {math.degrees(p[2]):.0f} deg)"


# ---------------------------------------------------------------- do, shooter, session

def do_cmd(link, words, out=print):
    """Sends one raw "cmd ..." and prints the robot's reply as it is. Returns the reply."""
    if not words:
        raise Refused("do what? e.g. do run shootAll, do wheel target 3200, do trim rpm 40, do status")
    reply = link.request("cmd " + " ".join(words))
    out(reply)
    return reply


def shooter(link, args, out=print):
    """tune_link's shooter autotune, run on Remote Tune through its "wheel ..." commands. The wheel goes back
    to the robot's own logic ("wheel release") at the end, on an error and on Ctrl-C."""
    st = status(link)
    if not st.get("started"):
        raise Refused("press Start on the Driver Station first")
    if st.get("killed"):
        raise Refused("killed: driver 1 pressed Circle (Circle again to release)")
    for key in ("fire off", "intake off"):
        send(link, key, lambda *_: None)
    try:
        return tl.autotune(link, args, out, prefix="wheel ",
                           limits={"MAX_REMOTE_POWER": WHEEL_MAX_POWER, "MAX_REMOTE_RPM": WHEEL_MAX_RPM})
    finally:
        try:
            send(link, "wheel release", lambda *_: None)
            out("   wheel released to the robot's own logic")
        except (Refused, tl.LinkError) as e:
            out(f"   wheel release failed: {e} (stop, a kill or 1 s of silence releases it on the robot too)")


def yes_no(ask, question, default=False):
    answer = ask(f"{question} [{'Y/n' if default else 'y/N'}] ").strip().lower()
    return default if not answer else answer.startswith("y")


def session(link, args, out=print, ask=input):
    """Guided: status checks, then the shooter autotune (asked, default no), the shot table (default yes),
    then each drill offered in turn."""
    import remote_lut  # noqa: E402  (here, not at the top: remote_lut imports this file)
    while True:
        st = status(link)
        why = remote_lut.not_ready(st)
        out(f"robot: x {st['x']:.1f}  y {st['y']:.1f}  h {st['h']:.0f} deg, {st.get('alliance')} {st.get('cell')} cell, "
            f"wheel {st.get('wheel', '?')}, {st.get('volts', math.nan):.2f} V, note: {st.get('note')}")
        if not why:
            break
        out(f"   not ready: {why}")
        if not yes_no(ask, "   fixed it? check again", True):
            raise Refused(why)
    out("   check x, y and h against where the robot really is before anything moves.")
    if yes_no(ask, "1. Shooter autotune (wheel spins up to 3750 RPM, no balls, a few minutes)?", False):
        shooter(link, args, out)
    if yes_no(ask, "2. Shot table (lut): drive to each distance, judge shots, write SHOT_RPM?", True):
        remote_lut.lut(link, args, out, ask=ask)
    for kind in ("lag", "turnmodel", "across", "radial"):
        if yes_no(ask, f"3. Drill {kind}?", False):
            drill(link, SimpleNamespace(**dict(vars(args), words=[kind])), out, ask)
    out("session done. 'python tools/remote_tune.py apply' sets the last drill's recommendations.")


# ---------------------------------------------------------------- the fake robot (--selftest)

class FakeRemoteRobot:
    """Speaks Remote Tune's side of the tune link on localhost: a kinematic robot (sotm_tune's
    DrillSim, with its turn model and Pedro's late velocity) that follows the commands, refuses
    targets outside the same geofence, and streams "d" and "m" rows. Its clock runs speed times
    faster than real time; its silence timeout is in real seconds, like the robot's."""

    TOP_SPEED, DECEL = 75.0, 120.0

    def __init__(self, speed=8.0, margin=DEFAULT_MARGIN):
        self.server = socket.socket()
        self.server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.server.bind(("127.0.0.1", 0))
        self.server.listen(1)
        self.port = self.server.getsockname()[1]
        self.speed, self.margin = speed, margin
        s = dict(sot.DEFAULTS)
        s.update(LEAD=True, PREDICT=True, LEAD_ITERATIONS=3, alliance="RED")
        truth = dict(vel_delay=0.05, vel_tau=0.015, max_turn_deg=420.0, turn_tau=0.11, release=0.03, ball_noise=1.0,
                     k=1.0, turret_delay=0.08)
        self.sim = sot.DrillSim(s, truth, seed=7)
        self.sim.x, self.sim.y, self.sim.h = 40.0, 120.0, 0.0
        # Arrays as TuneLink writes them: no spaces, [[a,b],[c,d]].
        tables = {k: json.dumps([[float(d), float(v)] for d, v in s[k]], separators=(",", ":"))
                  for k in ("SHOT_RPM", "SHOT_FLIGHT_TIME")}
        self.fields = {
            "ShotSolver": {k: s[k] for k in ("LEAD", "PREDICT", "TURRET_LATENCY_SEC", "RELEASE_LATENCY_SEC",
                                              "VELOCITY_LATENCY_SEC", "USE_ACCEL", "ACCEL_FILTER", "MAX_ACCEL",
                                              "MAX_ANGULAR_ACCEL", "LEAD_ITERATIONS")
                           + tuple(k for k in sot.NEW_KEYS if not k.startswith("DP_"))},
            "DrivePredictor": {"ENABLED": s["DP_ENABLED"], "MAX_FORWARD_SPEED": s["DP_MAX_FORWARD_SPEED"],
                               "MAX_STRAFE_SPEED": s["DP_MAX_STRAFE_SPEED"], "TIME_CONSTANT_SEC": s["DP_TIME_CONSTANT_SEC"]},
            "TurnPredictor": {"ENABLED": s["TP_ENABLED"], "LEAD_SEC": s["TP_LEAD_SEC"],
                              "MAX_TURN_RATE_DEG_PER_SEC": s["TP_MAX_TURN_RATE_DEG_PER_SEC"],
                              "TURN_TIME_CONSTANT_SEC": s["TP_TURN_TIME_CONSTANT_SEC"]},
            "Turret": {"TURRET_DEG_PER_SEC": s["TURRET_DEG_PER_SEC"]},
            "ShotTables": {"AIM_SHIFT_IN": s["AIM_SHIFT_IN"], **tables},
            # Gains a little off, like tune_link's fake: "shooter" has something to improve.
            "Shooter": {"KF": 0.0, "KV": 0.8 / (12 * 470.0), "KP": 0.002, "KI": 0.0, "KD": 0.0, "MIN_POWER": 0.0,
                        "RPM_TOLERANCE": s["RPM_TOLERANCE"], "RAMP_DOWN_RPM_PER_SEC": 3000.0},
        }
        self.motion, self.target, self.path_speed, self.via = "NONE", None, 0.6, None
        # A spin: its turn power, seconds and start (robot time). stick: this loop went through the sticks' path.
        self.spin_power, self.spin_seconds, self.spin_start, self.stick = 0.0, 0.0, 0.0, False
        self.fire, self.killed, self.armed, self.fire_armed = False, False, True, True
        self.last_fire = -9.0
        self.stop, self.conn, self.streaming = False, None, False
        self.inbox = queue.Queue()
        # TuneLink's outgoing queue: bounded, emptied by its own writer thread, stream rows dropped while it is
        # more than half full so replies still fit (see TuneLink.update()).
        self.outbox, self.dropped = queue.Queue(maxsize=self.QUEUE_SIZE), 0
        self.last_line = time.monotonic()
        self.commands, self.notes, self.note = [], [], "waiting"
        # The v2 state: wheel override, trims, switches, one task, and what the selftest checks afterward.
        self.started, self.driver, self.intake = True, False, False
        self.wheel_mode, self.wheel_power, self.wheel_target, self.phase = "ROBOT", 0.0, 0.0, 0
        self.trim_rpm = self.trim_turret = 0.0
        self.zonefire = self.unjam = self.wheeloff = False
        self.upcell, self.aimfrom = None, None
        self.task, self.last_task, self.task_start, self.task_limit = None, None, 0.0, 10.0
        self.marks, self.volleys, self.table_history, self.order_broken = [], [], [], []
        self.pending_marks = []         # gamepad 2's marks from the selftest's scripted human
        # The flywheel: tune_link's fake wheel (shooter_tune's plant) under the robot's own controller.
        self.plant = dict(G=470.0, c=140.0, tau=0.6, coast_k=0.20, coast_b=110.0, V0=12.6, R=0.8)
        self.w = self.wheel_rpm = self.sent = self.integral = self.power = 0.0
        self.volts, self.silenced = self.plant["V0"], False
        self.encoder_dead, self.wheel_problem, self.dead_since = False, None, None
        threading.Thread(target=self._accept, daemon=True).start()
        threading.Thread(target=self._write, daemon=True).start()
        threading.Thread(target=self._run, daemon=True).start()

    QUEUE_SIZE = 256                    # TuneLink.QUEUE_SIZE

    def _write(self):
        """TuneLink's writer thread: the only place that touches the socket for output."""
        while not self.stop:
            try:
                conn, text = self.outbox.get(timeout=0.1)
            except queue.Empty:
                continue
            if conn is not self.conn:
                continue                # queued for a connection that is gone
            try:
                conn.sendall((text + "\n").encode("utf-8"))
            except OSError:
                if self.conn is conn:
                    self.conn = None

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
            self.conn, self.streaming, self.last_line = conn, False, time.monotonic()
            conn.sendall(b"hello tunelink 1 fake-remote-tune\n")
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

    def _send(self, text, row=False):
        """Queues one line like TuneLink.send(): never waits; a stream row is dropped while the queue is more
        than half full, anything else only when it is full."""
        conn = self.conn
        if conn is None:
            return
        if row and self.outbox.qsize() >= self.QUEUE_SIZE // 2:
            self.dropped += 1
            return
        try:
            self.outbox.put_nowait((conn, text))
        except queue.Full:
            self.dropped += 1

    def pose(self):
        return (self.sim.x, self.sim.y, self.sim.h)

    def _field(self, target):
        cls, _, rest = target.partition(".")
        name, _, index = rest.partition("[")
        if cls not in self.fields or name not in self.fields[cls]:
            raise KeyError(f"unknown field {target}")
        return cls, name, [int(i) for i in index.replace("]", " ").replace("[", " ").split()] if index else []

    def _handle(self, line):
        words = line.split()
        if not words:
            return "err empty line"
        verb = words[0]
        try:
            if verb == "ping":
                return "ok pong 0 5.0"
            if verb in ("get", "set"):
                cls, name, idx = self._field(words[1])
                if verb == "set":
                    if idx:
                        table = json.loads(self.fields[cls][name])
                        table[idx[0]][idx[1]] = float(words[2])
                        self.fields[cls][name] = json.dumps(table, separators=(",", ":"))
                        if name == "SHOT_RPM":
                            # The robot's lookup reads the live table; every state it passes through is kept.
                            self.sim.s["SHOT_RPM"] = [tuple(r) for r in table]
                            self.table_history.append([list(r) for r in table])
                            if not all(b[0] > a[0] for a, b in zip(table, table[1:])):
                                self.order_broken.append(words[1])
                    elif isinstance(self.fields[cls][name], bool):
                        self.fields[cls][name] = words[2] == "true"
                    else:
                        self.fields[cls][name] = float(words[2])
                value = self.fields[cls][name]
                if idx:
                    value = json.loads(value)[idx[0]][idx[1]]
                return f"ok {words[1]}={tl.plain(value) if not isinstance(value, str) else value}"
            if verb == "list":
                cls = words[1]
                if cls not in self.fields:
                    return f"err unknown class {cls}"
                return "ok " + cls + "".join(f" {k}={tl.plain(v) if not isinstance(v, str) else v}"
                                             for k, v in self.fields[cls].items())
            if verb == "stream":
                self.streaming = words[1] == "on"
                return f"ok stream {words[1]}"
            if verb == "cmd":
                self.commands.append(" ".join(words[1:]))
                return self._command(words[1], words[2:])
        except (KeyError, ValueError, IndexError) as e:
            return f"err {e}"
        return f"err unknown request: {verb}"

    ALWAYS = ("status", "stop", "fire off", "intake off", "wheel off", "wheel release", "cancel", "zonefire off",
              "unjam off")
    # RemoteCommand.RUN_NAMES with the numbers each needs (RUN_KEYS).
    RUN_KEYS = {"shoot": (), "shootAll": (), "shootAllWithRetry": (), "shootPreload": (), "shootContinuous": (),
                "flowerDown": (), "flowerUp": (), "waitUntilFull": ("timeoutMs",), "unjam": ("ms",),
                "backUp": ("inches", "headingDeg", "timeoutMs"), "settle": ("timeoutMs",)}
    RUN_SECONDS = {"shoot": 1.0, "shootAll": 1.5, "shootAllWithRetry": 2.0, "shootPreload": 1.5, "shootContinuous": 99.0,
                   "flowerDown": 0.3, "flowerUp": 0.4, "waitUntilFull": 1.0, "unjam": 0.5, "backUp": 1.0, "settle": 0.3}

    def kill(self, on=True):
        """Driver 1's Circle: RemoteTune.stopEverything, then everything but the always-accepted verbs refused."""
        self.killed = on
        if on:
            self.motion, self.target, self.fire, self.intake, self.note = "NONE", None, False, False, "KILLED"
            self._safe_reset()

    def _safe_reset(self):
        """What stop, the kill and a silent link also do: the wheel back to the robot's own logic (phase 0, the
        encoder check's refusal cleared), the task cancelled, zone fire and unjam off."""
        self.wheel_mode, self.phase, self.wheel_problem, self.dead_since = "ROBOT", 0, None, None
        if self.task:
            self.last_task, self.task = f"{self.task}:cancelled", None
        self.zonefire = self.unjam = False

    def _status(self):
        x, y, h = self.pose()
        busy = self.motion in ("PATH", "TURN", "SPIN")
        row = self.sim.rows[-1] if self.sim.rows else None
        dist = row["distance"] if row else math.nan
        table = json.loads(self.fields["ShotTables"]["SHOT_RPM"])
        table_rpm = sot.lookup(table, dist) if math.isfinite(dist) else math.nan
        target = self._wheel_target()
        aimed = int(not busy and self.wheel_mode == "ROBOT" and self.aimfrom is None)
        ready = int(self.wheel_mode == "ROBOT" and abs(self.wheel_rpm - target) < 90)
        balls = 1 if (self.fire or self.intake) and self.sim.balls else 0
        return (f"ok status x={x:.2f} y={y:.2f} h={math.degrees(h):.2f} vx={self.sim.vx:.2f} vy={self.sim.vy:.2f} "
                f"omega={math.degrees(self.sim.om):.2f} motion={self.motion} busy={int(busy)} left=0.0 trusted=1 nan=0 "
                f"started={int(self.started)} armed={int(self.armed)} fire_armed={int(self.fire_armed)} fire={int(self.fire)} "
                f"intake={int(self.intake)} flower=0 killed={int(self.killed)} driver={int(self.driver)} alliance=RED cell=FAR "
                f"goal_x={self.sim.goal[0]:.2f} goal_y={self.sim.goal[1]:.2f} margin={self.margin:.1f} max_speed=0.60 "
                f"dist={dist:.2f} rpm_target={target:.1f} rpm={self.wheel_rpm:.1f} rpm_trim={self.trim_rpm:.1f} "
                f"turret_trim={self.trim_turret:.1f} table_rpm={table_rpm:.1f} aimed={aimed} wheel_ready={ready} "
                f"feeding={int(row['feeding']) if row else 0} shots={int(row['shots']) if row else 0} balls={balls} "
                f"volts=12.50 wheel={self.wheel_mode} zonefire={int(self.zonefire)} "
                f"upcell={self.upcell or 'none'} task={self.task or 'none'} last_task={self.last_task or 'none'} "
                f"loop_ms=6.5 note={self.note}")

    def _command(self, name, args):
        """RemoteTune.remoteCommand: the drills' commands and the v2 verbs."""
        words = " ".join([name] + list(args))
        if name == "status":
            return self._status()
        if name == "stop":
            self.motion, self.target, self.fire, self.intake, self.note = "NONE", None, False, False, "laptop: stop"
            self._safe_reset()
            return "ok stop"
        if words == "fire off":
            self.fire = False
            return "ok fire off"
        if words == "intake off":
            self.intake = False
            return "ok intake off"
        if words == "wheel off":
            self.wheel_mode, self.wheel_target = "OFF", 0.0
            return "ok off"
        if words == "wheel release":
            self.wheel_mode, self.phase, self.wheel_problem, self.dead_since = "ROBOT", 0, None, None
            return "ok release"
        if words == "cancel":
            if self.task:
                self.last_task, self.task = f"{self.task}:cancelled", None
            return "ok cancel"
        if words == "zonefire off":
            self.zonefire = False
            return "ok zonefire off"
        if words == "unjam off":
            self.unjam = False
            return "ok unjam off"
        if not self.started:
            return "err press Start on the Driver Station first"
        if self.killed:
            return "err killed: driver 1 pressed Circle (Circle again to release)"
        # RemoteTune.remoteCommand's order: settings first (no dead man), then the dead man, then driver 1.
        if name == "hold":
            if self.driver:
                return "err driver 1 is driving (sticks)"
            self.motion, self.target = "HOLD", self.pose()
            return "ok hold"
        settings = name in ("trim", "mark", "upcell", "wheeloff", "aimfrom", "relocalize") or words.startswith("wheel phase")
        if not settings and not self.armed:
            return "err not armed: driver 1 must hold RT (dead man)"
        drives = name in ("drive", "turn", "spin", "intake", "flower", "fire", "relocalize") \
            or (name == "run" and args[:1] == ["backUp"])
        if drives and self.driver:
            return "err driver 1 is driving (sticks)"
        if name == "fire":
            if not self.fire_armed:
                return "err remote fire not armed: driver 1 presses Square"
            self.fire = True
            return "ok fire on"
        if words == "intake on":
            self.intake = True
            return "ok intake on"
        if name == "wheel":
            return self._wheel(args)
        if name == "trim":
            if args == ["reset"]:
                self.trim_rpm = self.trim_turret = 0.0
                return "ok trim reset"
            if len(args) != 2 or args[0] not in ("rpm", "turret"):
                return "err usage: trim rpm <v> | trim turret <deg> | trim reset"
            v = float(args[1])
            if not math.isfinite(v):
                return "err must be a finite number"
            if args[0] == "rpm":
                self.trim_rpm = v
            else:
                self.trim_turret = v
            return f"ok trim {args[0]} {tl.plain(v)}"
        if name == "mark":
            n = int(args[0])
            if not 1 <= n <= 6:
                return "err mark 1 to 6"
            self.sim.mark = n
            self.marks.append(n)
            return f"ok mark {n}"
        if name in ("zonefire", "unjam", "wheeloff"):
            if args not in (["on"], ["off"]):
                return f"err usage: {name} on|off"
            setattr(self, {"zonefire": "zonefire", "unjam": "unjam", "wheeloff": "wheeloff"}[name], args[0] == "on")
            return f"ok {name} {args[0]}"
        if name == "upcell":
            if args not in (["far"], ["audience"], ["none"]):
                return "err usage: upcell far|audience|none"
            self.upcell = None if args[0] == "none" else args[0].upper()
            return f"ok upcell {args[0]}"
        if name == "relocalize":
            corners = {"NEAR_LEFT": (7.99, SIZE - 5.87, math.pi), "NEAR_RIGHT": (7.99, 5.87, math.pi),
                       "FAR_LEFT": (SIZE - 7.99, SIZE - 5.87, 0.0), "FAR_RIGHT": (SIZE - 7.99, 5.87, 0.0)}
            if len(args) != 1 or args[0] not in corners:
                return "err usage: relocalize NEAR_LEFT|NEAR_RIGHT|FAR_LEFT|FAR_RIGHT"
            if self.motion in ("PATH", "TURN", "SPIN") or self.task == "backUp":
                return f"err the laptop is moving the robot ({self.motion}): stop or hold first"
            self.sim.x, self.sim.y, self.sim.h = corners[args[0]]
            self.motion, self.target = "NONE", None
            # Robot.relocalize resets every trim.
            self.trim_rpm = self.trim_turret = 0.0
            return f"ok relocalize {args[0]}"
        if name == "aimfrom":
            if args == ["off"]:
                self.aimfrom = None
                return "ok aimfrom off"
            if len(args) != 3:
                return "err usage: aimfrom x y headingDeg | aimfrom off"
            self.aimfrom = tuple(float(a) for a in args)
            return f"ok aimfrom {self.aimfrom[0]:.2f} {self.aimfrom[1]:.2f} {self.aimfrom[2]:.1f}"
        if name == "run":
            if not args:
                return "err usage: run <name> [key=value ...]"
            if self.task:
                return f"err a task is running ({self.task}): cancel it first"
            if args[0] not in self.RUN_KEYS:
                return f"err can't run {args[0]} (" + ", ".join(self.RUN_KEYS) + ")"
            opts = dict(a.split("=", 1) for a in args[1:] if "=" in a)
            missing = [k for k in self.RUN_KEYS[args[0]] if k not in opts]
            if missing:
                return f"err {args[0]} needs {missing[0]}="
            limit = min(float(opts.get("timeout", 10.0)), 30.0)
            self.task, self.task_start, self.task_limit = args[0], self.sim.t, limit
            return f"ok run {args[0]}"
        if name == "spin":
            if len(args) != 2:
                return "err usage: spin power seconds"
            try:
                power, seconds = float(args[0]), float(args[1])
            except ValueError:
                return "err not a number"
            if not (math.isfinite(power) and math.isfinite(seconds)):
                return "err must be a finite number"
            if seconds <= 0:
                return "err seconds must be over 0"
            why = check_spin(self.pose(), self.margin)
            if why:
                return f"err fence: {why}"
            self.spin_power, self.spin_seconds = max(-1.0, min(1.0, power)), min(seconds, MAX_SPIN_SEC)
            self.motion, self.target, self.spin_start, self.note = "SPIN", self.pose(), self.sim.t, "laptop: spin"
            return f"ok spin {self.spin_power:.2f} for {self.spin_seconds:.2f} s"
        if name in ("drive", "turn"):
            try:
                nums = [float(a) for a in args]
            except ValueError:
                return "err not a number"
            if not all(math.isfinite(v) for v in nums):
                return "err must be a finite number"
            here = self.pose()
            if name == "turn":
                if len(nums) != 1:
                    return "err usage: turn headingDeg"
                to, finish = (here[0], here[1], wrap(math.radians(nums[0]))), 1.0
            else:
                if len(nums) not in (3, 4):
                    return "err usage: drive x y headingDeg [speed]"
                to, finish = (nums[0], nums[1], wrap(math.radians(nums[2]))), TURN_FINISH
                speed = nums[3] if len(nums) == 4 else 0.6
                if not 0 < speed <= 0.6:
                    return "err speed must be over 0 and at most 0.60"
                self.path_speed = speed
            why = check_move(here, to, finish, self.margin)
            self.via = None
            if why and name == "drive" and check_pose(to, self.margin) is None:
                # The robot then tries a QuickPath curve; here a bend toward the middle of the field stands in for it.
                self.via = self._bend(here, to)
                if self.via is None:
                    return f"err fence: the straight way is blocked ({why}) and no curve keeps {self.margin} in. either"
            elif why:
                return f"err fence: {why}"
            self.motion, self.target, self.note = ("PATH" if name == "drive" else "TURN"), to, f"laptop: {name}"
            return f"ok {name}" + (" curve" if self.via else "")
        return f"err unknown command {name}"

    def _wheel(self, args):
        """Shooter Tune's wheel commands, with Remote Tune's limits (MAX_WHEEL_POWER, MAX_WHEEL_RPM)."""
        if not args:
            return "err usage: wheel power p | target rpm | off | release | phase n"
        verb = args[0]
        if verb in ("power", "target"):
            if self.wheel_problem:
                return f"err {self.wheel_problem} (wheel release clears it)"
            if len(args) != 2:
                return f"err usage: wheel {verb} " + ("p" if verb == "power" else "rpm")
            v = float(args[1])
            if not math.isfinite(v):
                return "err must be a finite number"
            top = WHEEL_MAX_POWER if verb == "power" else WHEEL_MAX_RPM
            clipped = min(max(v, 0.0), top)
            if verb == "power":
                self.wheel_mode, self.wheel_power = "POWER", clipped
            else:
                # RemoteTune's status: a laptop target of 0 shows as OFF.
                self.wheel_mode, self.wheel_target = ("TARGET" if clipped > 0 else "OFF"), clipped
            return f"ok {verb} {tl.plain(clipped)}" + (" (clipped)" if clipped != v else "")
        if verb == "phase":
            n = int(args[1])
            if not 0 <= n <= 4:
                return "err phase 0 to 4"
            self.phase = n
            return f"ok phase {n}"
        return f"err unknown wheel command {verb}"

    def _wheel_target(self):
        if self.wheel_mode == "ROBOT":
            row = self.sim.rows[-1] if self.sim.rows else None
            return 0.0 if self.wheeloff or row is None else row["rpm_target"]
        if self.wheel_mode == "POWER":
            return 0.0
        return self.wheel_target

    def _bend(self, here, to):
        mx, my = (here[0] + to[0]) / 2, (here[1] + to[1]) / 2
        cx, cy = SIZE / 2 - mx, SIZE / 2 - my
        size = math.hypot(cx, cy) or 1.0
        for push in range(5, 60, 5):
            via = (mx + cx / size * push, my + cy / size * push, wrap((here[2] + to[2]) / 2))
            if check_move(here, via, TURN_FINISH, self.margin) is None and check_move(via, to, TURN_FINISH, self.margin) is None:
                return via
        return None

    def _controls(self):
        sim, target = self.sim, self.target
        self.stick = False
        if self.motion == "SPIN":
            # RemoteTune.spinStep: turn 0, the power, turn 0, then hold. No translation (the hold isn't modelled).
            t = sim.t - self.spin_start - SPIN_LEAD_SEC
            if t < self.spin_seconds + SPIN_COAST_SEC:
                self.stick = True
                return (0.0, 0.0), (self.spin_power if 0 <= t < self.spin_seconds else 0.0)
            self.motion, self.target, self.note = "HOLD", self.pose(), "spin done, holding"
            target = self.target
        if self.motion == "PATH" and self.via is not None:
            if math.hypot(self.via[0] - sim.x, self.via[1] - sim.y) < 3:
                self.via = None
            else:
                target = self.via
        if self.motion == "NONE" or target is None:
            return (0.0, 0.0), 0.0
        dx, dy = target[0] - sim.x, target[1] - sim.y
        dist = math.hypot(dx, dy)
        err = wrap(target[2] - sim.h)
        turn = max(-1.0, min(1.0, 1.2 * err))
        if self.motion == "PATH":
            v = min(self.path_speed * self.TOP_SPEED, math.sqrt(2 * self.DECEL * dist))
            if dist < 0.5 and abs(err) < math.radians(2) and math.hypot(sim.vx, sim.vy) < 2:
                self.motion, self.note = "HOLD", "arrived, holding"
            return ((v * dx / dist, v * dy / dist) if dist > 1e-6 else (0.0, 0.0)), turn
        if self.motion == "TURN" and abs(err) < math.radians(2) and abs(sim.om) < math.radians(10):
            self.motion, self.note = "HOLD", "turned, holding"
        hold = min(20.0, 3 * dist)
        return ((hold * dx / dist, hold * dy / dist) if dist > 1e-6 else (0.0, 0.0)), turn

    def _run(self):
        sim, start = self.sim, time.monotonic()
        t0 = sim.t
        while not self.stop:
            goal = t0 + (time.monotonic() - start) * self.speed
            while sim.t < goal and not self.stop:
                for _ in range(20):
                    try:
                        line = self.inbox.get_nowait()
                    except queue.Empty:
                        break
                    self._send(self._handle(line))
                silent = self.conn is None or time.monotonic() - self.last_line > 1.0
                if silent and self.motion in ("PATH", "TURN", "SPIN"):
                    self.motion, self.target, self.fire = "HOLD", self.pose(), False
                    self.note = "laptop disconnected: holding" if self.conn is None else "nothing from the laptop: holding"
                    self.notes.append("disconnected" if self.conn is None else "timeout")
                if silent and not self.silenced and (self.wheel_mode != "ROBOT" or self.task or self.zonefire
                                                     or self.unjam or self.fire or self.intake):
                    # A silent laptop: no wheel left at the laptop's power, no task, fire and intake off.
                    self._safe_reset()
                    self.fire = self.intake = False
                    self.silenced = True
                if not silent:
                    self.silenced = False
                if self.task and sim.t - self.task_start >= min(self.RUN_SECONDS[self.task], self.task_limit):
                    ran_out = self.task_limit < self.RUN_SECONDS[self.task]
                    self.last_task, self.task = f"{self.task}:{'timeout' if ran_out else 'done'}", None
                if self.fire and self.wheel_mode == "ROBOT" and not sim.balls and sim.t - self.last_fire > 0.8:
                    sim.fire(3, 0.12)
                    self.last_fire = sim.t
                    dist = sim.rows[-1]["distance"] if sim.rows else math.nan
                    self.volleys.append({"t": sim.t, "end": sim.feeding_until, "trim": self.trim_rpm, "distance": dist,
                                         "rpm_target": sot.lookup(sim.s["SHOT_RPM"], dist) + self.trim_rpm})
                if self.pending_marks:
                    sim.mark = self.pending_marks.pop(0)
                cmd, turn = self._controls()
                before = sim.t
                # Through the sticks' path (a spin) the robot logs the stick powers and predicts from them.
                sim.step(cmd, turn, 150.0, powers=(0.0, 0.0) if self.stick else None)
                row = sim.rows[-1]
                row["rpm_target"] += self.trim_rpm
                row["rpm"] += self.trim_rpm
                target, power, open_loop = self._wheel_step(sim.t - before)
                if not self.stick:
                    # Like the robot: turn_power is Drive.manualPowers().turn(), NaN unless the sticks' path drove.
                    row["turn_power"] = math.nan
                if self.streaming:
                    self._send(f"d {sim.t:.4f},{target:.1f},{self.sent:.1f},{self.wheel_rpm:.1f},{power:.4f},{self.volts:.3f},"
                               f"{row['feeding']},{int(open_loop)},{self.phase}", row=True)
                    self._send("m " + ",".join(number(row[c], sot.LOG_DECIMALS[c]) if c in sot.LOG_DECIMALS
                                                else str(int(row[c])) for c in sot.COLUMNS), row=True)
                if len(sim.rows) > 20000:
                    del sim.rows[:10000]
            time.sleep(0.002)

    def _wheel_step(self, dt):
        """One loop of the shooter: the robot's controller (or the laptop's open-loop power) on the fake wheel."""
        shoot, p = tl.st, self.plant
        g = dict(shoot.DEFAULTS)
        g.update({k: float(v) for k, v in self.fields["Shooter"].items() if k in shoot.DEFAULTS})
        if self.wheel_mode == "POWER" and self.encoder_dead and self.wheel_power > 0.3:
            # Robot.applyWheelOverride's encoder check: a wheel that reads under 100 RPM at power over 0.3 for 1 s
            # is turned off (laptop target 0), and RemoteTune refuses wheel power/target until wheel release.
            self.dead_since = self.sim.t if self.dead_since is None else self.dead_since
            if self.sim.t - self.dead_since > 1.0:
                self.wheel_mode, self.wheel_target, self.dead_since = "OFF", 0.0, None
                self.wheel_problem = "encoder check: power 0.50 for 1.0 s but the RPM read 0: the wheel is off"
                self.note = "err " + self.wheel_problem
        else:
            self.dead_since = None
        target = self._wheel_target()
        open_loop = self.wheel_mode == "POWER"
        if open_loop:
            power, self.sent, self.integral = self.wheel_power, 0.0, 0.0
        else:
            self.sent = shoot.next_sent(target, self.sent, self.wheel_rpm, dt, g["RAMP_DOWN_RPM_PER_SEC"])
            power, self.integral = shoot.controller_power(g, self.sent, self.wheel_rpm, self.volts, self.integral, dt)
        self.volts = p["V0"] - p["R"] * power
        self.wheel_rpm = 0.0 if self.encoder_dead else round(self.w / shoot.STEP_RPM) * shoot.STEP_RPM  # lags a loop
        self.w = shoot.wheel_step(self.w, power * self.volts, dt, p)
        return target, power, open_loop

    def close(self):
        self.stop = True
        self.server.close()
        if self.conn is not None:
            try:
                self.conn.close()
            except OSError:
                pass


def selftest(args):
    folder = Path(tempfile.mkdtemp(prefix="remote_tune_selftest_"))
    checks = []

    def check(label, ok, detail=""):
        checks.append(bool(ok))
        print(f"   {'PASS' if ok else 'FAIL'}  {label}" + (f" ({detail})" if detail else ""))

    print("geofence (the same cases as GeofenceTest.java)")
    check("open floor allowed", check_pose((30, 120, 0), 6) is None)
    why = check_pose((10, 100, 0), 6)
    check("near a wall refused", why and "wall" in why, why)
    why = check_pose((12.5, 47.3, 0), 6)
    check("near a FLOWER refused", why and "FLOWER" in why, why)
    why = check_pose((48, 70, 0), 6)
    check("inside the HIVE frame refused", why and "HIVE" in why, why)
    why = check_move((25, 70, 0), (SIZE / 2, 70, 0), TURN_FINISH, 6)
    check("a line through the HIVE frame refused", why and "HIVE" in why, why)
    check("NaN refused", check_pose((math.nan, 60, 0), 6) is not None)
    corner = (7.99, 5.87, math.pi)
    check("from a corner, driving out allowed", check_move(corner, (30, 30, math.pi), TURN_FINISH, 6) is None)

    quiet = lambda *_: None  # noqa: E731
    robot = FakeRemoteRobot()
    sot.JSON_ONLY = True
    try:
        link = tl.Link("127.0.0.1", robot.port)
        st = status(link)
        check("status", st["x"] == 40.0 and st["cell"] == "FAR" and "note" in st, str(st)[:80])
        try:
            send(link, "drive 3 47.3 0 0.5", quiet)
            check("robot refuses a target outside the fence", False)
        except Refused as e:
            check("robot refuses a target outside the fence, with the reason", "fence" in str(e), str(e)[:90])
        try:
            goto(link, (12.5, 47.3, 0), 0.5, 6, robot.speed, quiet)
            check("tool refuses it before sending", False)
        except Refused as e:
            check("tool refuses it before sending", "not sent" in str(e), str(e)[:90])
        robot.armed = False
        try:
            send(link, "drive 40 110 0 0.5", quiet)
            check("dead man let go: refused", False)
        except Refused as e:
            check("dead man let go: refused", "RT" in str(e), str(e)[:70])
        robot.armed = True

        try:
            send(link, "spin 0.5 0", quiet)
            check("robot refuses a spin of 0 s", False)
        except Refused as e:
            check("robot refuses a spin of 0 s, with the reason", "over 0" in str(e), str(e)[:70])
        why = check_spin((70, 12.3, 0), 6)
        check("a spin by the wall refused (fence)", why and "wall" in why, why)
        check("a spin on open floor allowed", check_spin((30, 120, 0), 6) is None)

        turns = {}
        for words, extra in ((["lag"], {"reps": 2}), (["spin"], {"reps": 1}), (["turnmodel"], {"reps": 1}),
                             (["across"], {"reps": 2, "fire": True}), (["radial"], {"reps": 2})):
            a = SimpleNamespace(words=words, reps=extra["reps"], speed=0.6, fire=extra.get("fire", False), yes=True,
                                at=None, from_pose=None, to_pose=None, folder=folder, seconds=None, dwell=None)
            t0 = time.monotonic()
            res = drill(link, a, quiet, scale=robot.speed)
            log = sot.read_log(res["path"])
            check(f"drill {words[0]}: moved, saved, analyzed ({time.monotonic() - t0:.0f} s real)",
                  res["rows"] > 200 and len(log["t_s"]) > 200 and isinstance(res["recommendations"], list),
                  f"{res['rows']} rows, {len(res['recommendations'])} recommendations")
            check(f"drill {words[0]}: stop sent at the end", robot.commands[-1] == "stop", robot.commands[-1])
            turns[words[0]] = res["turn"]
        check("spin drill (Pedro turns): no A4 fit, turn_power NaN like the robot", not turns["spin"])
        fit = turns["turnmodel"]
        truth = robot.sim.truth
        check("turnmodel drill: A4 fits the fake's turn model",
              fit and fit["r2"] >= 0.8 and abs(fit["max_rate"] / truth["max_turn_deg"] - 1) < 0.1
              and abs(fit["tau"] / truth["turn_tau"] - 1) < 0.25,
              f"MAX {fit.get('max_rate', 0):.0f} (true {truth['max_turn_deg']:.0f}), tau {fit.get('tau', 0):.3f} "
              f"(true {truth['turn_tau']:.3f}), r2 {fit.get('r2', 0):.2f}" if fit else "no fit")
        check("turnmodel drill: spins sent at every power, both ways",
              all(any(c == f"spin {s * p:.2f} 1.50" for c in robot.commands) for p in TURNMODEL_POWERS for s in (1, -1)))
        check("the across drill fired", any(c == "fire on" for c in robot.commands))

        print("apply")
        keep = folder / RECS_FILE
        keep.write_text(json.dumps({"log": "x", "recommendations": [
            {"cls": "ShotSolver", "name": "VELOCITY_LATENCY_SEC", "old": 0.06, "new": 0.072, "why": "test", "confidence": "test"},
            {"cls": "ShotTables", "name": "SHOT_FLIGHT_TIME", "old": [], "why": "test", "confidence": "test",
             "new": [[d, round(v * 1.1, 3)] for d, v in sot.DEFAULTS["SHOT_FLIGHT_TIME"]]}]}), encoding="utf-8")
        done = apply(link, True, folder, quiet)
        table = json.loads(robot.fields["ShotTables"]["SHOT_FLIGHT_TIME"])
        check("apply sets a value and a table column", done == 2 and robot.fields["ShotSolver"]["VELOCITY_LATENCY_SEC"] == 0.072
              and abs(table[0][1] - round(sot.DEFAULTS["SHOT_FLIGHT_TIME"][0][1] * 1.1, 3)) < 1e-9)
        keep.write_text(json.dumps({"log": "x", "recommendations": [
            {"cls": "DrivePredictor", "name": "TIME_CONSTANT_SEC", "old": 0.25, "new": 0.18, "why": "test", "confidence": "test"},
            {"cls": "DrivePredictor", "name": "MAX_STRAFE_SPEED", "old": 70.0, "new": 62.5, "why": "test", "confidence": "test"}]}),
            encoding="utf-8")
        done = apply(link, True, folder, quiet)
        check("apply sets DrivePredictor's numbers", done == 2 and robot.fields["DrivePredictor"]["TIME_CONSTANT_SEC"] == 0.18
              and robot.fields["DrivePredictor"]["MAX_STRAFE_SPEED"] == 62.5)

        print("old and new stream rows")
        new_row = [float(i) for i in range(len(sot.COLUMNS))]
        new_row[sot.COLUMNS.index("t_s")], old_row = 1.0, [float(i) for i in range(len(sot.OLD_COLUMNS))]
        old_row[0] = 2.0
        path = save_moveshot(meta_lines(link, "rows", "RED"), [new_row, old_row, [0.0] * 23], "rows", folder)
        log = sot.read_log(path)
        check("a capture keeps 22- and 26-column rows (not a 23), saved with 26 columns",
              len(log["t_s"]) == 2 and log["new_columns"] and math.isnan(log["forward_power"][1])
              and log["forward_power"][0] == new_row[sot.COLUMNS.index("forward_power")],
              f"{len(log['t_s'])} rows")
        check("a capture's settings have the new ShotSolver and DrivePredictor keys",
              all(k in log["meta"] for k in ("MOTION_GATE", "WHEEL_BEHIND_RPM", "DP_TIME_CONSTANT_SEC")))
        import remote_lut
        col = remote_lut.COL
        old_rows = []
        for j in range(4):
            r = [0.0] * len(sot.OLD_COLUMNS)
            r[col["feeding"]], r[col["distance"]], r[col["rpm_target"]] = 1.0, 50.0, 3400.0
            r[col["shots"]], r[col["rpm"]] = float(j // 2), 3390.0
            old_rows.append(r)
        record = remote_lut.volley_record(old_rows, {"x": 40.0, "y": 110.0, "h": 0.0}, (58.0, 87.25), 0.0,
                                          {"lo": None, "hi": None, "step": 40, "marks": []})
        check("lut reads 22-column rows from an older robot app", record["feeding_rows"] == 4 and record["shots"] == 1,
              str(record)[:80])

        print("safety: a silent laptop")
        send(link, "drive 40 110 0 0.3", quiet)
        link.close()
        time.sleep(0.3)
        check("disconnect mid-drive holds", robot.motion == "HOLD" and robot.notes[-1:] == ["disconnected"], str(robot.notes))
    finally:
        sot.JSON_ONLY = False
        robot.close()
    sot.JSON_ONLY = True
    try:
        selftest_v2(check, folder)
    finally:
        sot.JSON_ONLY = False
    ok = all(checks)
    print(f"captures kept in {folder}")
    print("SELFTEST " + ("PASSED" if ok else "FAILED"))
    return ok


def selftest_v2(check, folder):
    """The v2 verbs and status keys, shooter through the "wheel" prefix, and lut end to end."""
    import remote_lut
    quiet = lambda *_: None  # noqa: E731
    print("v2 commands and status keys")
    robot = FakeRemoteRobot()
    try:
        link = tl.Link("127.0.0.1", robot.port)
        st = status(link)
        keys = ("dist", "rpm_target", "rpm", "rpm_trim", "turret_trim", "table_rpm", "aimed", "wheel_ready", "feeding",
                "shots", "balls", "volts", "wheel", "zonefire", "upcell", "task", "last_task", "loop_ms")
        check("status has every v2 key, note still last", all(k in st for k in keys)
              and link.request("cmd status").rfind(" note=") > link.request("cmd status").rfind("loop_ms="),
              "missing " + ",".join(k for k in keys if k not in st))

        def reply(text):
            return do_cmd(link, text.split(), quiet)
        check("wheel power is clipped to 1.0", reply("wheel power 1.2") == "ok power 1.0 (clipped)")
        check("wheel target is clipped to 4500", reply("wheel target 5000") == "ok target 4500.0 (clipped)"
              and status(link)["wheel"] == "TARGET")
        check("wheel off / release", reply("wheel off") == "ok off" and status(link)["wheel"] == "OFF"
              and reply("wheel release") == "ok release" and status(link)["wheel"] == "ROBOT")
        reply("trim rpm 40")
        reply("trim turret -3")
        st = status(link)
        check("trim rpm / turret are absolute", st["rpm_trim"] == 40.0 and st["turret_trim"] == -3.0)
        reply("trim rpm 25")
        check("trim rpm sets, not adds; trim reset", status(link)["rpm_trim"] == 25.0 and reply("trim reset") == "ok trim reset"
              and status(link)["rpm_trim"] == 0.0)
        check("mark 1..6", reply("mark 4") == "ok mark 4" and reply("mark 7").startswith("err"))
        reply("zonefire on")
        reply("upcell far")
        st = status(link)
        check("zonefire, upcell", st["zonefire"] == 1.0 and st["upcell"] == "FAR" and reply("upcell none") == "ok upcell none"
              and status(link)["upcell"] == "none")
        reply("zonefire off")
        check("run shootAll: a task, then done", reply("run shootAll") == "ok run shootAll" and status(link)["task"] == "shootAll")
        t0 = time.monotonic()
        while status(link)["task"] != "none" and time.monotonic() - t0 < 5:
            time.sleep(0.05)
        check("   ... last_task shootAll:done", status(link)["last_task"] == "shootAll:done", status(link)["last_task"])
        reply("run shootContinuous timeout=0.5")
        check("one task at a time", reply("run shoot").startswith("err a task is running"))
        t0 = time.monotonic()
        while status(link)["task"] != "none" and time.monotonic() - t0 < 5:
            time.sleep(0.05)
        check("run's time limit", status(link)["last_task"] == "shootContinuous:timeout", status(link)["last_task"])
        check("unknown named command refused", reply("run nope").startswith("err can't run nope"))
        check("a named command without its numbers refused", reply("run waitUntilFull").startswith("err waitUntilFull needs"))
        check("wheel target 0 shows as OFF", reply("wheel target 0") == "ok target 0.0" and status(link)["wheel"] == "OFF"
              and reply("wheel release") == "ok release")
        check("aimfrom echoes the pose", reply("aimfrom 60 120 90") == "ok aimfrom 60.00 120.00 90.0"
              and reply("aimfrom off") == "ok aimfrom off")
        robot.kill(True)
        always = [reply(c) for c in FakeRemoteRobot.ALWAYS]
        check("killed: the always-accepted nine still answer ok", all(r.startswith("ok") for r in always))
        check("killed: anything else refused, hold too", reply("trim rpm 5").startswith("err killed")
              and reply("wheel power 0.3").startswith("err killed") and reply("hold").startswith("err killed"))
        robot.kill(False)
        robot.driver = True
        check("driver 1 driving: relocalize refused", reply("relocalize NEAR_RIGHT").startswith("err driver"))
        robot.driver = False
        reply("wheel target 3000")
        reply("zonefire on")
        reply("unjam on")
        reply("run shootContinuous")
        reply("stop")
        st = status(link)
        check("stop: wheel released, task cancelled, zone fire and unjam off", st["wheel"] == "ROBOT" and st["task"] == "none"
              and st["last_task"] == "shootContinuous:cancelled" and st["zonefire"] == 0.0 and not robot.unjam)
        reply("wheel power 0.3")
        link.close()
        time.sleep(1.4)
        check("a silent laptop: the wheel goes back to the robot's logic", robot.wheel_mode == "ROBOT")
        link = tl.Link("127.0.0.1", robot.port)
        reply("trim rpm 60")
        check("relocalize NEAR_RIGHT (and it resets the trims)", reply("relocalize NEAR_RIGHT") == "ok relocalize NEAR_RIGHT"
              and abs(status(link)["x"] - 7.99) < 0.5 and status(link)["rpm_trim"] == 0.0)
        link.close()
    finally:
        robot.close()

    print("shooter through Remote Tune's wheel commands")
    robot = FakeRemoteRobot()
    try:
        link = tl.Link("127.0.0.1", robot.port)
        real = tl.autotune

        def broken(link_, args_, out_=print, prefix="", limits=None):
            link_.cmd(prefix + "power 0.5")
            raise tl.LinkError("made-up failure")
        tl.autotune = broken
        try:
            shooter(link, SimpleNamespace(), quiet)
            check("an error mid-tune releases the wheel", False)
        except tl.LinkError:
            check("an error mid-tune releases the wheel", robot.commands[-1] == "wheel release" and robot.wheel_mode == "ROBOT")
        finally:
            tl.autotune = real
        a = SimpleNamespace(targets=[2500.0, 3200.0], hold=2.0, rounds=1, yes=True, verbose=False, aggressive=False,
                            lam=None, noise_frac=0.25)
        t0 = time.monotonic()
        res = shooter(link, a, quiet)
        bare = [c for c in robot.commands if c.split()[0] in ("power", "target", "off", "phase")]
        wheel = [c for c in robot.commands if c.startswith("wheel ")]
        check(f"shooter: every wheel command has the prefix ({time.monotonic() - t0:.0f} s real)",
              not bare and any(c.startswith("wheel power") for c in wheel) and any(c.startswith("wheel target") for c in wheel)
              and any(c.startswith("wheel phase") for c in wheel), f"{len(wheel)} wheel commands, bare {bare[:3]}")
        check("shooter: released at the end, best gains left set", robot.commands[-1] == "wheel release"
              and robot.wheel_mode == "ROBOT" and res["best"]["cost"] <= res["base"]["cost"]
              and abs(robot.fields["Shooter"]["KP"] - res["best"]["gains"]["KP"]) < 1e-12,
              f"cost {res['best']['cost']:.0f} vs baseline {res['base']['cost']:.0f}")
        # A dead encoder: the robot turns the wheel off during the staircase and refuses more wheel power.
        robot.encoder_dead = True
        try:
            shooter(link, SimpleNamespace(**dict(vars(a), targets=[2500.0], hold=1.0)), quiet)
            check("shooter: a dead encoder stops the tune", False)
        except tl.LinkError as e:
            check("shooter: a dead encoder stops the tune, wheel released", "encoder check" in str(e)
                  and robot.commands[-1] == "wheel release" and robot.wheel_mode == "ROBOT" and robot.wheel_problem is None,
                  str(e)[:90])
        robot.encoder_dead = False
        link.close()
    finally:
        robot.close()

    remote_lut.selftest_lut(FakeRemoteRobot, check, folder)


# ---------------------------------------------------------------- main

def main():
    if len(sys.argv) > 1 and sys.argv[1] == "t2":
        # transfer2 and the rail: tools/transfer2_tune.py's verbs (status, sweep, hold, balls, watch), same link flags.
        import transfer2_tune
        return transfer2_tune.main(sys.argv[2:])
    ap = argparse.ArgumentParser(
        description="Remote Tune from the laptop: drills, shooter autotune, the shot table, any command.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="Verbs: status | stop | goto X Y H | turn H | do <cmd words> | drill lag|spin|turnmodel|across|radial | "
               "apply | shooter | lut | session.\nThe module docstring (top of tools/remote_tune.py) has the details.")
    ap.add_argument("verb", nargs="?", choices=["status", "goto", "turn", "stop", "drill", "apply", "do", "shooter", "lut",
                                                "session"])
    ap.add_argument("words", nargs="*",
                    help="goto X Y H | turn H | drill KIND | do <any cmd, e.g. run shootAll, wheel target 3200>")
    ap.add_argument("--host", default=tl.DEFAULT_HOST)
    ap.add_argument("--port", type=int, default=tl.DEFAULT_PORT)
    ap.add_argument("--adb-forward", action="store_true", help="use adb forward and localhost (USB)")
    ap.add_argument("--speed", type=float, help="drive speed: goto/drills default 0.7 (and at most the robot's "
                                                 "MAX_REMOTE_SPEED); lut default 0.6, at most 0.7 unless --fast")
    ap.add_argument("--dwell", type=float, help="seconds to stand still: before each sprint (lag/across/radial, "
                                                 "default 0.5), after each spin (turnmodel, default 1.0)")
    ap.add_argument("--seconds", type=float, help="turnmodel: seconds of each spin (default 1.5, at most 3)")
    ap.add_argument("--reps", type=int, help="drill repetitions")
    ap.add_argument("--from", dest="from_pose", type=parse_pose, help="lag: x,y,h")
    ap.add_argument("--to", dest="to_pose", type=parse_pose, help="lag: x,y,h")
    ap.add_argument("--at", type=lambda s: parse_pose(s, 2), help="spin, turnmodel: x,y")
    ap.add_argument("--fire", action="store_true", help="across/radial: hold fire through each pass")
    ap.add_argument("--yes", action="store_true", help="don't wait for Enter (drills, lut) or ask (apply, shooter, --write)")
    ap.add_argument("--folder", help="where move shot captures go (default .claude/moveshotlogs/)")
    lut = ap.add_argument_group("lut (the shot table, ShotTables.SHOT_RPM)")
    lut.add_argument("--stops", type=int, help="how many stops (default: one per table row)")
    lut.add_argument("--distances", type=lambda s: [float(x) for x in s.split(",")],
                     help="the stops' distances to the aim point, comma-separated (instead of --stops)")
    lut.add_argument("--angle", type=float, default=15.0, help="degrees off the cell's front tried first (default 15)")
    lut.add_argument("--step", type=float, default=40.0, help="first trim step for a short/long mark, RPM (default 40)")
    lut.add_argument("--confirm", type=int, default=1, help="scored marks needed at one trim (default 1)")
    lut.add_argument("--no-fire", action="store_true", help="don't fire hands-free: driver 1's RB fires")
    lut.add_argument("--fast", action="store_true", help="allow --speed over 0.7 (this robot tips stopping from fast backward)")
    lut.add_argument("--resume", action="store_true", help="go on with the newest unfinished plan in .claude/lut/")
    lut.add_argument("--write", action="store_true", help="patch SHOT_RPM's initializer in ShotTables.java at the end")
    lut.add_argument("--java-file", help="the ShotTables.java to patch (default: the repo's)")
    sh = ap.add_argument_group("shooter (tune_link.py's autotune through Remote Tune's wheel commands)")
    sh.add_argument("--rounds", type=int, default=3, help="rounds after the fit (default 3)")
    sh.add_argument("--targets", type=lambda s: [float(x) for x in s.split(",")], default=list(tl.STEP_TARGETS),
                    help="closed-loop targets, comma-separated (default 2500,3200,3750,3200,2500)")
    sh.add_argument("--hold", type=float, default=3.0, help="seconds at each target")
    sh.add_argument("--verbose", action="store_true", help="print shooter_tune's full fit report")
    sh.add_argument("--aggressive", action="store_true", help="the KP rule's fastest setting")
    sh.add_argument("--lambda", dest="lam", type=float, help="the KP rule's closed-loop time constant, seconds")
    sh.add_argument("--noise-frac", type=float, default=0.25, help="the KP rule's noise cap")
    ap.add_argument("--selftest", action="store_true", help="run against a fake robot on this computer")
    args = ap.parse_args()
    if args.selftest:
        sys.exit(0 if selftest(args) else 1)
    if args.verb is None:
        ap.print_help()
        sys.exit(2)
    try:
        link = tl.connect(args)
    except tl.LinkError as e:
        print(e)
        sys.exit(2)
    try:
        print(f"connected: {link.hello}")
        if args.verb == "status":
            st = status(link)
            for k, v in st.items():
                print(f"   {k}: {v}")
        elif args.verb == "stop":
            send(link, "stop")
        elif args.verb == "do":
            do_cmd(link, args.words)
        elif args.verb == "shooter":
            if not args.yes:
                print(f"The wheel spins up to {max(args.targets):.0f} RPM and runs open loop up to power "
                      f"{WHEEL_MAX_POWER:.1f} for a few minutes. No balls in the robot, stand clear; Circle kills it.")
                if input("Type yes to start: ").strip().lower() != "yes":
                    raise Refused("not started")
            args.yes = True
            shooter(link, args)
        elif args.verb == "lut":
            import remote_lut
            remote_lut.lut(link, args)
        elif args.verb == "session":
            session(link, args)
        else:
            st = status(link)
            margin = float(st.get("margin", DEFAULT_MARGIN))
            speed = min(args.speed or 0.7, st.get("max_speed", 0.6))  # 0.7: full speed tips this robot
            # goto and turn end holding where they got to; drill ends with stop.
            if args.verb == "goto" and len(args.words) == 3:
                goto(link, tuple(float(w) for w in args.words), speed, margin)
            elif args.verb == "turn" and len(args.words) == 1:
                turn_to(link, float(args.words[0]), margin)
            elif args.verb == "drill" and len(args.words) == 1:
                drill(link, args)
            elif args.verb == "apply":
                apply(link, args.yes, args.folder)
            else:
                ap.print_help()
                sys.exit(2)
    except Refused as e:
        print(f"stopped: {e}")
        sys.exit(1)
    except tl.LinkError as e:
        print(f"stopped: {e} (the robot holds, fire, intake and wheel back to normal after {1.0:.0f} s of silence)")
        sys.exit(1)
    except KeyboardInterrupt:
        print("\nstopped (Ctrl-C)")
        try:
            send(link, "stop")
        except (Refused, tl.LinkError):
            pass  # can't reach it: the robot holds by itself after 1 s of silence
        sys.exit(1)
    finally:
        link.close()


if __name__ == "__main__":
    main()
