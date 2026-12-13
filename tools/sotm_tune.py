#!/usr/bin/env python3
"""Shooting-on-the-move tuner: reads the move-shot logs the robot writes (MoveShotLog.java) and tunes
ShotSolver's LEAD / PREDICT numbers, TurnPredictor and SHOT_FLIGHT_TIME, with the reasons.

    python tools/sotm_tune.py --pull                # copy the logs off the robot, analyze the newest
    python tools/sotm_tune.py log.csv [more.csv]    # analyze these logs
    python tools/sotm_tune.py --selftest            # no robot: made-up drills with known errors
Options: --plot (PNG next to the log), --json.

Part A uses the log alone, no human needed: A1 sanity, A2 how late Pedro's velocity is, A3 a replay of
MotionPredictor, DrivePredictor and ShotSolver (ported line for line from the Java) to check and tune
PREDICT, A4 the turn model (TurnPredictor), A5 each shot's timing, A6 the drive model (DrivePredictor,
from TeleOp's stick powers). Part B reads driver 2's marks on each volley (Move Shot Tune) for what only
the ball can show: the flight times (or the one-number ShotSolver.FLIGHT_TIME_SCALE) and the turret's delay.

Columns: the 22 the robot wrote until Dec 12 2026 (t_s ... mark), then four added Dec 13 2026:
forward_power, strafe_power (Drive.manualPowers(), robot-centric, nan in auto), motion_miss (inches,
ShotSolution.motionMissIn) and fire_held (1 while the motion gate held fire). A log or a streamed "m"
row with only the first 22 still loads: the four are filled with nan, nan, nan, 0. Logs written before
Dec 13 2026 (no MOTION_GATE in the '#' lines) are replayed with the old ShotSolver, the one that wrote them.

Sign conventions, the same as the Java and MoveShotLog:
    x, y      field inches, Pedro frame. heading: radians, counter-clockwise positive.
    omega     rad/s, counter-clockwise positive. turn_power: counter-clockwise positive (Pedro).
    turret    degrees in the robot frame, 0 = out the front, counter-clockwise positive.

Numpy only for the math. matplotlib is optional (only for --plot).
"""
import argparse
import bisect
import json
import math
import random
import subprocess
import sys
import tempfile
from collections import Counter
from itertools import product
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from shooter_tune import find_adb, runs  # the same adb finder and stretch splitter as the shooter tuner

REPO = Path(__file__).resolve().parent.parent
ROBOT_LOG_DIR = "/sdcard/FIRST/moveshotlogs"
LOCAL_LOG_DIR = REPO / ".claude" / "moveshotlogs"
ROBOT_LOG_CAPACITY = 60000          # MoveShotLog.CAPACITY: a log this long filled the buffer
# MoveShotLog.HEADER. Every log has the first 22 (OLD_COLUMNS); the last four came Dec 13 2026 and are optional.
OLD_COLUMNS = ["t_s", "x", "y", "heading", "vx", "vy", "omega", "turn_power", "goal_x", "goal_y", "aim_valid",
               "turret_cmd_deg", "turret_est_deg", "distance", "target_distance", "launch_vx", "launch_vy",
               "rpm_target", "rpm", "feeding", "shots", "mark"]
NEW_COLUMNS = ["forward_power", "strafe_power", "motion_miss", "fire_held"]
NEW_COLUMN_FILL = [math.nan, math.nan, math.nan, 0.0]   # what an old row gets for them
COLUMNS = OLD_COLUMNS + NEW_COLUMNS                    # what the robot writes now, and what the tools write
MARK_NAMES = {0: "none", 1: "scored", 2: "ahead", 3: "behind", 4: "short", 5: "long", 6: "scrap"}

# Field.java and AgateFlow.java.
FIELD_SIZE = 141.5
CELL_OPENING_HALF_WIDTH = 10.0
BALL_RADIUS = 1.4
LATERAL_ROOM = CELL_OPENING_HALF_WIDTH - BALL_RADIUS   # how far sideways the ball's center may miss and still go in
DEPTH_ROOM = 4.0                    # a guess: how far long or short a ball may land and still go in

# MotionPredictor.java and PIDF.smooth.
MIN_SAMPLE_SPACING_SEC = 0.008
MAX_SAMPLE_GAP_SEC = 0.25
MAX_FILTER = 0.99

SHOT_COUNT_DELAY = 0.03             # the shot counter sees a ball's RPM dip about this long after it leaves
GRID_DT = 0.005                     # the reference motion is resampled to this step
SG_HALF = 6                         # derivative window: 2 * 6 + 1 samples of 5 ms, 65 ms
MIN_VOLLEYS = 8                     # fewer marked volleys than this: a direction only, never a number
MIN_DIRECTION = 3                   # fewer than this: nothing at all
MIN_IMPROVEMENT = 0.10              # PREDICT's settings change only if validation error drops this much
BLOCK_SEC = 5.0                     # train / validation blocks: even blocks train, odd ones check
SIGMAS = (1.0, 2.0, 3.0, 4.5)       # spread of the miss (inches) tried by the mark model
STAND_SPEED, SPIN_RATE, BRAKE_ACCEL = 6.0, 0.6, 60.0   # drill guessing: in/s, rad/s, in/s^2
CATEGORIES = ("steady", "accelerating", "braking", "turning")

# The Java's values, used when a log's metadata doesn't have them. The keys from FLIGHT_TIME_SCALE on came with
# the Dec 13 2026 ShotSolver (NEW_KEYS); their values are the Java's as of then.
DEFAULTS = {"LEAD": False, "PREDICT": False, "TURRET_LATENCY_SEC": 0.08, "RELEASE_LATENCY_SEC": 0.03,
            "VELOCITY_LATENCY_SEC": 0.06, "USE_ACCEL": True, "ACCEL_FILTER": 0.7, "MAX_ACCEL": 200.0,
            "MAX_ANGULAR_ACCEL": 20.0, "LEAD_ITERATIONS": 3.0, "TP_ENABLED": True, "TP_LEAD_SEC": 0.08,
            "TP_MAX_TURN_RATE_DEG_PER_SEC": 360.0, "TP_TURN_TIME_CONSTANT_SEC": 0.15, "TURRET_DEG_PER_SEC": 300.0,
            "AIM_SHIFT_IN": 2.0, "RPM_TOLERANCE": 90.0,
            "SHOT_RPM": [(30.0, 3810), (32.0, 3575), (35.0, 3370), (39.0, 3220), (39.9, 3200), (47.0, 3355),
                         (50.3, 3450), (69.0, 3730), (70.2, 3750), (82.2, 3910)],
            "SHOT_FLIGHT_TIME": [(30.0, 0.31), (35.0, 0.38), (39.9, 0.45), (50.3, 0.56), (70.2, 0.72), (82.2, 0.80)],
            "FLIGHT_TIME_SCALE": 1.0, "STILL_SPEED": 2.5, "STILL_TURN_DEG_PER_SEC": 15.0, "TURN_RATE_FILTER": 0.5,
            "MOTION_GATE": True, "FLIGHT_TIME_ERROR": 0.15, "TIMING_ERROR_SEC": 0.03, "MAX_MOTION_MISS_IN": 4.0,
            "WHEEL_LAG_SEC": 0.15, "WHEEL_BEHIND_RPM": 150.0, "DP_ENABLED": True, "DP_MAX_FORWARD_SPEED": 85.0, "DP_MAX_STRAFE_SPEED": 70.0,
            "DP_TIME_CONSTANT_SEC": 0.25}
NEW_KEYS = ("FLIGHT_TIME_SCALE", "STILL_SPEED", "STILL_TURN_DEG_PER_SEC", "TURN_RATE_FILTER", "MOTION_GATE",
            "FLIGHT_TIME_ERROR", "TIMING_ERROR_SEC", "MAX_MOTION_MISS_IN", "WHEEL_LAG_SEC", "WHEEL_BEHIND_RPM", "DP_ENABLED",
            "DP_MAX_FORWARD_SPEED", "DP_MAX_STRAFE_SPEED", "DP_TIME_CONSTANT_SEC")
RELEASE_FRACTION = 0.8              # ShotSolver: once held, the miss must come down to this share of the limit
MIN_TIME_CONSTANT = 1e-3            # DrivePredictor: no dividing by a 0 time constant
MAX_SOLVE_GAP_SEC = 0.25            # ShotSolver: a longer gap between shot solves starts the turn filter and hold again

JSON_ONLY = False


def say(text=""):
    """Prints a line of the report (nothing in --json mode)."""
    if not JSON_ONLY:
        print(text)


def fmt(v, unit="", digits=0):
    return "-" if v is None or (isinstance(v, float) and math.isnan(v)) else f"{v:.{digits}f}{unit}"


# ---------------------------------------------------------------- reading a log

def read_log(path):
    """Reads one CSV log: '# key=value' lines, the header, then rows. Bad or cut-off lines are skipped."""
    meta, rows, header, skipped = {}, [], None, 0
    with open(path, encoding="utf-8", errors="replace") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            if line.startswith("#"):
                key, sep, value = line[1:].partition("=")
                if sep:
                    meta[key.strip()] = value.strip()
                continue
            if header is None:
                header = [h.strip() for h in line.split(",")]
                continue
            parts = line.split(",")
            if len(parts) != len(header):
                skipped += 1
                continue
            try:
                rows.append([float(p) for p in parts])
            except ValueError:
                skipped += 1
    if header is None or not rows:
        raise ValueError(f"{path}: no header or no rows")
    missing = [c for c in OLD_COLUMNS if c not in header]
    if missing:
        raise ValueError(f"{path}: missing columns {missing} (not a move-shot log?)")
    data = np.array(rows)
    log = {"path": str(path), "meta": meta, "rows_read": len(rows), "rows_skipped": skipped,
           "new_columns": all(c in header for c in NEW_COLUMNS)}
    for name in OLD_COLUMNS:
        log[name] = data[:, header.index(name)]
    # The four Dec 13 2026 columns: an older log just lacks them.
    for name, fill in zip(NEW_COLUMNS, NEW_COLUMN_FILL):
        log[name] = data[:, header.index(name)] if name in header else np.full(len(data), fill)
    # Keep only rows whose time goes forward.
    keep, last = np.zeros(len(data), bool), -np.inf
    for i, ti in enumerate(log["t_s"]):
        if np.isfinite(ti) and ti > last:
            keep[i], last = True, ti
    log["rows_skipped"] += int(len(data) - keep.sum())
    for name in COLUMNS:
        log[name] = log[name][keep]
    for name in ("aim_valid", "feeding", "mark", "fire_held"):
        log[name] = np.nan_to_num(log[name]).astype(int)
    log["shots"] = np.maximum.accumulate(np.nan_to_num(log["shots"]))
    return log


def row_ok(row):
    """A streamed "m" row the tools take: the 22 columns of a robot app before Dec 13 2026, or all 26."""
    return len(row) in (len(OLD_COLUMNS), len(COLUMNS))


def full_row(row):
    """A streamed "m" row with all 26 columns: an old 22-column row gets NEW_COLUMN_FILL for the last four."""
    row = list(row)
    return row + NEW_COLUMN_FILL if len(row) == len(OLD_COLUMNS) else row


def parse_table(text):
    """'30.0:0.31;35.0:0.38' -> [(30.0, 0.31), (35.0, 0.38)]."""
    rows = []
    for part in text.split(";"):
        d, sep, v = part.partition(":")
        if sep:
            rows.append((float(d), float(v)))
    if not rows:
        raise ValueError("empty table")
    return rows


def settings_from_meta(meta):
    """The settings the run used, from the log's '#' lines, with the Java's defaults for any missing."""
    s, missing = dict(DEFAULTS), []
    for key, default in DEFAULTS.items():
        if key not in meta:
            missing.append(key)
            continue
        try:
            if isinstance(default, bool):
                s[key] = meta[key].strip().lower() == "true"
            elif isinstance(default, list):
                s[key] = parse_table(meta[key])
            else:
                s[key] = float(meta[key])
        except ValueError:
            missing.append(key)
    s["LEAD_ITERATIONS"] = int(s["LEAD_ITERATIONS"])
    s["alliance"] = meta.get("alliance", "?")
    # A log from before the Dec 13 2026 ShotSolver: replayed with the solver that wrote it (ShotSolver.solve_legacy).
    s["legacy"] = "MOTION_GATE" not in meta
    if s["legacy"]:
        missing = [k for k in missing if k not in NEW_KEYS]
    return s, missing


# ---------------------------------------------------------------- the Java, ported

def lookup(table, x):
    """LookupTable.at: straight line between the two nearest rows, end values past the ends."""
    if x <= table[0][0]:
        return table[0][1]
    if x >= table[-1][0]:
        return table[-1][1]
    for (x0, y0), (x1, y1) in zip(table, table[1:]):
        if x <= x1:
            return y0 + (y1 - y0) * (x - x0) / (x1 - x0)
    return table[-1][1]


def wrap_deg(d):
    """Angles.wrapDegrees: -180..180 (Math.IEEEremainder)."""
    return math.remainder(d, 360.0)


def wrap_rad_array(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def not_negative(seconds):
    return seconds if seconds > 0 else 0.0


def smooth(old, now, filt):
    """PIDF.smooth: filter 0 takes the new value, closer to 1 keeps more of the old one."""
    f = min(max(filt, 0.0), MAX_FILTER)
    return f * old + (1 - f) * now


def next_accel(accel, previous, now, dt, most, filt):
    """MotionPredictor.nextAccel: the change per second, capped and smoothed; 0 when the velocity reaches or crosses 0."""
    if (previous > 0 and now <= 0) or (previous < 0 and now >= 0):
        return 0.0
    raw = max(-most, min(most, (now - previous) / dt))
    smoothed = smooth(accel, raw, filt)
    return 0.0 if math.isnan(smoothed) else smoothed


def compensate(measured, accel, lag):
    """MotionPredictor.compensate: the velocity lag seconds later; a sign flip gives 0."""
    v = measured + accel * lag
    flipped = (measured > 0 and v < 0) or (measured < 0 and v > 0)
    return 0.0 if flipped else v


def axis(position, measured, accel, lag, seconds):
    """MotionPredictor.axis: (position, velocity) after seconds; a braking axis stops at 0."""
    v = compensate(measured, accel, lag)
    if v == 0 and measured != 0:
        return position, 0.0
    t = seconds
    if v * accel < 0:
        t = min(t, -v / accel)
    end = position + v * t + 0.5 * accel * t * t
    return end, (0.0 if t < seconds else v + accel * seconds)


class MotionPredictor:
    """MotionPredictor.java. s holds ShotSolver's statics, read on every call like the Java."""

    def __init__(self, s):
        self.s = s
        self.have_previous = False
        self.previous_time = 0.0
        self.previous = (0.0, 0.0, 0.0)
        self.ax = self.ay = self.alpha = 0.0

    def update(self, vx, vy, omega, now):
        if not all(math.isfinite(v) for v in (vx, vy, omega, now)):
            return
        dt = now - self.previous_time
        if not self.have_previous or dt < 0 or dt > MAX_SAMPLE_GAP_SEC:
            self.ax = self.ay = self.alpha = 0.0
        elif dt < MIN_SAMPLE_SPACING_SEC:
            return
        else:
            most, most_alpha, filt = abs(self.s["MAX_ACCEL"]), abs(self.s["MAX_ANGULAR_ACCEL"]), self.s["ACCEL_FILTER"]
            self.ax = next_accel(self.ax, self.previous[0], vx, dt, most, filt)
            self.ay = next_accel(self.ay, self.previous[1], vy, dt, most, filt)
            self.alpha = next_accel(self.alpha, self.previous[2], omega, dt, most_alpha, filt)
        self.have_previous = True
        self.previous_time = now
        self.previous = (vx, vy, omega)

    def predict(self, pose, velocity, seconds):
        """((x, y, heading), (vx, vy, omega)) seconds from now."""
        t = not_negative(seconds)
        lag = not_negative(self.s["VELOCITY_LATENCY_SEC"])
        use = self.s["USE_ACCEL"]
        out = [axis(p, v, a if use else 0.0, lag, t)
               for p, v, a in zip(pose, velocity, (self.ax, self.ay, self.alpha))]
        return tuple(o[0] for o in out), tuple(o[1] for o in out)


def angle_off_front(x, y, cx, cy):
    """ShotTables.angleOffFront, degrees."""
    dx, dy = x - cx, y - cy
    length = math.hypot(dx, dy)
    if length < 1e-9:
        return 0.0
    front = 1 if cy > FIELD_SIZE / 2 else -1
    return math.degrees(math.acos(max(-1.0, min(1.0, front * dy / length))))


def shifted_aim(x, y, cx, cy, shift_in):
    """ShotTables.shiftedAim: the cell moved across its opening, toward the HIVE wall facing the robot."""
    angle = math.radians(angle_off_front(x, y, cx, cy))
    away = 1 if x < cx else -1
    shift = max(-CELL_OPENING_HALF_WIDTH, min(CELL_OPENING_HALF_WIDTH, away * shift_in * math.sin(angle)))
    return cx + shift, cy


def wheel_scale(forward, strafe, turn):
    """DrivePredictor.wheelScale: what Pedro's Mecanum multiplies every power by so no wheel goes past 1.
    Works on numbers and on numpy arrays."""
    fl, fr = forward - strafe - turn, forward + strafe + turn
    bl, br = forward + strafe - turn, forward - strafe + turn
    most = np.maximum.reduce([np.ones_like(np.asarray(forward, float)), np.abs(fl), np.abs(fr), np.abs(bl), np.abs(br)])
    return 1 / most if np.ndim(most) else 1 / float(most)


def toward(position, measured, asked, model, tau, seconds):
    """DrivePredictor.toward: one axis after seconds, (position, velocity). The velocity starts at measured and
    changes by (asked - model) x the share of a first-order change that happens in that time, never past asked."""
    share = 1 - math.exp(-seconds / tau)
    change = (asked - model) * share
    end = measured + change
    if change > 0:
        end = min(end, max(measured, asked))
    else:
        end = max(end, min(measured, asked))
    kept = (end - measured) / change if change != 0 else 0.0
    extra = (asked - model) * (seconds - tau * share) * kept
    return position + measured * seconds + extra, end


class DrivePredictor:
    """DrivePredictor.java: TeleOp's prediction from the stick powers. s holds the settings (DP_* and TurnPredictor's
    TP_MAX_TURN_RATE_DEG_PER_SEC and TP_TURN_TIME_CONSTANT_SEC), read on every call like the Java's statics."""

    def __init__(self, s):
        self.s = s
        self.asked = [0.0, 0.0, 0.0]        # field vx, vy (in/s) and turn (rad/s) the sticks ask for
        self.model = [0.0, 0.0, 0.0]        # where the first-order model is on its way there

    def drive_tau(self):
        return max(self.s["DP_TIME_CONSTANT_SEC"], MIN_TIME_CONSTANT)

    def turn_tau(self):
        return max(self.s["TP_TURN_TIME_CONSTANT_SEC"], MIN_TIME_CONSTANT)

    def update(self, forward, strafe, turn, heading, dt):
        """Once per loop with the robot-centric powers sent (0 with the sticks let go), heading in radians, dt seconds."""
        scale = wheel_scale(forward, strafe, turn)
        f = forward * scale * self.s["DP_MAX_FORWARD_SPEED"]
        left = strafe * scale * self.s["DP_MAX_STRAFE_SPEED"]
        asked = (f * math.cos(heading) - left * math.sin(heading), f * math.sin(heading) + left * math.cos(heading),
                 math.radians(turn * scale * self.s["TP_MAX_TURN_RATE_DEG_PER_SEC"]))
        self.asked = [0.0 if math.isnan(a) else a for a in asked]
        seconds = max(dt, 0.0)
        keep = (math.exp(-seconds / self.drive_tau()),) * 2 + (math.exp(-seconds / self.turn_tau()),)
        self.model = [a + (m - a) * k for a, m, k in zip(self.asked, self.model, keep)]

    def predict(self, pose, velocity, seconds):
        """((x, y, heading), (vx, vy, omega)) seconds from now: the measured velocity plus the change still to come."""
        t = seconds if seconds > 0 else 0.0
        taus = (self.drive_tau(), self.drive_tau(), self.turn_tau())
        out = [toward(p, v, a, m, tau, t) for p, v, a, m, tau in zip(pose, velocity, self.asked, self.model, taus)]
        return tuple(o[0] for o in out), tuple(o[1] for o in out)


class ShotSolver:
    """ShotSolver.solve (shots only, not passes), as of Dec 13 2026: the velocity steadied (turn rate smoothed, a
    standing robot counts as 0), each of the two moments solved whole, FLIGHT_TIME_SCALE, and the motion gate with
    its hold. s["legacy"] (a log from before then) replays the solver that wrote it instead (solve_legacy)."""

    def __init__(self, s):
        self.s = s
        self.motion = MotionPredictor(s)
        self.sticks = None
        self.turn_rate, self.have_turn_rate = 0.0, False
        self.standing = self.not_turning = False
        self.last_solve = math.nan
        self.hold = "NONE"                  # ShotSolver.Hold: NONE, MOVING or WHEEL

    def solve(self, x, y, heading, vx, vy, omega, goal_x, goal_y, now, sticks=None):
        """sticks: the DrivePredictor that saw this loop's stick powers (TeleOp), or None (auto)."""
        s = self.s
        if s.get("legacy"):
            return self.solve_legacy(x, y, heading, vx, vy, omega, goal_x, goal_y, now)
        # Also with PREDICT off, so the estimate is ready the moment PREDICT is turned on.
        self.motion.update(vx, vy, omega, now)
        # After a gap the smoothed turn rate and the hold are from another moment: start again (the first solve too).
        if not (now - self.last_solve <= MAX_SOLVE_GAP_SEC):
            self.have_turn_rate = False
            self.hold = "NONE"
        self.last_solve = now
        self.sticks = sticks if sticks is not None and s["DP_ENABLED"] else None
        robot, goal = (x, y, heading), (goal_x, goal_y)
        velocity = self.steadied(vx, vy, omega)
        release = self.aim_at(robot, velocity, goal, s["RELEASE_LATENCY_SEC"] if s["PREDICT"] else 0.0)
        turret = self.aim_at(robot, velocity, goal, s["TURRET_LATENCY_SEC"] if s["PREDICT"] else 0.0)
        miss = self.motion_miss(release, turret, robot, velocity, goal)
        rpm_change = self.rpm_change(release, robot, velocity, goal)
        self.hold = self.hold_for(miss, rpm_change)
        gx, gy = release["goal"]
        return {"turret_deg": turret["turret_deg"], "distance": release["distance"],
                "target_distance": math.hypot(gx - release["from"][0], gy - release["from"][1]),
                "rpm": lookup(s["SHOT_RPM"], release["distance"]), "launch_vx": release["velocity"][0],
                "launch_vy": release["velocity"][1], "flight": release["flight"], "motion_miss": miss,
                "rpm_change": rpm_change, "steady": self.hold == "NONE", "hold": self.hold}

    def steadied(self, vx, vy, omega):
        """ShotSolver.steadied: Pedro's velocity, the turn rate smoothed, and all of it 0 for a standing robot."""
        s = self.s
        if not (math.isfinite(vx) and math.isfinite(vy) and math.isfinite(omega)):
            return vx, vy, omega
        self.turn_rate = smooth(self.turn_rate, omega, s["TURN_RATE_FILTER"]) if self.have_turn_rate else omega
        if not math.isfinite(self.turn_rate):
            self.turn_rate = omega
        self.have_turn_rate = True
        self.standing = math.hypot(vx, vy) < s["STILL_SPEED"]
        self.not_turning = abs(math.degrees(self.turn_rate)) < s["STILL_TURN_DEG_PER_SEC"]
        return (0.0 if self.standing else vx, 0.0 if self.standing else vy, 0.0 if self.not_turning else self.turn_rate)

    def flight_time(self, distance):
        return lookup(self.s["SHOT_FLIGHT_TIME"], distance) * self.s["FLIGHT_TIME_SCALE"]

    def aim_at(self, robot, velocity, goal, seconds):
        """ShotSolver.aimAt: the shot solved whole for the moment seconds from now (its pose, velocity, virtual goal)."""
        s = self.s
        if seconds > 0 and self.sticks is not None:
            frm, vel = self.sticks.predict(robot, velocity, seconds)
        elif seconds > 0:
            # No sticks: the measured acceleration, but not on a part that counts as 0 (noise, or a brake's tail).
            p, v = self.motion.predict(robot, velocity, seconds)
            st, nt = self.standing, self.not_turning
            frm = (robot[0] if st else p[0], robot[1] if st else p[1], robot[2] if nt else p[2])
            vel = (0.0 if st else v[0], 0.0 if st else v[1], 0.0 if nt else v[2])
        else:
            frm, vel = robot, velocity
        gx, gy = shifted_aim(frm[0], frm[1], goal[0], goal[1], s["AIM_SHIFT_IN"])
        aim_x, aim_y = gx, gy
        flight = self.flight_time(math.hypot(aim_x - frm[0], aim_y - frm[1]))
        if s["LEAD"]:
            for _ in range(s["LEAD_ITERATIONS"]):
                flight = self.flight_time(math.hypot(aim_x - frm[0], aim_y - frm[1]))
                aim_x, aim_y = gx - vel[0] * flight, gy - vel[1] * flight
        field_angle = math.atan2(aim_y - frm[1], aim_x - frm[0])
        return {"from": frm, "velocity": vel, "goal": (gx, gy), "flight": flight,
                "distance": math.hypot(aim_x - frm[0], aim_y - frm[1]),
                "turret_deg": wrap_deg(math.degrees(field_angle - frm[2]))}

    def motion_miss(self, release, turret, robot, velocity, goal):
        """ShotSolver.motionMiss: inches across the opening the shot may miss by because the robot moves."""
        s = self.s
        to_x, to_y = release["goal"][0] - release["from"][0], release["goal"][1] - release["from"][1]
        to_goal = math.hypot(to_x, to_y)
        vel = release["velocity"]
        across = 0.0 if to_goal < 1e-9 else abs(vel[0] * to_y - vel[1] * to_x) / to_goal
        lead_miss = across * release["flight"] * (abs(s["FLIGHT_TIME_ERROR"]) if s["LEAD"] else 1.0)
        later = (s["TURRET_LATENCY_SEC"] if s["PREDICT"] else 0.0) + abs(s["TIMING_ERROR_SEC"])
        turn_deg = wrap_deg(self.aim_at(robot, velocity, goal, later)["turret_deg"] - turret["turret_deg"])
        miss = lead_miss + abs(math.radians(turn_deg)) * turret["distance"]
        return 0.0 if math.isnan(miss) else miss

    def rpm_change(self, release, robot, velocity, goal):
        """ShotSolver.rpmChange: how much the RPM the shot needs changes in WHEEL_LAG_SEC."""
        s = self.s
        later = (s["RELEASE_LATENCY_SEC"] if s["PREDICT"] else 0.0) + abs(s["WHEEL_LAG_SEC"])
        change = lookup(s["SHOT_RPM"], self.aim_at(robot, velocity, goal, later)["distance"]) \
            - lookup(s["SHOT_RPM"], release["distance"])
        return 0.0 if math.isnan(change) else change

    def hold_for(self, miss, rpm_change):
        """ShotSolver.holdFor: once holding, it lets go a little under the limit (RELEASE_FRACTION)."""
        s = self.s
        if not s["MOTION_GATE"]:
            return "NONE"
        ease = 1.0 if self.hold == "NONE" else RELEASE_FRACTION
        if miss > abs(s["MAX_MOTION_MISS_IN"]) * ease:
            return "MOVING"
        if abs(rpm_change) > abs(s["WHEEL_BEHIND_RPM"]) * ease:
            return "WHEEL"
        return "NONE"

    def solve_legacy(self, x, y, heading, vx, vy, omega, goal_x, goal_y, now):
        """ShotSolver.solve before Dec 13 2026: no steadying, the turret aimed from its own pose at the release's aim
        point, no FLIGHT_TIME_SCALE, no motion gate. Only for replaying the logs it wrote."""
        s = self.s
        self.motion.update(vx, vy, omega, now)
        shot, launch, turret_from = (x, y, heading), (vx, vy), (x, y, heading)
        if s["PREDICT"]:
            shot, v = self.motion.predict((x, y, heading), (vx, vy, omega), s["RELEASE_LATENCY_SEC"])
            launch = (v[0], v[1])
            turret_from = self.motion.predict((x, y, heading), (vx, vy, omega), s["TURRET_LATENCY_SEC"])[0]
        gx, gy = shifted_aim(shot[0], shot[1], goal_x, goal_y, s["AIM_SHIFT_IN"])
        aim_x, aim_y = gx, gy
        flight = lookup(s["SHOT_FLIGHT_TIME"], math.hypot(aim_x - shot[0], aim_y - shot[1]))
        if s["LEAD"]:
            for _ in range(s["LEAD_ITERATIONS"]):
                flight = lookup(s["SHOT_FLIGHT_TIME"], math.hypot(aim_x - shot[0], aim_y - shot[1]))
                aim_x, aim_y = gx - launch[0] * flight, gy - launch[1] * flight
        distance = math.hypot(aim_x - shot[0], aim_y - shot[1])
        field_angle = math.atan2(aim_y - turret_from[1], aim_x - turret_from[0])
        return {"turret_deg": wrap_deg(math.degrees(field_angle - turret_from[2])), "distance": distance,
                "target_distance": math.hypot(gx - shot[0], gy - shot[1]), "rpm": lookup(s["SHOT_RPM"], distance),
                "launch_vx": launch[0], "launch_vy": launch[1], "flight": flight, "motion_miss": math.nan,
                "rpm_change": math.nan, "steady": True, "hold": "NONE"}


def estimate_toward(from_deg, sent_deg, seconds, deg_per_sec):
    """Turret.estimateToward: the turret estimate moves toward the command at deg_per_sec."""
    step = max(deg_per_sec, 0.0) * max(seconds, 0.0)
    gap = sent_deg - from_deg
    return sent_deg if abs(gap) <= step else from_deg + math.copysign(step, gap)


# ---------------------------------------------------------------- the reference motion

def sg_derivative(values):
    """Savitzky-Golay first derivative (order 2, centered, so no lag) on a GRID_DT grid. Edges are NaN."""
    k = np.arange(-SG_HALF, SG_HALF + 1)
    out = np.correlate(values, k / (GRID_DT * np.sum(k * k)), mode="same")
    out[:SG_HALF] = np.nan
    out[-SG_HALF:] = np.nan
    return out


def reference_motion(log):
    """Pose, velocity and acceleration from the logged pose alone (differentiated, centered: no lag),
    plus Pedro's velocity, on an even 5 ms grid. Breaks in the log are NaN rows."""
    t = log["t_s"]
    good = np.isfinite(log["x"]) & np.isfinite(log["y"]) & np.isfinite(log["heading"])
    good &= np.isfinite(log["vx"]) & np.isfinite(log["vy"]) & np.isfinite(log["omega"])
    keys = ("t", "x", "y", "h", "vx", "vy", "om", "ax", "ay", "al", "pvx", "pvy", "pom")
    parts = {k: [] for k in keys}
    for r in runs(good, t, max_gap=0.1):
        if t[r[-1]] - t[r[0]] < 0.4:
            continue
        tg = np.arange(t[r[0]], t[r[-1]], GRID_DT)
        x, y = np.interp(tg, t[r], log["x"][r]), np.interp(tg, t[r], log["y"][r])
        h = np.interp(tg, t[r], np.unwrap(log["heading"][r]))
        vx, vy, om = sg_derivative(x), sg_derivative(y), sg_derivative(h)
        seg = {"t": tg, "x": x, "y": y, "h": h, "vx": vx, "vy": vy, "om": om,
               "ax": sg_derivative(vx), "ay": sg_derivative(vy), "al": sg_derivative(om),
               "pvx": np.interp(tg, t[r], log["vx"][r]), "pvy": np.interp(tg, t[r], log["vy"][r]),
               "pom": np.interp(tg, t[r], log["omega"][r])}
        for k in keys:
            parts[k].append(seg[k])
            parts[k].append(np.array([tg[-1] + GRID_DT / 2 if k == "t" else np.nan]))
    if not parts["t"]:
        return None
    return {k: np.concatenate(v) for k, v in parts.items()}


def at(ref, key, times):
    """ref[key] at these times (NaN across breaks and outside the log)."""
    return np.interp(times, ref["t"], ref[key], left=np.nan, right=np.nan)


def motion_category(speed, a_par, omega):
    """steady / accelerating / braking / turning, from the reference motion."""
    if abs(omega) > 1.0 and speed < 10:
        return "turning"
    if a_par > 40:
        return "accelerating"
    if a_par < -40:
        return "braking"
    return "steady"


# ---------------------------------------------------------------- A1. sanity

def sanity(log, s, missing):
    t = log["t_s"]
    dt = np.diff(t) if len(t) > 1 else np.array([0.0])
    nan_pose = ~(np.isfinite(log["x"]) & np.isfinite(log["y"]) & np.isfinite(log["heading"]))
    speed = np.hypot(log["vx"], log["vy"])
    shots = int(log["shots"][-1] - log["shots"][0])
    marks = Counter(int(m) for m in log["mark"] if m != 0)
    info = {"rows": len(t), "duration_s": float(t[-1] - t[0]), "rate_hz": float(1 / np.median(dt)) if dt.any() else None,
            "dt_p95_ms": float(np.percentile(dt, 95) * 1000), "gaps_over_100ms": int((dt > 0.1).sum()),
            "nan_pose_rows": int(nan_pose.sum()), "aim_rows": int(log["aim_valid"].sum()),
            "speed_median": float(np.nanmedian(speed)), "speed_max": float(np.nanmax(speed)),
            "omega_max": float(np.nanmax(np.abs(log["omega"]))), "shots": shots,
            "marks": {MARK_NAMES.get(k, str(k)): v for k, v in sorted(marks.items())},
            "buffer_full": log["rows_read"] >= ROBOT_LOG_CAPACITY, "missing_settings": missing}
    say("A1. SANITY")
    say(f"   {info['rows']} rows over {info['duration_s']:.1f} s ({log['rows_skipped']} bad or cut-off lines skipped); "
        f"loop {fmt(info['rate_hz'], ' Hz')}, 95% under {info['dt_p95_ms']:.1f} ms, {info['gaps_over_100ms']} gaps over 100 ms")
    say(f"   NaN poses: {info['nan_pose_rows']} rows. Aimed at the HIVE: {info['aim_rows']} rows")
    if log["new_columns"]:
        info["stick_rows"] = int(stick_rows(log).sum())
        info["held_rows"] = int(((log["fire_held"] == 1) & (log["aim_valid"] == 1)).sum())
        miss = log["motion_miss"][np.isfinite(log["motion_miss"])]
        say(f"   driven by the sticks: {info['stick_rows']} rows. Motion gate held fire: {info['held_rows']} aimed rows"
            + (f"; motion miss median {np.median(miss):.1f}, 95% under {np.percentile(miss, 95):.1f} in" if len(miss) else ""))
    else:
        say("   a log from before Dec 13 2026: no stick powers, motion miss or fire held columns")
    say(f"   speed (Pedro): median {info['speed_median']:.0f}, top {info['speed_max']:.0f} in/s; "
        f"fastest turn {math.degrees(info['omega_max']):.0f} deg/s")
    say(f"   shots counted: {shots}. Marks: " + (", ".join(f"{k} {v}" for k, v in info["marks"].items()) or "none"))
    say(f"   LEAD {'on' if s['LEAD'] else 'off'}, PREDICT {'on' if s['PREDICT'] else 'off'}, "
        f"TurnPredictor {'on' if s['TP_ENABLED'] else 'off'}, alliance {s['alliance']}")
    if missing:
        say(f"   !! not in the log's settings, the Java's defaults used: {', '.join(missing)}")
    if info["buffer_full"]:
        say("   !! the log is full (MoveShotLog.CAPACITY rows): later loops are missing")
    return info


# ---------------------------------------------------------------- A2. velocity lag

def fit_lag(ref, pedro_keys, ref_keys, acc_keys, acc_min, max_lag=0.2):
    """The delay L that best lines up Pedro's velocity with the pose's own derivative:
    least squares of pedro(t) - reference(t - L), over moments with real acceleration."""
    shifts = int(max_lag / GRID_DT)
    err = np.full(shifts + 1, np.nan)
    stats = []
    for k in range(shifts + 1):
        sse, n, sst, cross, ref_sq = 0.0, 0, 0.0, 0.0, 0.0
        for pk, rk, ak in zip(pedro_keys, ref_keys, acc_keys):
            p, r, a = ref[pk][k:], ref[rk][:len(ref[rk]) - k], ref[ak][k:]
            m = np.isfinite(p) & np.isfinite(r) & (np.abs(a) > acc_min)
            sse += float(np.sum((p[m] - r[m]) ** 2))
            sst += float(np.sum((p[m] - p[m].mean()) ** 2)) if m.any() else 0.0
            cross += float(np.sum(p[m] * r[m]))
            ref_sq += float(np.sum(r[m] ** 2))
            n += int(m.sum())
        if n >= 200:
            err[k] = sse / n
        stats.append((sse, sst, cross, ref_sq, n))
    if np.all(np.isnan(err)):
        return None
    k = int(np.nanargmin(err))
    frac = 0.0
    if 0 < k < shifts and np.isfinite(err[k - 1]) and np.isfinite(err[k + 1]):
        curve = err[k - 1] - 2 * err[k] + err[k + 1]
        if curve > 0:
            frac = 0.5 * (err[k - 1] - err[k + 1]) / curve
    sse, sst, cross, ref_sq, n = stats[k]
    sse0, sst0 = stats[0][0], stats[0][1]
    return {"lag": (k + frac) * GRID_DT, "r2": 1 - sse / sst if sst > 0 else None,
            "r2_at_zero": 1 - sse0 / sst0 if sst0 > 0 else None, "rms": math.sqrt(sse / n),
            "gain": cross / ref_sq if ref_sq > 0 else None, "samples": n, "at_edge": k == shifts}


def velocity_lag(log, ref, s):
    """Section A2: how late Pedro's velocity is, against the derivative of the logged pose."""
    say()
    say("A2. HOW LATE PEDRO'S VELOCITY IS (for VELOCITY_LATENCY_SEC)")
    if ref is None:
        say("   no stretch of good poses long enough")
        return {}
    out = {"xy": fit_lag(ref, ("pvx", "pvy"), ("vx", "vy"), ("ax", "ay"), 30.0),
           "omega": fit_lag(ref, ("pom",), ("om",), ("al",), 2.0)}
    for key, label, unit in (("xy", "driving (vx, vy)", "in/s"), ("omega", "turning (omega)", "rad/s")):
        r = out[key]
        if r is None:
            say(f"   {label}: not enough acceleration in the log to see a delay")
            continue
        say(f"   {label}: Pedro's velocity is {r['lag'] * 1000:.0f} ms behind the pose's own derivative"
            f"{' (the edge of the search: maybe more)' if r['at_edge'] else ''}; lined up there it explains "
            f"{fmt(r['r2'] * 100 if r['r2'] is not None else None, '%')} of it (unshifted {fmt(r['r2_at_zero'] * 100 if r['r2_at_zero'] is not None else None, '%')}), "
            f"what's left {r['rms']:.2f} {unit}, scale {fmt(r['gain'], '', 2)}, {r['samples']} samples")
    xy = out["xy"]
    if xy:
        say(f"   setting: VELOCITY_LATENCY_SEC = {s['VELOCITY_LATENCY_SEC']}; measured {xy['lag']:.3f}")
        if xy["gain"] is not None and abs(xy["gain"] - 1) > 0.1:
            say(f"   !! Pedro's velocity is {xy['gain']:.2f} x the pose's derivative: check the Pinpoint's units or scale")
    # Pedro's velocity as a plain difference of its own pose: then the pose and the velocity share their delay.
    t, x, vx = log["t_s"], log["x"], log["vx"]
    ok = np.isfinite(x) & np.isfinite(vx)
    i = np.flatnonzero(ok[1:] & ok[:-1]) + 1
    if len(i) > 100:
        diff = (x[i] - x[i - 1]) / (t[i] - t[i - 1])
        ratio = float(np.sqrt(np.mean((vx[i] - diff) ** 2)) / max(np.sqrt(np.mean(vx[i] ** 2)), 1e-9))
        out["difference_ratio"] = ratio
        if ratio < 0.15:
            say("   note: Pedro's velocity is close to a plain loop-to-loop difference of its pose, so its delay "
                "is about half a loop plus any smoothing")
    say("   This is the delay relative to the logged pose. If the Pinpoint's pose is itself late, or smoothed the "
        "same way as the velocity, the log can't see it: both move together.")
    if xy and xy["lag"] < 0.01 and s["VELOCITY_LATENCY_SEC"] > 0.03:
        say("   !! almost no delay found, yet VELOCITY_LATENCY_SEC is set: either Pedro's velocity really is on time, "
            "or the pose is late by the same amount (see the line above). The brake drill's marks decide.")
    return out


# ---------------------------------------------------------------- A3. replaying the shot solver

def aimed_rows(log):
    """Rows where the robot solved a shot (aim_valid) with a good pose and velocity: the rows
    MotionPredictor.update() ran on."""
    ok = log["aim_valid"] == 1
    for c in ("x", "y", "heading", "vx", "vy", "omega"):
        ok &= np.isfinite(log[c])
    return np.flatnonzero(ok)


def agreement(logged, replayed, exact_tol, slope_tol, min_r):
    """How well a logged quantity matches the replay. Row by row they can't match exactly: the robot's
    solver reads its own clock a moment apart from the log's, so near MotionPredictor's 8 ms spacing it
    sometimes picks other samples for the acceleration (and the CSV keeps 0.1 ms and 0.01 in/s). So for
    a quantity PREDICT or LEAD changed, the check is the slope of logged on replayed (1 = same settings,
    a wrong VELOCITY_LATENCY_SEC moves it at once) and their correlation; for one they didn't change,
    a plain difference."""
    logged, replayed = np.asarray(logged, float), np.asarray(replayed, float)
    ok = np.isfinite(logged) & np.isfinite(replayed)
    logged, replayed = logged[ok], replayed[ok]
    if len(logged) < 20:
        return {"n": int(len(logged)), "ok": False}
    if np.sqrt(np.mean(replayed ** 2)) < 0.2:
        p99 = float(np.percentile(np.abs(logged - replayed), 99))
        return {"n": int(len(logged)), "p99": p99, "ok": p99 <= exact_tol}
    slope = float(np.sum(logged * replayed) / np.sum(replayed ** 2))
    r = float(np.corrcoef(logged, replayed)[0, 1])
    return {"n": int(len(logged)), "slope": slope, "r": r, "slope_tol": slope_tol, "min_r": min_r,
            "ok": abs(slope - 1) <= slope_tol and r >= min_r}


def stick_rows(log):
    """Rows the driver's sticks drove (TeleOp): forward_power is there. nan in auto and in logs before Dec 13 2026."""
    return np.isfinite(log["forward_power"]) & np.isfinite(log["strafe_power"])


def port_check(log, s):
    """Replays ShotSolver over the aimed rows with the logged settings and compares with what the
    robot logged: what PREDICT did to the velocity, what LEAD did to the distance, the distance
    to the shifted cell, and (logs from Dec 13 2026 on) the motion miss and when the gate held fire.
    DrivePredictor is updated on every row with a good pose, as Robot.update() does, and used on
    the rows the sticks drove. Returns a dict (no printing)."""
    solver = ShotSolver(s)
    sticks = DrivePredictor(s)
    rows = aimed_rows(log)
    aimed = np.zeros(len(log["t_s"]), bool)
    aimed[rows] = True
    driven = stick_rows(log)
    good = np.ones(len(log["t_s"]), bool)
    for c in ("x", "y", "heading", "vx", "vy", "omega"):
        good &= np.isfinite(log[c])
    keys = ("launch", "lead", "target", "miss", "held", "sticks")
    rep = {k: [] for k in keys}
    got = {k: [] for k in keys}
    d_turret, predicted, from_sticks = [], {}, 0
    t = log["t_s"]
    for i in range(len(t)):
        if good[i] and not s.get("legacy"):
            # Robot.update(): the powers sent this loop, zero without a drive() call (auto), and the loop's dt.
            f, l, w = ((log["forward_power"][i], log["strafe_power"][i],
                        log["turn_power"][i] if np.isfinite(log["turn_power"][i]) else 0.0) if driven[i] else (0.0, 0.0, 0.0))
            sticks.update(f, l, w, log["heading"][i], t[i] - t[i - 1] if i else 0.0)
        if not aimed[i]:
            continue
        use_sticks = driven[i] and not s.get("legacy")
        from_sticks += int(use_sticks and s["DP_ENABLED"])
        sol = solver.solve(log["x"][i], log["y"][i], log["heading"][i], log["vx"][i], log["vy"][i],
                           log["omega"][i], log["goal_x"][i], log["goal_y"][i], log["t_s"][i],
                           sticks if use_sticks else None)
        pose, vel = (log["x"][i], log["y"][i], log["heading"][i]), (log["vx"][i], log["vy"][i], log["omega"][i])
        predicted[int(i)] = solver.motion.predict(pose, vel, s["RELEASE_LATENCY_SEC"])
        rep["launch"] += [sol["launch_vx"] - vel[0], sol["launch_vy"] - vel[1]]
        got["launch"] += [log["launch_vx"][i] - vel[0], log["launch_vy"][i] - vel[1]]
        if use_sticks:
            # The stick rows alone too: in a log that is mostly auto they would hide in the pooled numbers.
            rep["sticks"] += rep["launch"][-2:]
            got["sticks"] += got["launch"][-2:]
        rep["lead"].append(sol["distance"] - sol["target_distance"])
        got["lead"].append(log["distance"][i] - log["target_distance"][i])
        rep["target"].append(sol["target_distance"])
        got["target"].append(log["target_distance"][i])
        rep["miss"].append(sol["motion_miss"])
        got["miss"].append(log["motion_miss"][i])
        rep["held"].append(0 if sol["steady"] else 1)
        got["held"].append(int(log["fire_held"][i]))
        # The turret command has TurnPredictor's lead and the trim on top: compare only where neither should be.
        no_lead = s["PREDICT"] or not s["TP_ENABLED"] or not np.isfinite(log["turn_power"][i]) or abs(log["turn_power"][i]) < 0.02
        if no_lead and abs(log["omega"][i]) < 0.2 and np.isfinite(log["turret_cmd_deg"][i]):
            d_turret.append(abs(wrap_deg(sol["turret_deg"] - log["turret_cmd_deg"][i])))
    out = {"rows": len(rows), "predicted": predicted, "legacy": bool(s.get("legacy")), "from_sticks": from_sticks,
           "launch": agreement(got["launch"], rep["launch"], 0.05, 0.05, 0.9),
           "lead": agreement(got["lead"], rep["lead"], 0.05, 0.01, 0.99),
           "turret_median": float(np.median(d_turret)) if d_turret else None}
    target = np.abs(np.array(got["target"]) - np.array(rep["target"]))
    target = target[np.isfinite(target)]
    out["target"] = {"n": int(len(target)), "p99": float(np.percentile(target, 99)) if len(target) else None}
    out["target"]["ok"] = len(target) >= 20 and out["target"]["p99"] <= 0.3
    out["ok"] = out["launch"]["ok"] and out["lead"]["ok"] and out["target"]["ok"]
    if not s.get("legacy") and log["new_columns"]:
        # The miss goes through the prediction too, so it gets the same slope test as the launch velocity.
        out["miss"] = agreement(got["miss"], rep["miss"], 0.1, 0.1, 0.9)
        held_got, held_rep = np.array(got["held"]), np.array(rep["held"])
        same = float(np.mean(held_got == held_rep)) if len(held_got) else 1.0
        # Row by row the hold can flip a loop apart near the limit (the hysteresis, the clock): 95% is plenty.
        out["held"] = {"n": int(len(held_got)), "logged": int(held_got.sum()), "replayed": int(held_rep.sum()),
                       "same": same, "ok": same >= 0.95}
        out["ok"] = out["ok"] and out["miss"]["ok"] and out["held"]["ok"]
        if len(got["sticks"]) >= 40:
            out["sticks"] = agreement(got["sticks"], rep["sticks"], 0.05, 0.05, 0.9)
            out["ok"] = out["ok"] and out["sticks"]["ok"]
    return out


def print_port(port):
    say("   port check (the replay with the logged settings against the logged columns):")
    if port["rows"] == 0:
        say("      no aimed rows: nothing to check")
        return
    if port["legacy"]:
        say("      a log from before Dec 13 2026 (no MOTION_GATE in its settings): replayed with the old ShotSolver that"
            " wrote it, no motion gate, no stick prediction")
    elif port["from_sticks"]:
        say(f"      {port['from_sticks']} of {port['rows']} aimed rows predicted from the sticks (DrivePredictor), the rest"
            " from the measured acceleration (MotionPredictor)")
    for key, what in (("launch", "launch velocity minus measured (PREDICT's change)"),
                      ("lead", "distance minus target_distance (LEAD's change)"),
                      ("sticks", "the same on the stick rows alone (DrivePredictor's change)"),
                      ("miss", "motion miss (the gate's inches)")):
        a = port.get(key)
        if a is None:
            continue
        if "slope" in a:
            say(f"      {what}: logged = {a['slope']:.3f} x replayed, correlation {a['r']:.3f} "
                f"(needs within {a['slope_tol']} of 1 and {a['min_r']}) {'ok' if a['ok'] else 'OFF'}")
        else:
            say(f"      {what}: nearly zero, 99% match within {fmt(a.get('p99'), '', 3)} {'ok' if a['ok'] else 'OFF'}")
    if "held" in port:
        h = port["held"]
        say(f"      fire held by the gate: logged {h['logged']}, replayed {h['replayed']} of {h['n']} rows, the same on "
            f"{h['same'] * 100:.1f}% (needs 95%) {'ok' if h['ok'] else 'OFF'}")
    say(f"      distance to the shifted cell: 99% match within {fmt(port['target']['p99'], ' in', 3)} "
        f"{'ok' if port['target']['ok'] else 'OFF'}")
    if port["turret_median"] is not None:
        say(f"      turret command vs the replayed aim (loops with no turn lead): median {port['turret_median']:.1f} deg"
            + ("  !! trim, the turret limits, or a sign/frame mismatch" if port["turret_median"] > 5 else ""))
    if port["ok"]:
        say("      PASS: the Python matches the robot, so the replays below are what the robot would do")
    else:
        say("      !! FAIL: the port or the log's settings are off (settings changed in Panels mid-run?). "
            "Trust nothing in A3 below.")


def score_targets(log, ref, s, rows):
    """For each aimed row: where the robot really was RELEASE_LATENCY_SEC and TURRET_LATENCY_SEC later
    (interpolated from the log), its true velocity then, the lever arms, and the motion category."""
    t = log["t_s"][rows]
    rel, tur = not_negative(s["RELEASE_LATENCY_SEC"]), not_negative(s["TURRET_LATENCY_SEC"])
    tg = {"xR": at(ref, "x", t + rel), "yR": at(ref, "y", t + rel), "vxR": at(ref, "vx", t + rel),
          "vyR": at(ref, "vy", t + rel), "xT": at(ref, "x", t + tur), "yT": at(ref, "y", t + tur),
          "hT": at(ref, "h", t + tur)}
    vx, vy, om = at(ref, "vx", t), at(ref, "vy", t), at(ref, "om", t)
    ax, ay = at(ref, "ax", t), at(ref, "ay", t)
    speed = np.hypot(vx, vy)
    a_par = (ax * vx + ay * vy) / np.maximum(speed, 1e-6)
    distance = np.where(np.isfinite(log["distance"][rows]), log["distance"][rows], 50.0)
    tg["flight"] = np.array([lookup(s["SHOT_FLIGHT_TIME"], d) * s["FLIGHT_TIME_SCALE"] for d in distance])
    tg["lever"] = distance
    usable = np.ones(len(rows), bool)
    for k in ("xR", "yR", "vxR", "vyR", "xT", "yT", "hT"):
        usable &= np.isfinite(tg[k])
    moving = (speed > 3) | (np.abs(om) > 0.3)
    tg["score"] = usable & moving & np.isfinite(a_par)
    tg["score"][np.arange(len(rows)) % 3 != 0] = False      # every third loop is plenty, and three times as fast
    tg["category"] = [motion_category(sp, a, o) if ok else None for sp, a, o, ok in zip(speed, a_par, om, tg["score"])]
    tg["block"] = (np.floor(t / BLOCK_SEC).astype(int) % 2)
    return tg


def replay_grid(log, s, rows, tg, grid):
    """Runs MotionPredictor with every setting in grid at once (one column each) over the aimed rows,
    the way the robot would have, and adds up each setting's miss (inches squared):
    position error at release + (velocity error at release x flight time)^2
    + position error at the turret's moment + (heading error there x distance)^2.
    Arrays are (horizon, axis, setting): horizons release and turret, axes x, y, heading."""
    K = len(grid["lag"])
    lag, filt, use = np.maximum(grid["lag"], 0), np.clip(grid["filter"], 0, MAX_FILTER), grid["use"]
    most = np.vstack([np.abs(grid["max_accel"]), np.abs(grid["max_accel"]), np.abs(grid["max_alpha"])])
    seconds = np.array([not_negative(s["RELEASE_LATENCY_SEC"]), not_negative(s["TURRET_LATENCY_SEC"])])[:, None, None]
    acc = np.zeros((3, K))
    have, prev_t, prev = False, 0.0, np.zeros(3)
    sums, counts = {0: np.zeros(K), 1: np.zeros(K)}, {0: 0, 1: 0}
    cat_sums, cat_n = {c: np.zeros(K) for c in CATEGORIES}, Counter()
    base_sums, base_cat = {0: 0.0, 1: 0.0}, Counter()
    first_column = {}
    cols = np.column_stack([log[c][rows] for c in ("t_s", "x", "y", "heading", "vx", "vy", "omega")])
    for j in range(len(rows)):
        now, pose, vel = cols[j, 0], cols[j, 1:4], cols[j, 4:7]
        dt = now - prev_t
        if not have or dt < 0 or dt > MAX_SAMPLE_GAP_SEC:
            acc = np.zeros((3, K))
            have, prev_t, prev = True, now, vel
        elif dt >= MIN_SAMPLE_SPACING_SEC:
            raw = np.clip(((vel - prev) / dt)[:, None], -most, most)
            acc = filt * acc + (1 - filt) * raw
            acc[((prev > 0) & (vel <= 0)) | ((prev < 0) & (vel >= 0))] = 0.0   # reached or crossed 0: start again
            prev_t, prev = now, vel
        if not tg["score"][j]:
            continue
        # MotionPredictor.axis for every axis, both moments and every setting at once.
        a = np.where(use, acc, 0.0)
        m = vel[:, None]
        v = m + a * lag
        v = np.where(((m > 0) & (v < 0)) | ((m < 0) & (v > 0)), 0.0, v)
        stopped = (v == 0) & (m != 0)
        with np.errstate(divide="ignore", invalid="ignore"):
            t = np.where(v * a < 0, np.minimum(seconds, -v / np.where(a == 0, 1.0, a)), seconds)
        end = np.where(stopped, pose[:, None], pose[:, None] + v * t + 0.5 * a * t * t)
        end_v = np.where(stopped | (t < seconds), 0.0, v + a * seconds)
        flight, lever = tg["flight"][j], tg["lever"][j]
        cost = ((end[0, 0] - tg["xR"][j]) ** 2 + (end[0, 1] - tg["yR"][j]) ** 2
                + ((end_v[0, 0] - tg["vxR"][j]) ** 2 + (end_v[0, 1] - tg["vyR"][j]) ** 2) * flight ** 2
                + (end[1, 0] - tg["xT"][j]) ** 2 + (end[1, 1] - tg["yT"][j]) ** 2
                + (wrap_rad_array(end[1, 2] - tg["hT"][j]) * lever) ** 2)
        x, y, h = pose
        base = ((x - tg["xR"][j]) ** 2 + (y - tg["yR"][j]) ** 2
                + ((vel[0] - tg["vxR"][j]) ** 2 + (vel[1] - tg["vyR"][j]) ** 2) * flight ** 2
                + (x - tg["xT"][j]) ** 2 + (y - tg["yT"][j]) ** 2
                + (math.remainder(h - tg["hT"][j], 2 * math.pi) * lever) ** 2)
        block, cat = int(tg["block"][j]), tg["category"][j]
        sums[block] += cost
        counts[block] += 1
        base_sums[block] += base
        cat_sums[cat] += cost
        cat_n[cat] += 1
        base_cat[cat] += base
        if len(first_column) < 300:
            first_column[int(rows[j])] = (float(end[0, 0, 0]), float(end[0, 1, 0]))
    return {"train": sums[0] / max(counts[0], 1), "val": sums[1] / max(counts[1], 1), "n": dict(counts),
            "base_train": base_sums[0] / max(counts[0], 1), "base_val": base_sums[1] / max(counts[1], 1),
            "cat": {c: cat_sums[c] / cat_n[c] for c in CATEGORIES if cat_n[c]}, "cat_n": dict(cat_n),
            "base_cat": {c: base_cat[c] / cat_n[c] for c in CATEGORIES if cat_n[c]}, "first_column": first_column}


def make_grid(settings_list):
    """A grid (dict of arrays) from a list of (lag, filter, max_accel, max_alpha, use_accel)."""
    cols = list(zip(*settings_list))
    return {"lag": np.array(cols[0], float), "filter": np.array(cols[1], float),
            "max_accel": np.array(cols[2], float), "max_alpha": np.array(cols[3], float),
            "use": np.array(cols[4], bool)}


def logged_setting(s):
    return (s["VELOCITY_LATENCY_SEC"], s["ACCEL_FILTER"], s["MAX_ACCEL"], s["MAX_ANGULAR_ACCEL"], s["USE_ACCEL"])


def search_prediction(log, ref, s):
    """Section A3: score PREDICT with the logged settings, then search for better ones (coarse grid,
    then a finer one around the best), choosing on the train blocks and checking on the others."""
    say()
    say("A3. PREDICT (MotionPredictor) REPLAYED AGAINST WHERE THE ROBOT REALLY WENT")
    port = port_check(log, s)
    print_port(port)
    out = {"port": {k: v for k, v in port.items() if k != "predicted"}}
    rows = aimed_rows(log)
    if ref is None or len(rows) < 300:
        say(f"   only {len(rows)} aimed rows (need 300): no prediction scoring")
        return out, port
    tg = score_targets(log, ref, s, rows)
    if tg["score"].sum() < 100:
        say("   the robot barely moved while aiming: nothing to score")
        return out, port
    logged = logged_setting(s)
    coarse = [logged, (logged[0], logged[1], logged[2], logged[3], False)]
    coarse += [(lag, f, a, al, True) for lag, f, a, al in product((0, 0.03, 0.06, 0.09, 0.12, 0.15),
                                                                  (0, 0.5, 0.8, 0.95), (100, 200, 400), (10, 20, 40))]
    res = replay_grid(log, s, rows, tg, make_grid(coarse))
    best = coarse[int(np.argmin(res["train"]))]
    fine = [logged] + [best]
    if best[4]:
        fine += [(max(best[0] + dl, 0), min(max(best[1] + df, 0), 0.97), best[2] * am, best[3] * bm, True)
                 for dl, df, am, bm in product((-0.02, -0.01, 0, 0.01, 0.02), (-0.1, 0, 0.1),
                                               (0.7, 1, 1.4), (0.7, 1, 1.4))]
    res2 = replay_grid(log, s, rows, tg, make_grid(fine))
    b = int(np.argmin(res2["train"]))
    best = fine[b]
    rms = {"none": (math.sqrt(res["base_train"]), math.sqrt(res["base_val"])),
           "logged": (math.sqrt(res2["train"][0]), math.sqrt(res2["val"][0])),
           "best": (math.sqrt(res2["train"][b]), math.sqrt(res2["val"][b]))}
    gain = 1 - rms["best"][1] / rms["logged"][1] if rms["logged"][1] > 0 else 0.0
    recommend = gain >= MIN_IMPROVEMENT and rms["best"][0] < rms["logged"][0]
    names = ("VELOCITY_LATENCY_SEC", "ACCEL_FILTER", "MAX_ACCEL", "MAX_ANGULAR_ACCEL", "USE_ACCEL")
    say(f"   scored {res['n'][0]} + {res['n'][1]} moving loops (train + check, alternating {BLOCK_SEC:.0f} s blocks). "
        "Miss = RMS inches a shot would be off from the pose, velocity and heading predictions alone:")
    say("                     train    check")
    say(f"   no prediction   {rms['none'][0]:6.2f}   {rms['none'][1]:6.2f}   (PREDICT off: the pose and velocity as measured)")
    say(f"   logged settings {rms['logged'][0]:6.2f}   {rms['logged'][1]:6.2f}")
    say(f"   best found      {rms['best'][0]:6.2f}   {rms['best'][1]:6.2f}   "
        + ", ".join(f"{n} {v}" for n, v in zip(names, (round(best[0], 3), round(best[1], 2), round(best[2]), round(best[3]), best[4]))))
    say("   by motion (RMS inches, all blocks):  none   logged    best")
    for c in CATEGORIES:
        if c in res2["cat"]:
            say(f"      {c:<13} {res2['cat_n'][c]:6d} loops  {math.sqrt(res['base_cat'][c]):6.2f}  "
                f"{math.sqrt(res2['cat'][c][0]):6.2f}  {math.sqrt(res2['cat'][c][b]):6.2f}")
    if recommend:
        say(f"   the best settings beat the logged ones by {gain * 100:.0f}% on the check blocks (needs {MIN_IMPROVEMENT * 100:.0f}%): recommended")
    else:
        say(f"   the best settings beat the logged ones by {gain * 100:.0f}% on the check blocks (needs "
            f"{MIN_IMPROVEMENT * 100:.0f}%): keep the logged ones")
    if not s["PREDICT"]:
        say("   (PREDICT was off in this run: these numbers are what it would do if turned on)")
    out.update(rms=rms, best=dict(zip(names, best)), logged=dict(zip(names, logged)), gain=gain, recommend=recommend,
               first_column=res2["first_column"])
    return out, port


# ---------------------------------------------------------------- A4. turn model

def fit_turn_model(log, ref, s):
    """Section A4: TurnPredictor's first-order model, rate' = (turn * MAX - rate) / tau, fitted to the
    turn rate from the heading. MAX is a straight least-squares fit for each tau tried."""
    say()
    say("A4. TURN MODEL (TurnPredictor: MAX_TURN_RATE_DEG_PER_SEC, TURN_TIME_CONSTANT_SEC)")
    t, turn = log["t_s"], log["turn_power"]
    if ref is None:
        say("   no good poses")
        return {}
    ok = np.isfinite(turn) & np.isfinite(log["x"]) & np.isfinite(log["heading"])
    measured = np.degrees(at(ref, "om", t))
    speed = np.hypot(at(ref, "vx", t), at(ref, "vy", t))
    # Pedro scales every power down when a wheel would pass 1 (DrivePredictor.wheelScale). Logs from Dec 13 2026
    # have the drive powers, so the turn is scaled the same; older ones don't: slow rows only, as before.
    driven = stick_rows(log)
    scale = np.where(driven, wheel_scale(np.nan_to_num(log["forward_power"]), np.nan_to_num(log["strafe_power"]),
                                         np.nan_to_num(turn)), 1.0)
    turn = np.where(ok, turn * scale, turn)
    use = ok & np.isfinite(measured) & ((speed < 15) | driven)
    if use.sum() < 200 or np.nanmax(np.abs(np.where(use, turn, 0))) < 0.3:
        say("   not enough turning with the stick while standing or creeping (need 200 loops, turn power past 0.3; "
            "remote_tune.py drill turnmodel records it)")
        return {}
    taus = np.append(np.geomspace(0.02, 1.0, 60), max(s["TP_TURN_TIME_CONSTANT_SEC"], 1e-3))
    num, den, ww, wsum, n = np.zeros(len(taus)), np.zeros(len(taus)), 0.0, 0.0, 0
    for r in runs(ok, t, max_gap=0.1):
        rate = np.full(len(taus), turn[r[0]])
        for k, i in enumerate(r):
            dt = t[i] - t[r[k - 1]] if k else 0.0
            rate = turn[i] + (rate - turn[i]) * np.exp(-max(dt, 0.0) / taus)
            if use[i]:
                num += rate * measured[i]
                den += rate * rate
                ww += measured[i] ** 2
                wsum += measured[i]
                n += 1
    sst = ww - wsum ** 2 / n
    gains = num / np.maximum(den, 1e-12)
    sse = ww - num ** 2 / np.maximum(den, 1e-12)
    best = int(np.argmin(sse[:-1]))
    old_max = s["TP_MAX_TURN_RATE_DEG_PER_SEC"]
    sse_old = old_max ** 2 * den[-1] - 2 * old_max * num[-1] + ww
    out = {"max_rate": float(gains[best]), "tau": float(taus[best]), "r2": float(1 - sse[best] / sst),
           "rms": float(math.sqrt(max(sse[best], 0) / n)), "rms_logged": float(math.sqrt(max(sse_old, 0) / n)),
           "r2_logged": float(1 - sse_old / sst), "rows": n}
    out["recommend"] = out["r2"] >= 0.8 and out["rms"] < 0.9 * out["rms_logged"]
    say(f"   fitted on {n} loops (" + ("Pedro's wheel scaling from the logged drive powers"
                                    if driven.any() else "moving under 15 in/s; this log has no drive powers") + ")")
    say(f"   fit:    MAX {out['max_rate']:.0f} deg/s, time constant {out['tau']:.3f} s: explains {out['r2'] * 100:.0f}%, "
        f"off by {out['rms']:.0f} deg/s RMS")
    say(f"   logged: MAX {old_max:.0f} deg/s, time constant {s['TP_TURN_TIME_CONSTANT_SEC']:.3f} s: explains "
        f"{out['r2_logged'] * 100:.0f}%, off by {out['rms_logged']:.0f} deg/s RMS")
    if out["r2"] < 0.8:
        say("   !! the first-order model fits poorly: the turn may saturate, slip, or lag more than the model allows")
    say("   (LEAD_SEC, the turret's own delay, can't come from the log: no turret sensor. The spin drill's marks give it.)")
    return out


# ---------------------------------------------------------------- A6. drive model

def fit_drive_model(log, ref, s):
    """Section A6: DrivePredictor's model from the rows the sticks drove (TeleOp, logs from Dec 13 2026 on).
    Full power drives at MAX_FORWARD_SPEED forward and MAX_STRAFE_SPEED sideways (after Pedro's wheel scaling),
    and the velocity closes on what is asked first-order, time constant TIME_CONSTANT_SEC. The fit runs in the
    field frame, the way DrivePredictor runs it (the asked velocity turns with the robot): for each time constant
    tried, the asked velocity from unit forward and unit strafe power is filtered first-order and the two speeds
    are a straight least-squares fit to the velocity from the pose. Checked in the robot frame too: the steady
    speed per unit power where the sticks held still for a while."""
    say()
    say("A6. DRIVE MODEL (DrivePredictor: MAX_FORWARD_SPEED, MAX_STRAFE_SPEED, TIME_CONSTANT_SEC)")
    t = log["t_s"]
    driven = stick_rows(log) & np.isfinite(log["x"]) & np.isfinite(log["y"]) & np.isfinite(log["heading"])
    if ref is None or not driven.any():
        say("   no stick powers in this log (auto, Remote Tune's own drives, or a log from before Dec 13 2026): "
            "nothing to fit. Drive Move Shot Tune with the sticks for a minute: full stick forward, back and sideways, "
            "let go, and some half stick.")
        return {}
    turn = np.where(np.isfinite(log["turn_power"]), log["turn_power"], 0.0)
    scale = wheel_scale(np.nan_to_num(log["forward_power"]), np.nan_to_num(log["strafe_power"]), turn)
    uf = np.where(driven, np.nan_to_num(log["forward_power"]) * scale, 0.0)
    ul = np.where(driven, np.nan_to_num(log["strafe_power"]) * scale, 0.0)
    h = log["heading"]
    vx, vy = at(ref, "vx", t), at(ref, "vy", t)
    use = driven & np.isfinite(vx) & np.isfinite(vy)
    rows_f, rows_l = int((use & (np.abs(uf) > 0.3)).sum()), int((use & (np.abs(ul) > 0.3)).sum())
    fit_f, fit_l = rows_f >= 100, rows_l >= 100
    old = (s["DP_MAX_FORWARD_SPEED"], s["DP_MAX_STRAFE_SPEED"], s["DP_TIME_CONSTANT_SEC"])
    if use.sum() < 300 or not (fit_f or fit_l):
        say(f"   too little data: {int(use.sum())} stick loops, {rows_f} past 0.3 forward power, {rows_l} past 0.3 strafe "
            "(need 300 loops and 100 past 0.3 on an axis). Nothing fitted; the settings stay.")
        return {"rows": int(use.sum()), "rows_forward": rows_f, "rows_strafe": rows_l}
    taus = np.append(np.geomspace(0.03, 1.5, 60), max(old[2], MIN_TIME_CONSTANT))
    K = len(taus)
    mff, mfl, mll, bf_v, bl_v = (np.zeros(K) for _ in range(5))
    vv, vsum, n = 0.0, np.zeros(2), 0
    for r in runs(driven, t, max_gap=0.1):
        c, si = np.cos(h[r[0]]), np.sin(h[r[0]])
        af = np.tile([uf[r[0]] * c, uf[r[0]] * si], (K, 1))        # filtered, from unit forward speed (K, 2)
        al = np.tile([-ul[r[0]] * si, ul[r[0]] * c], (K, 1))       # filtered, from unit strafe speed
        for k, i in enumerate(r):
            dt = t[i] - t[r[k - 1]] if k else 0.0
            keep = np.exp(-max(dt, 0.0) / taus)[:, None]
            c, si = math.cos(h[i]), math.sin(h[i])
            rf, rl = np.array([uf[i] * c, uf[i] * si]), np.array([-ul[i] * si, ul[i] * c])
            af = rf + (af - rf) * keep
            al = rl + (al - rl) * keep
            if use[i]:
                v = np.array([vx[i], vy[i]])
                mff += np.sum(af * af, axis=1)
                mfl += np.sum(af * al, axis=1)
                mll += np.sum(al * al, axis=1)
                bf_v += af @ v
                bl_v += al @ v
                vv += float(v @ v)
                vsum += v
                n += 1
    sst = vv - float(vsum @ vsum) / n

    def sse_for(f, l, j):
        return vv - 2 * f * bf_v[j] - 2 * l * bl_v[j] + f * f * mff[j] + 2 * f * l * mfl[j] + l * l * mll[j]

    best = None
    for j in range(K - 1):
        # An axis without enough stick on it stays at the setting; the other is fitted alone.
        if fit_f and fit_l:
            det = mff[j] * mll[j] - mfl[j] ** 2
            if det <= 1e-12:
                continue
            f = (bf_v[j] * mll[j] - bl_v[j] * mfl[j]) / det
            l = (bl_v[j] * mff[j] - bf_v[j] * mfl[j]) / det
        elif fit_f:
            f, l = (bf_v[j] - old[1] * mfl[j]) / max(mff[j], 1e-12), old[1]
        else:
            f, l = old[0], (bl_v[j] - old[0] * mfl[j]) / max(mll[j], 1e-12)
        e = sse_for(f, l, j)
        if best is None or e < best[0]:
            best = (e, f, l, taus[j])
    e, f, l, tau = best
    e_old = sse_for(old[0], old[1], K - 1)
    out = {"max_forward": float(f), "max_strafe": float(l), "tau": float(tau), "rows": n, "rows_forward": rows_f,
           "rows_strafe": rows_l, "fitted_forward": fit_f, "fitted_strafe": fit_l,
           "r2": float(1 - e / sst) if sst > 0 else None, "rms": float(math.sqrt(max(e, 0) / n)),
           "r2_logged": float(1 - e_old / sst) if sst > 0 else None, "rms_logged": float(math.sqrt(max(e_old, 0) / n))}
    out["recommend"] = out["r2"] is not None and out["r2"] >= 0.8 and out["rms"] < 0.9 * out["rms_logged"]

    # Robot frame, steady sticks: the speed per unit power once the powers held for 3 time constants.
    steady = {"forward": [], "strafe": []}
    since = 0.0
    for i in range(1, len(t)):
        same = driven[i] and driven[i - 1] and abs(uf[i] - uf[i - 1]) < 0.02 and abs(ul[i] - ul[i - 1]) < 0.02 \
            and t[i] - t[i - 1] < 0.1
        since = since + (t[i] - t[i - 1]) if same else 0.0
        if use[i] and since > 3 * tau:
            c, si = math.cos(h[i]), math.sin(h[i])
            forward, left = vx[i] * c + vy[i] * si, -vx[i] * si + vy[i] * c
            if abs(uf[i]) > 0.3:
                steady["forward"].append(forward / uf[i])
            if abs(ul[i]) > 0.3:
                steady["strafe"].append(left / ul[i])
    out["steady_forward"] = float(np.median(steady["forward"])) if len(steady["forward"]) >= 20 else None
    out["steady_strafe"] = float(np.median(steady["strafe"])) if len(steady["strafe"]) >= 20 else None

    say(f"   fitted on {n} stick loops ({rows_f} past 0.3 forward power, {rows_l} past 0.3 strafe; powers after Pedro's"
        " wheel scaling)")
    say(f"   fit:    forward {f:.1f} in/s" + ("" if fit_f else " (kept: too little forward stick)")
        + f", strafe {l:.1f} in/s" + ("" if fit_l else " (kept: too little strafe)")
        + f", time constant {tau:.3f} s: explains {fmt(out['r2'] * 100 if out['r2'] is not None else None, '%')}, "
        f"off by {out['rms']:.1f} in/s RMS")
    say(f"   logged: forward {old[0]:.1f}, strafe {old[1]:.1f} in/s, time constant {old[2]:.3f} s: explains "
        f"{fmt(out['r2_logged'] * 100 if out['r2_logged'] is not None else None, '%')}, off by {out['rms_logged']:.1f} in/s RMS")
    say(f"   robot frame, sticks held steady 3 time constants: forward {fmt(out['steady_forward'], ' in/s', 1)} "
        f"({len(steady['forward'])} loops), strafe {fmt(out['steady_strafe'], ' in/s', 1)} ({len(steady['strafe'])} loops) "
        "per unit power (- = not enough steady stick)")
    if out["r2"] is not None and out["r2"] < 0.8:
        say("   !! the first-order model fits poorly: wheel slip, a wall the robot pushed against, or Pedro's pose hold"
            " fighting the sticks. Only DrivePredictor's change is used (the measured velocity is the start), so a"
            " poor fit hurts less than it reads")
    elif not out["recommend"]:
        say("   the settings explain it about as well: keep them")
    return out


# ---------------------------------------------------------------- A5. shots

def find_shots(log, ref, s):
    """One dict per counted shot: timing, wheel speed before the dip, and the motion when it left."""
    t, shots, feeding = log["t_s"], log["shots"], log["feeding"]
    rises = np.flatnonzero(np.diff(shots) > 0) + 1
    feed_starts = np.flatnonzero((feeding[1:] == 1) & (feeding[:-1] == 0)) + 1
    tol = s["RPM_TOLERANCE"]
    out, previous = [], None
    for i in rises:
        for _ in range(int(shots[i] - shots[i - 1])):
            released = t[i] - SHOT_COUNT_DELAY
            j = max(int(np.searchsorted(t, released, side="right")) - 1, 0)
            # The aim the ball left with is about RELEASE_LATENCY_SEC old (ShotSolver's comment).
            k = max(int(np.searchsorted(t, released - s["RELEASE_LATENCY_SEC"], side="right")) - 1, 0)
            fs = feed_starts[feed_starts <= i]
            start = int(fs[-1]) if len(fs) else None
            window = (t >= released - 0.06) & (t <= released)
            before = float(np.max(log["rpm"][window])) if window.any() else float(log["rpm"][j])
            shot = {"row": int(i), "t": float(released), "feed_start": start,
                    "rail_to_count": float(t[i] - t[start]) if start is not None and t[i] - t[start] < 3 else None,
                    "rpm_error": before - float(log["rpm_target"][j]), "distance": float(log["distance"][k]),
                    "goal": (float(log["goal_x"][k]), float(log["goal_y"][k])), "pose": (float(log["x"][j]), float(log["y"][j])),
                    "launch": (float(log["launch_vx"][k]), float(log["launch_vy"][k])),
                    "turret_gap": abs(wrap_deg(log["turret_cmd_deg"][j] - log["turret_est_deg"][j])),
                    "aim_moved": abs(wrap_deg(log["turret_cmd_deg"][j] - log["turret_cmd_deg"][max(j - 1, 0)]))}
            shot["wheel_fault"] = abs(shot["rpm_error"]) > tol
            same_burst = previous is not None and start is not None and previous["feed_start"] == start
            shot["gap"] = shot["t"] - previous["t"] if same_burst else None
            add_motion(shot, ref, s)
            out.append(shot)
            previous = shot
    return out


def add_motion(shot, ref, s):
    """The true motion when the ball left, split along the line of fire (radial, + toward the goal)
    and across it (tangential, + counter-clockwise around the goal)."""
    tr = shot["t"]
    v = np.array([at(ref, "vx", tr), at(ref, "vy", tr)]) if ref is not None else np.array([np.nan, np.nan])
    before = np.array([at(ref, "vx", tr - 0.3), at(ref, "vy", tr - 0.3)]) if ref is not None else v
    a = np.array([at(ref, "ax", tr), at(ref, "ay", tr)]) if ref is not None else v
    if ref is not None and np.isfinite(at(ref, "x", tr)):
        shot["pose"] = (float(at(ref, "x", tr)), float(at(ref, "y", tr)))
    pos = np.array(shot["pose"])
    to_goal = np.array(shot["goal"]) - pos
    r_hat = to_goal / max(np.hypot(*to_goal), 1e-9)
    t_hat = np.array([-r_hat[1], r_hat[0]])
    speed = float(np.hypot(*v))
    # The flight time the robot led with: the table x FLIGHT_TIME_SCALE.
    flight = lookup(s["SHOT_FLIGHT_TIME"], shot["distance"]) * s["FLIGHT_TIME_SCALE"] if math.isfinite(shot["distance"]) else math.nan
    shot.update(v=v, v_before=before, r_hat=r_hat, t_hat=t_hat, speed=speed, speed_before=float(np.hypot(*before)),
                v_rad=float(v @ r_hat), v_tan=float(v @ t_hat),
                a_par=float(a @ v / speed) if speed > 1e-6 else 0.0,
                omega=float(at(ref, "om", tr)) if ref is not None else math.nan, flight=flight)


def print_shots(shots, s):
    say()
    say("A5. SHOTS (from the shot counter: release taken as the count minus "
        f"{SHOT_COUNT_DELAY * 1000:.0f} ms)")
    if not shots:
        say("   no shots counted")
        return {}

    def med(key):
        vals = [x[key] for x in shots if x.get(key) is not None and math.isfinite(x[key])]
        return (float(np.median(vals)), float(np.max(vals))) if vals else (None, None)

    faults = [x for x in shots if x["wheel_fault"]]
    say(f"   {len(shots)} shots. Rail start to shot counted: median {fmt(med('rail_to_count')[0], ' s', 3)}, "
        f"slowest {fmt(med('rail_to_count')[1], ' s', 3)}; between shots in a burst: median {fmt(med('gap')[0], ' s', 3)}")
    errs = [x["rpm_error"] for x in shots]
    say(f"   wheel before each ball vs target: median {np.median(errs):+.0f} RPM, worst {max(errs, key=abs):+.0f}; "
        f"{len(faults)} outside RPM_TOLERANCE ({s['RPM_TOLERANCE']:.0f}): those misses are the wheel's, left out of part B")
    rad = [x["v_rad"] for x in shots if math.isfinite(x["v_rad"])]
    say(f"   when the ball left: speed median {fmt(med('speed')[0], ' in/s')}, top {fmt(med('speed')[1], ' in/s')}; "
        f"toward the goal {fmt(min(rad, default=None), '')} to {fmt(max(rad, default=None), ' in/s')}, across up to "
        f"{fmt(max((abs(x['v_tan']) for x in shots if math.isfinite(x['v_tan'])), default=None), ' in/s')}, turning up to "
        f"{fmt(math.degrees(max((abs(x['omega']) for x in shots if math.isfinite(x['omega'])), default=math.nan)), ' deg/s')}")
    say(f"   turret command minus estimate at the shot: median {fmt(med('turret_gap')[0], ' deg', 1)}, worst "
        f"{fmt(med('turret_gap')[1], ' deg', 1)} (an estimate: the turret has no sensor)")
    say(f"   aim moved in the loop before release: median {fmt(med('aim_moved')[0], ' deg', 2)}, worst {fmt(med('aim_moved')[1], ' deg', 1)}")
    return {"count": len(shots), "wheel_faults": len(faults), "rail_to_count": med("rail_to_count")[0],
            "gap": med("gap")[0], "rpm_error_median": float(np.median(errs))}


# ---------------------------------------------------------------- B. the marks

DELAYS = np.arange(0.0, 0.3001, 0.01)      # turret delays tried, seconds
SCALES = np.arange(0.5, 2.0001, 0.01)      # flight-time scales tried
BIASES = np.arange(-12.0, 12.01, 1.0)      # radial drill: a constant short/long (the RPM table), inches


def phi(z):
    """The normal distribution's cumulative probability (erf by Abramowitz and Stegun 7.1.26, error under 2e-7)."""
    x = np.abs(z) / math.sqrt(2)
    t = 1 / (1 + 0.3275911 * x)
    erf = 1 - ((((1.061405429 * t - 1.453152027) * t + 1.421413741) * t - 0.284496736) * t + 0.254829592) * t * np.exp(-x * x)
    return 0.5 * (1 + np.sign(z) * erf)


def volley_loglik(mu, code, starts, room):
    """How likely the marks are, if each shot's expected miss is mu (inches; + = ahead or long).
    mu: (settings, shots), shots grouped by volley, each volley starting at starts. A ball goes in when
    |mu + noise| < room. A volley is marked scored only if every ball went in, else by its most common
    miss; code is +1 (ahead/long), 0 (scored), -1 (behind/short). The noise's spread is unknown, so the
    best of SIGMAS is taken. Returns one log-likelihood per setting."""
    best = None
    for sigma in SIGMAS:
        hi = 1 - phi((room - mu) / sigma)
        lo = phi((-room - mu) / sigma)
        p_in = np.clip(1 - hi - lo, 1e-12, 1)
        all_in = np.exp(np.add.reduceat(np.log(p_in), starts, axis=-1))
        miss = np.maximum(np.add.reduceat(1 - p_in, starts, axis=-1), 1e-300)
        share_hi = np.add.reduceat(hi, starts, axis=-1) / miss
        share_lo = np.add.reduceat(lo, starts, axis=-1) / miss
        p = np.where(code == 0, all_in, (1 - all_in) * np.where(code > 0, share_hi, share_lo))
        ll = np.log(np.maximum(p, 1e-12)).sum(axis=-1)
        best = ll if best is None else np.maximum(best, ll)
    return best


def likely_range(grid, ll):
    """The best value (middle of the flat top) and the range the marks can't tell apart from it
    (log-likelihood within 1.92 of the best: about 95%)."""
    top = grid[ll >= ll.max() - 0.05]
    inside = grid[ll >= ll.max() - 1.92]
    return {"best": float(np.median(top)), "low": float(inside.min()), "high": float(inside.max()),
            "low_edge": bool(inside.min() <= grid[0]), "high_edge": bool(inside.max() >= grid[-1])}


def add_landing(shots, log, ref):
    """Where each ball would land, for every turret delay in DELAYS and a flight-time scale k:
    landing = where the robot was + distance along the turret + robot velocity x k x flight time.
    The turret has no sensor, so its real angle is taken as the command DELAYS seconds before release
    (a pure delay). The command already holds LEAD, PREDICT, the aim shift, TurnPredictor's lead and the
    trim, so they all count. Stores per shot: base (delay, xy) = the landing at k = 0 minus the cell,
    and per_k (xy) = velocity x flight time."""
    t = log["t_s"]
    cmd = np.degrees(np.unwrap(np.radians(np.nan_to_num(log["turret_cmd_deg"]))))
    for x in shots:
        tr = x["t"]
        heading = float(at(ref, "h", tr)) if ref is not None else math.nan
        turret = np.radians(np.interp(tr - DELAYS, t, cmd))
        direction = heading + turret
        pos, cell = np.array(x["pose"]), np.array(x["goal"])
        x["base"] = pos + x["distance"] * np.column_stack([np.cos(direction), np.sin(direction)]) - cell
        x["per_k"] = x["v"] * x["flight"]
        x["usable"] = bool(np.all(np.isfinite(x["base"])) and np.all(np.isfinite(x["per_k"])))


def build_volleys(log, shots, s):
    """One volley per mark: the shots counted since the previous mark (6 scraps them), and the drill
    guessed from the motion."""
    t, marks = log["t_s"], log["mark"]
    volleys, scrapped, empty, previous = [], 0, 0, -1
    for m in np.flatnonzero(marks != 0):
        mine = [x for x in shots if previous < x["row"] <= m]
        previous = m
        if marks[m] == 6:
            scrapped += 1
            continue
        if not mine or not all(x["usable"] and math.isfinite(x["speed"]) for x in mine):
            empty += 1
            continue
        speed = np.mean([x["speed"] for x in mine])
        omega = np.mean([x["omega"] for x in mine])
        v_tan, v_rad = np.mean([x["v_tan"] for x in mine]), np.mean([x["v_rad"] for x in mine])
        a_par = np.mean([x["a_par"] for x in mine])
        before = np.mean([x["speed_before"] for x in mine])
        if before > speed + 10 and a_par < -BRAKE_ACCEL:
            drill = "braking"
        elif speed < STAND_SPEED and abs(omega) < SPIN_RATE:
            drill = "standing"
        elif speed < 12 and abs(omega) >= SPIN_RATE:
            drill = "spinning"
        elif abs(v_tan) >= abs(v_rad):
            drill = "across"
        else:
            drill = "radial"
        # "Ahead": along the travel across the line of fire, or the way the robot turns.
        if drill == "spinning":
            sign = 1.0 if omega > 0 else -1.0
        elif drill == "braking":
            sign = 1.0 if np.mean([x["v_before"] @ x["t_hat"] for x in mine]) > 0 else -1.0
        else:
            sign = 1.0 if v_tan > 0 else -1.0
        volleys.append({"t": float(t[m]), "mark": int(marks[m]), "drill": drill, "shots": mine, "sign": sign,
                        "wheel_fault": any(x["wheel_fault"] for x in mine), "v_tan": float(abs(v_tan)),
                        "v_rad": float(v_rad), "omega": float(omega), "a_par": float(a_par),
                        "distance": float(np.mean([x["distance"] for x in mine])),
                        "flight": float(np.mean([x["flight"] for x in mine]))})
    return volleys, scrapped, empty


def tangential_code(mark):
    return {1: 0, 2: 1, 3: -1}.get(mark)


def radial_code(mark):
    return {1: 0, 5: 1, 4: -1}.get(mark)


def miss_terms(volleys, radial):
    """The expected miss of every shot as base (delay, shot) + k * per_k (shot), along the direction its
    mark is about: across the line of fire (signed so + = ahead) or along it (+ = long). Also the
    volleys' codes and where each volley's shots start."""
    base, per_k, code, starts = [], [], [], []
    for v in volleys:
        starts.append(len(per_k))
        code.append(radial_code(v["mark"]) if radial else tangential_code(v["mark"]))
        for x in v["shots"]:
            u = x["r_hat"] if radial else x["t_hat"] * v["sign"]
            base.append(x["base"] @ u)
            per_k.append(x["per_k"] @ u)
    return np.array(base).T, np.array(per_k), np.array(code), np.array(starts)


def drill_loglik(volleys, radial, delay_index):
    """Log-likelihood over (scale, delay) for one drill's volleys. The radial drill also has an unknown
    constant short/long (the RPM table), profiled out. A late turret still points down the same line, so
    the radial drill is worked out at one delay (delay_index) and copied to the others: 31 times faster."""
    if not volleys:
        return np.zeros((len(SCALES), len(DELAYS)))
    base, per_k, code, starts = miss_terms(volleys, radial)
    if not radial:
        mu = SCALES[:, None, None] * per_k[None, None, :] + base[None, :, :]        # (scale, delay, shot)
        return volley_loglik(mu.reshape(-1, mu.shape[-1]), code, starts, LATERAL_ROOM).reshape(len(SCALES), len(DELAYS))
    mu = SCALES[:, None, None] * per_k[None, None, :] + base[delay_index][None, None, :] + BIASES[None, :, None]
    ll = volley_loglik(mu.reshape(-1, mu.shape[-1]), code, starts, DEPTH_ROOM).reshape(len(SCALES), len(BIASES))
    return np.repeat(ll.max(axis=1)[:, None], len(DELAYS), axis=1)


def print_volleys(volleys):
    say("    time  drill     mark    shots  across  radial   turn   accel  dist  flight  note")
    for v in volleys:
        say(f"   {v['t']:6.1f}  {v['drill']:<9} {MARK_NAMES[v['mark']]:<7} {len(v['shots']):4d}  {v['v_tan']:6.0f}  {v['v_rad']:+6.0f}"
            f"  {math.degrees(v['omega']):+5.0f}  {v['a_par']:+6.0f}  {v['distance']:4.0f}  {v['flight']:5.2f}"
            f"  {'wheel off speed: left out' if v['wheel_fault'] else ''}")
    say("   (across: |speed across the line of fire| in/s; radial: + toward the goal; turn deg/s; accel along the travel)")


def marks_section(log, shots, s, lag):
    """Part B. Returns (dict of results, list of recommendations)."""
    say()
    say("B. WHAT THE MARKS SAY (each mark covers the shots since the one before)")
    say("   A volley counts as scored only if every ball went in; otherwise mark its most common miss.")
    recs = []
    volleys, scrapped, empty = build_volleys(log, shots, s)
    out = {"volleys": len(volleys), "scrapped": scrapped, "no_shot": empty}
    if not volleys:
        say("   no marks" + (f" ({scrapped} scrapped, {empty} with no shot counted)" if scrapped or empty else "")
            + ": part B needs Move Shot Tune with driver 2 marking each volley.")
        return out, recs
    say(f"   {len(volleys)} volleys ({scrapped} scrapped, {empty} marks with no shot counted)")
    print_volleys(volleys)
    use = [v for v in volleys if not v["wheel_fault"]]
    by = {d: [v for v in use if v["drill"] == d] for d in ("standing", "across", "radial", "braking", "spinning")}
    out["by_drill"] = {d: len(v) for d, v in by.items()}

    # Standing: the static table and aim must work first.
    stand = by["standing"]
    misses = [v for v in stand if v["mark"] != 1]
    say()
    say(f"   standing: {len(stand)} volleys, {len(misses)} missed"
        + (" (" + ", ".join(f"{MARK_NAMES[k]} {n}" for k, n in Counter(v['mark'] for v in misses).items()) + ")" if misses else ""))
    out["standing_bad"] = len(stand) >= MIN_DIRECTION and len(misses) * 3 >= len(stand)
    if out["standing_bad"]:
        say("   !! standing shots miss: SHOT_RPM, AIM_SHIFT_IN or the turret's zero is off. Fix that first (Shooter Test):"
            " the moving conclusions below are weak until then.")

    say()
    say("   How the marks are read: each ball lands where the robot was + the aimed distance along the turret")
    say("   (its logged command, DELAY seconds before release: no turret sensor) + the robot's velocity x the real")
    say("   flight time (the table's x SCALE). Driving straight across can't tell a late turret from a long flight:")
    say("   both put the ball ahead in proportion to the speed across. The spin drill sees the turret alone (no")
    say("   travel); the radial drill sees the flight time alone (a late turret still points down the same line).")
    spin = [v for v in by["spinning"] if tangential_code(v["mark"]) is not None]
    across = [v for v in by["across"] if tangential_code(v["mark"]) is not None]
    radial = [v for v in by["radial"] if radial_code(v["mark"]) is not None]
    say(f"   usable volleys: spinning {len(spin)}, across {len(across)}, radial {len(radial)} (left out, wrong kind of"
        f" mark: {len(by['spinning']) - len(spin) + len(by['across']) - len(across)} short/long while sideways, "
        f"{len(by['radial']) - len(radial)} ahead/behind while radial)")
    # The turret delay the robot is set up for: what PREDICT or TurnPredictor leads by.
    which = "TURRET_LATENCY_SEC" if s["PREDICT"] else ("LEAD_SEC" if s["TP_ENABLED"] else None)
    delay_set = s["TURRET_LATENCY_SEC"] if s["PREDICT"] else (s["TP_LEAD_SEC"] if s["TP_ENABLED"] else 0.0)
    fixed = int(np.argmin(np.abs(DELAYS - delay_set)))
    parts = {"spinning": drill_loglik(spin, False, fixed), "across": drill_loglik(across, False, fixed),
             "radial": drill_loglik(radial, True, fixed)}
    joint = parts["spinning"] + parts["across"] + parts["radial"]

    # Turret delay: needs the spin drill.
    say()
    if len(spin) >= MIN_DIRECTION:
        fit = likely_range(DELAYS, joint.max(axis=0))
        alone = likely_range(DELAYS, parts["spinning"].max(axis=0))
        out["turret"] = fit
        say(f"   turret delay (command to real angle): best {fit['best'] * 1000:.0f} ms, likely {fit['low'] * 1000:.0f} to "
            f"{fit['high'] * 1000:.0f} ms{' (the edge of the search)' if fit['high_edge'] else ''}; spin drill alone "
            f"{alone['low'] * 1000:.0f} to {alone['high'] * 1000:.0f} ms. Set for: {delay_set * 1000:.0f} ms"
            + (f" ({which})" if which else " (nothing leads the turret)"))
        if len(spin) >= MIN_VOLLEYS:
            fixed = int(np.argmin(np.abs(DELAYS - fit["best"])))
            if fit["low"] > delay_set or fit["high"] < delay_set:
                if which:
                    recs.append({"cls": "ShotSolver" if which == "TURRET_LATENCY_SEC" else "TurnPredictor", "name": which,
                                 "old": delay_set, "new": round(fit["best"], 3),
                                 "why": f"turret delay {fit['low'] * 1000:.0f} to {fit['high'] * 1000:.0f} ms",
                                 "confidence": f"inferred from {len(spin)} spin marks"})
                else:
                    say("      nothing leads the turret: turn on PREDICT or TurnPredictor")
            else:
                say(f"      no change: {delay_set * 1000:.0f} ms is inside the likely range")
        else:
            behind = sum(1 for v in spin if v["mark"] == 3)
            ahead = sum(1 for v in spin if v["mark"] == 2)
            say(f"      fewer than {MIN_VOLLEYS} spin volleys: direction only (ahead {ahead}, behind {behind})"
                + (f". Try {which} + 0.01 to 0.02 s" if which and fit["best"] > delay_set and ahead > behind else "")
                + (f". Try {which} - 0.01 to 0.02 s" if which and fit["best"] < delay_set and behind > ahead else ""))
    else:
        say(f"   turret delay: {len(spin)} spin volleys (need {MIN_DIRECTION}); taken as the setting, {delay_set * 1000:.0f} ms")

    # Flight-time scale, at the turret delay found (or the setting).
    n = len(across) + len(radial)
    say()
    if n >= MIN_DIRECTION:
        at_delay = joint[:, fixed] if len(spin) < MIN_VOLLEYS else joint.max(axis=1)
        fit = likely_range(SCALES, at_delay)
        out["scale"] = fit
        for name in ("across", "radial"):
            if (across if name == "across" else radial):
                part = likely_range(SCALES, parts[name][:, fixed])
                say(f"   {name} alone: real flight time = table x {part['best']:.2f} (likely {part['low']:.2f} to {part['high']:.2f})")
        say(f"   flight time, all drills: table x {fit['best']:.2f}, likely {fit['low']:.2f} to {fit['high']:.2f}"
            + (" (the edge of the search)" if fit["low_edge"] or fit["high_edge"] else ""))
        fit["recommend"] = n >= MIN_VOLLEYS and (fit["low"] > 1 or fit["high"] < 1)
        # The scale is against the flight times the robot led with: the table x FLIGHT_TIME_SCALE.
        scale_now = s["FLIGHT_TIME_SCALE"]
        if scale_now != 1:
            say(f"      (this run led with the table x FLIGHT_TIME_SCALE {scale_now:g}; the scale above is on top of that)")
        if n >= MIN_VOLLEYS:
            if fit["recommend"]:
                one = round(scale_now * fit["best"], 2)
                recs.append({"cls": "ShotTables", "name": "SHOT_FLIGHT_TIME", "old": s["SHOT_FLIGHT_TIME"],
                             "new": [(d, round(v * scale_now * fit["best"], 2)) for d, v in s["SHOT_FLIGHT_TIME"]],
                             "why": f"every row x {scale_now * fit['best']:.2f} (likely {scale_now * fit['low']:.2f} to "
                                    f"{scale_now * fit['high']:.2f}): balls land "
                                    + ("ahead / long" if fit["best"] > 1 else "behind / short") + " at speed"
                                    + ("; with FLIGHT_TIME_SCALE back to 1" if scale_now != 1 else ""),
                             "confidence": f"inferred from {n} marks",
                             "alternative": {"cls": "ShotSolver", "name": "FLIGHT_TIME_SCALE", "old": scale_now, "new": one}})
                say(f"      recommended: every SHOT_FLIGHT_TIME row x {scale_now * fit['best']:.2f}"
                    + (" and FLIGHT_TIME_SCALE back to 1" if scale_now != 1 else "")
                    + f". Or the one-number fix instead (not both): ShotSolver.FLIGHT_TIME_SCALE = {one} (was {scale_now:g})")
            else:
                say("      no change: x 1.00 is inside the likely range")
        else:
            direction = "raise" if fit["best"] > 1 else "lower"
            say(f"      fewer than {MIN_VOLLEYS} volleys: direction only. Try: {direction} every SHOT_FLIGHT_TIME row by 5 to 10%,"
                f" or, one number for all of them, {direction} ShotSolver.FLIGHT_TIME_SCALE ({scale_now:g}) by 0.05 to 0.1")
    elif n:
        say(f"   flight time: {n} across/radial volleys, fewer than {MIN_DIRECTION}: nothing to say")

    # Braking: is the miss the velocity estimate's (see A3)?
    brake = [v for v in by["braking"] if tangential_code(v["mark"]) is not None]
    say()
    say(f"   braking: {len(brake)} usable volleys")
    if brake:
        ahead = sum(1 for v in brake if v["mark"] == 2)
        behind = sum(1 for v in brake if v["mark"] == 3)
        base, per_k, _, _ = miss_terms(brake, False)
        k = out.get("scale", {}).get("best", 1.0)
        expected = float(np.mean(base[fixed] + k * per_k))
        say(f"      ahead {ahead}, behind {behind}, scored {len(brake) - ahead - behind}; from the log's own aim and the "
            f"real motion they should land {expected:+.1f} in. along the travel on average (- = behind)")
        measured = f" (A2 measured {lag['xy']['lag']:.3f} s)" if lag.get("xy") else ""
        if len(brake) >= MIN_DIRECTION and behind > 2 * ahead:
            say(f"      behind while braking: the lead still uses the old speed. Raise VELOCITY_LATENCY_SEC "
                f"({s['VELOCITY_LATENCY_SEC']}){measured} by 0.01 to 0.02 s, or MAX_ACCEL if the brake is harder than it"
                + (" (the log agrees: see A3 for settings that predict the brake better)" if expected < 0 else ""))
        elif len(brake) >= MIN_DIRECTION and ahead > 2 * behind:
            say(f"      ahead while braking: the lead is cut too soon. Lower VELOCITY_LATENCY_SEC ({s['VELOCITY_LATENCY_SEC']})"
                f"{measured} by 0.01 to 0.02 s")
        else:
            say("      no clear direction")
    out["volley_list"] = [{k: v[k] for k in ("t", "mark", "drill", "wheel_fault", "v_tan", "v_rad", "omega",
                                              "a_par", "distance", "flight")} for v in volleys]
    return out, recs


# ---------------------------------------------------------------- recommendations

def log_recommendations(s, lag, pred, turn, drive=None):
    """What part A can recommend from the log alone."""
    recs = []
    drive = drive or {}
    if pred.get("recommend") and pred.get("port", {}).get("ok"):
        for name, new in pred["best"].items():
            old = pred["logged"][name]
            if (new != old) if isinstance(new, (bool, np.bool_)) else abs(new - old) > 1e-9:
                recs.append({"cls": "ShotSolver", "name": name, "old": old,
                             "new": bool(new) if isinstance(new, (bool, np.bool_)) else round(float(new), 3),
                             "why": f"A3 replay: {pred['gain'] * 100:.0f}% less miss on the check blocks",
                             "confidence": "measured from the log"})
    elif lag.get("xy") and lag["xy"]["r2"] is not None and lag["xy"]["r2"] >= 0.9 \
            and abs(lag["xy"]["lag"] - s["VELOCITY_LATENCY_SEC"]) > 0.01 and not lag["xy"]["at_edge"]:
        recs.append({"cls": "ShotSolver", "name": "VELOCITY_LATENCY_SEC", "old": s["VELOCITY_LATENCY_SEC"],
                     "new": round(lag["xy"]["lag"], 3), "why": "A2: Pedro's velocity measured that late against the pose",
                     "confidence": "measured from the log"})
    if turn.get("recommend"):
        recs.append({"cls": "TurnPredictor", "name": "MAX_TURN_RATE_DEG_PER_SEC", "old": s["TP_MAX_TURN_RATE_DEG_PER_SEC"],
                     "new": round(turn["max_rate"]), "why": f"A4 fit, explains {turn['r2'] * 100:.0f}%",
                     "confidence": "measured from the log"})
        recs.append({"cls": "TurnPredictor", "name": "TURN_TIME_CONSTANT_SEC", "old": s["TP_TURN_TIME_CONSTANT_SEC"],
                     "new": round(turn["tau"], 3), "why": "A4 fit", "confidence": "measured from the log"})
    if drive.get("recommend"):
        why = f"A6 fit, explains {drive['r2'] * 100:.0f}% (the settings {drive['r2_logged'] * 100:.0f}%)"
        if drive["fitted_forward"]:
            recs.append({"cls": "DrivePredictor", "name": "MAX_FORWARD_SPEED", "old": s["DP_MAX_FORWARD_SPEED"],
                         "new": round(drive["max_forward"], 1), "why": why, "confidence": "measured from the log"})
        if drive["fitted_strafe"]:
            recs.append({"cls": "DrivePredictor", "name": "MAX_STRAFE_SPEED", "old": s["DP_MAX_STRAFE_SPEED"],
                         "new": round(drive["max_strafe"], 1), "why": why, "confidence": "measured from the log"})
        recs.append({"cls": "DrivePredictor", "name": "TIME_CONSTANT_SEC", "old": s["DP_TIME_CONSTANT_SEC"],
                     "new": round(drive["tau"], 3), "why": "A6 fit", "confidence": "measured from the log"})
    return recs


def java_value(v):
    if isinstance(v, (bool, np.bool_)):
        return "true" if v else "false"
    return repr(float(v))


def print_paste(recs, s):
    say()
    say("PASTE INTO THE JAVA (each line: new value, was, why, how sure)")
    if not recs:
        say("   nothing to change")
    for cls in ("ShotSolver", "TurnPredictor", "DrivePredictor", "ShotTables"):
        mine = [r for r in recs if r["cls"] == cls]
        if not mine:
            continue
        say(f"   // {cls}.java")
        for r in mine:
            if r["name"] == "SHOT_FLIGHT_TIME":
                say(f"   // {r['why']}; {r['confidence']}")
                say("   public static double[][] SHOT_FLIGHT_TIME = {")
                for (d, new), (_, old) in zip(r["new"], r["old"]):
                    say(f"           {{{d}, {new:.2f}}},   // was {old}")
                say("   };")
                alt = r.get("alternative")
                if alt:
                    say(f"   // or instead, one number for every row (not both): ShotSolver.FLIGHT_TIME_SCALE = "
                        f"{alt['new']};   // was {alt['old']}")
            else:
                kind = "boolean" if isinstance(r["new"], bool) else "double"
                say(f"   public static {kind} {r['name']} = {java_value(r['new'])};   // was {java_value(r['old'])}: "
                    f"{r['why']}; {r['confidence']}")
    changed = {r["name"] for r in recs}
    same = [n for n in ("VELOCITY_LATENCY_SEC", "ACCEL_FILTER", "MAX_ACCEL", "MAX_ANGULAR_ACCEL", "TURRET_LATENCY_SEC",
                        "SHOT_FLIGHT_TIME", "MAX_TURN_RATE_DEG_PER_SEC", "TURN_TIME_CONSTANT_SEC", "LEAD_SEC",
                        "MAX_FORWARD_SPEED", "MAX_STRAFE_SPEED", "TIME_CONSTANT_SEC")
            if n not in changed]
    say("   unchanged (not enough data, or the data fits them): " + ", ".join(same))


def print_limits():
    say()
    say("C. LIMITS")
    say("   - No ball sensor: a shot's release is the RPM dip the counter saw, minus a guessed "
        f"{SHOT_COUNT_DELAY * 1000:.0f} ms; two balls in one dip count as one.")
    say("   - Marks are categories, not inches, and one mark covers a whole volley: part B gives ranges, and needs "
        f"{MIN_VOLLEYS} volleys per drill before it gives a number. How far long or short still scores "
        f"({DEPTH_ROOM} in.) is a guess; sideways it is the opening's half width minus the ball's radius ({LATERAL_ROOM} in.).")
    say("   - The turret angle is an estimate (no sensor): its real delay comes only from the spin drill's marks.")
    say("   - The 'true' motion is the Pinpoint's pose: odometry drift and wheel slip are in it, and if the pose is "
        "late the velocity lag can't be seen (A2).")
    say("   - Settings are recorded once, when the log starts: a Panels change mid-run breaks the port check.")
    say("   - A3's search tunes MotionPredictor (auto, and TeleOp with DrivePredictor.ENABLED off). TeleOp's rows are")
    say("     predicted from the sticks: A6 fits that model. A robot pinned on a wall with the stick held, or")
    say("     shoved, reads as a slower robot in A6.")


# ---------------------------------------------------------------- plot

def plot(log, ref, shots, path):
    """Saves a PNG next to the log: Pedro's speed vs the pose's own, and the shots by speed across."""
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        say("   (no matplotlib: --plot skipped)")
        return
    fig, ax = plt.subplots(2, 1, figsize=(12, 7))
    if ref is not None:
        ax[0].plot(ref["t"], np.hypot(ref["vx"], ref["vy"]), lw=0.8, label="speed from the pose (no lag)")
        ax[0].plot(ref["t"], np.hypot(ref["pvx"], ref["pvy"]), lw=0.8, label="Pedro's speed")
    for x in shots:
        ax[0].axvline(x["t"], color="k", lw=0.3)
    ax[0].set_xlabel("seconds")
    ax[0].set_ylabel("in/s")
    ax[0].legend(loc="upper right", fontsize=8)
    colors = {1: "green", 2: "red", 3: "blue", 4: "orange", 5: "purple"}
    marks = log["mark"]
    mark_rows = np.flatnonzero(marks != 0)
    for x in shots:
        later = mark_rows[mark_rows >= x["row"]]
        mark = int(marks[later[0]]) if len(later) else 0
        ax[1].scatter(x["v_tan"], x["v_rad"], color=colors.get(mark, "gray"), s=12)
    ax[1].set_xlabel("speed across the line of fire, in/s (+ counter-clockwise)")
    ax[1].set_ylabel("speed toward the goal, in/s")
    ax[1].set_title("shots: green scored, red ahead, blue behind, orange short, purple long, gray unmarked", fontsize=9)
    fig.tight_layout()
    out = Path(path).with_suffix(".png")
    fig.savefig(out, dpi=110)
    plt.close(fig)
    say(f"   plot: {out}")


# ---------------------------------------------------------------- whole run

def analyze(path, args):
    """Parts A, B and C on one log. Returns a dict of the results."""
    log = read_log(path)
    s, missing = settings_from_meta(log["meta"])
    say("=" * 78)
    say(f"{path}  (tag {log['meta'].get('tag', '?')})")
    say("=" * 78)
    say("A. WHAT THE LOG PROVES (no marks needed)")
    result = {"path": str(path), "settings": {k: v for k, v in s.items()}, "sanity": sanity(log, s, missing)}
    ref = reference_motion(log)
    lag = velocity_lag(log, ref, s)
    result["lag"] = lag
    pred, port = search_prediction(log, ref, s)
    result["prediction"] = {k: v for k, v in pred.items() if k != "first_column"}
    result["port_ok"] = pred["port"]["ok"]
    turn = fit_turn_model(log, ref, s)
    result["turn"] = turn
    shots = find_shots(log, ref, s)
    add_landing(shots, log, ref)
    result["shots"] = print_shots(shots, s)
    drive = fit_drive_model(log, ref, s)
    result["drive"] = drive
    marks, mark_recs = marks_section(log, shots, s, lag)
    result["marks"] = marks
    recs = log_recommendations(s, lag, pred, turn, drive) + mark_recs
    result["recommendations"] = recs
    print_paste(recs, s)
    print_limits()
    if args.plot:
        plot(log, ref, shots, path)
    result["_check"] = {"first_column": pred.get("first_column", {}), "predicted": port["predicted"]}
    return result


# ---------------------------------------------------------------- adb

def pull_logs():
    """Copies the robot's logs into .claude/moveshotlogs/ and returns the newest. Exits if no robot."""
    adb = find_adb()
    if adb is None:
        print("adb not found. Install Android platform-tools, or set ANDROID_HOME.")
        sys.exit(2)
    out = subprocess.run([adb, "devices"], capture_output=True, text=True, timeout=20).stdout
    devices = [line.split()[0] for line in out.splitlines()[1:] if line.strip().endswith("\tdevice")]
    if not devices:
        print("No robot connected to adb. Either:")
        print("  - plug a USB-C cable into the Control Hub, or")
        print("  - join the robot's Wi-Fi and run:  adb connect 192.168.43.1:5555")
        if "unauthorized" in out:
            print("  (a device says 'unauthorized': accept the USB debugging prompt)")
        sys.exit(2)
    LOCAL_LOG_DIR.mkdir(parents=True, exist_ok=True)
    pulled = subprocess.run([adb, "-s", devices[0], "pull", ROBOT_LOG_DIR, str(LOCAL_LOG_DIR.parent)],
                            capture_output=True, text=True, timeout=300)
    print(pulled.stdout.strip() or pulled.stderr.strip())
    logs = sorted(LOCAL_LOG_DIR.rglob("moveshot-*.csv"), key=lambda p: p.name)
    if not logs:
        print(f"No logs in {ROBOT_LOG_DIR} on the robot. Run Move Shot Tune (or an OpMode with Robot.LOG_MOVE_SHOTS on) first.")
        sys.exit(2)
    return logs[-1]


# ---------------------------------------------------------------- self-test

LOG_DECIMALS = {"t_s": 4, "x": 2, "y": 2, "heading": 4, "vx": 2, "vy": 2, "omega": 4, "turn_power": 3, "goal_x": 2,
                "goal_y": 2, "turret_cmd_deg": 2, "turret_est_deg": 2, "distance": 2, "target_distance": 2,
                "launch_vx": 2, "launch_vy": 2, "rpm_target": 1, "rpm": 1, "forward_power": 3, "strafe_power": 3,
                "motion_miss": 2}


class DrillSim:
    """A made-up robot doing Move Shot Tune's drills, logged the way MoveShotLog writes. truth holds what
    the analysis must find: Pedro's velocity delay (a pure delay plus smoothing), the turret's delay, the
    turn model, k, the real flight time over the table's, and the drive model (max_forward, max_strafe,
    drive_tau) for the loops driven by stick powers (step's powers), where the solver predicts from
    DrivePredictor like TeleOp."""

    def __init__(self, s, truth, seed):
        self.s, self.truth, self.rng = s, truth, random.Random(seed)
        self.solver = ShotSolver(s)
        self.goal = (58.0, 87.25)                       # the red far cell
        self.t, self.x, self.y, self.h = 0.0, 20.0, 130.0, 0.0
        self.vx = self.vy = self.om = 0.0
        self.hist = ([0.0], [0.0], [0.0], [0.0])        # t, vx, vy, omega every 1 ms
        self.pedro = [0.0, 0.0, 0.0]
        self.turret_t, self.turret_u = [], []           # turret commands, unwrapped
        self.est = math.nan
        self.sol = None
        self.rows, self.balls, self.counts, self.dips = [], [], [], []
        self.feeding_until, self.rpm_offset, self.turn = -1.0, 0.0, 0.0
        self.volley, self.mark, self.travel, self.spin = [], 0, None, False
        self.sticks = None if s.get("legacy") else DrivePredictor(s)    # updated every loop, like Robot.update()
        self.last_row_t = None

    def delayed(self, k, when):
        i = max(bisect.bisect_right(self.hist[0], when) - 1, 0)
        return self.hist[k][i]

    def turret_at(self, when):
        if not self.turret_t:
            return 0.0
        return float(np.interp(when, self.turret_t[-400:], self.turret_u[-400:]))

    def step(self, cmd=(0.0, 0.0), turn=0.0, accel=150.0, powers=None):
        """One robot loop: the true motion in 1 ms steps, then what the robot measures, solves and logs.
        cmd is a field velocity reached at accel (a path, or Remote Tune's drive). powers = (forward, strafe)
        drives by the sticks instead: the true velocity closes first-order (drive_tau) on the powers, after
        Pedro's wheel scaling, x max_forward / max_strafe in the robot frame, and the turn is scaled too."""
        tr, rng = self.truth, self.rng
        dt = rng.uniform(0.0055, 0.008) + (0.02 if rng.random() < 0.005 else 0.0)
        n = max(1, round(dt / 0.001))
        h = dt / n
        scale = wheel_scale(powers[0], powers[1], turn) if powers is not None else 1.0
        target_om = math.radians(turn * scale * tr["max_turn_deg"])
        for _ in range(n):
            if powers is not None:
                f = powers[0] * scale * tr.get("max_forward", 80.0)
                left = powers[1] * scale * tr.get("max_strafe", 65.0)
                c, si = math.cos(self.h), math.sin(self.h)
                share = 1 - math.exp(-h / tr.get("drive_tau", 0.2))
                dvx, dvy = (f * c - left * si - self.vx) * share, (f * si + left * c - self.vy) * share
            else:
                dvx, dvy = cmd[0] - self.vx, cmd[1] - self.vy
                size, room = math.hypot(dvx, dvy), accel * h
                if size > room:
                    dvx, dvy = dvx * room / size, dvy * room / size
            self.vx += dvx
            self.vy += dvy
            self.om += (target_om - self.om) * (1 - math.exp(-h / tr["turn_tau"]))
            self.x += self.vx * h
            self.y += self.vy * h
            self.h += self.om * h
            self.t += h
            for lst, v in zip(self.hist, (self.t, self.vx, self.vy, self.om)):
                lst.append(v)
        self.turn = turn
        # Pedro: the true velocity tr["vel_delay"] ago, smoothed, with noise. The pose is nearly exact.
        late = [self.delayed(k, self.t - tr["vel_delay"]) for k in (1, 2, 3)]
        a = 1 - math.exp(-dt / tr["vel_tau"])
        self.pedro = [p + a * (d - p) for p, d in zip(self.pedro, late)]
        pv = (self.pedro[0] + rng.gauss(0, 0.3), self.pedro[1] + rng.gauss(0, 0.3), self.pedro[2] + rng.gauss(0, 0.005))
        pose = (self.x + rng.gauss(0, 0.01), self.y + rng.gauss(0, 0.01), self.h + rng.gauss(0, 0.0003))
        # Robot.update(): DrivePredictor sees this loop's powers (zero without sticks) before the shot is solved.
        stick = (powers[0], powers[1], turn) if powers is not None else (0.0, 0.0, 0.0)
        if self.sticks is not None:
            self.sticks.update(*stick, pose[2], self.t - self.last_row_t if self.last_row_t is not None else 0.0)
        self.last_row_t = self.t
        # The solver's clock is read a moment apart from the log's, like on the robot.
        self.sol = self.solver.solve(*pose, *pv, *self.goal, self.t + rng.uniform(-3e-4, 3e-4),
                                     self.sticks if powers is not None else None)
        for ball in self.balls:
            if ball["sol"] is None and self.t >= ball["solve"]:
                ball["sol"], ball["release"] = self.sol, self.t + tr["release"]
            elif ball["sol"] is not None and not ball["done"] and self.t >= ball["release"]:
                self.volley.append(self.land(ball["sol"]))
                self.counts.append(self.t + SHOT_COUNT_DELAY)
                self.dips.append(self.t)
                ball["done"] = True
        self.balls = [b for b in self.balls if not b["done"]]
        # Turret: the estimate moves toward last loop's command (readSensors), then the new command goes out.
        u = self.sol["turret_deg"]
        if self.turret_u:
            u = self.turret_u[-1] + wrap_deg(u - self.turret_u[-1])
            self.est = estimate_toward(self.est, self.turret_u[-1], min(dt, 0.1), self.s["TURRET_DEG_PER_SEC"])
        else:
            self.est = u
        self.turret_t.append(self.t)
        self.turret_u.append(u)
        self.dips = [d for d in self.dips if self.t - d < 0.5]
        rpm = self.sol["rpm"] + self.rpm_offset + rng.gauss(0, 15) - sum(250 * math.exp(-(self.t - d) / 0.04) for d in self.dips)
        row = {"t_s": self.t, "x": pose[0], "y": pose[1], "heading": pose[2], "vx": pv[0], "vy": pv[1], "omega": pv[2],
               "turn_power": turn, "goal_x": self.goal[0], "goal_y": self.goal[1], "aim_valid": 1,
               "turret_cmd_deg": wrap_deg(u), "turret_est_deg": wrap_deg(self.est), "distance": self.sol["distance"],
               "target_distance": self.sol["target_distance"], "launch_vx": self.sol["launch_vx"],
               "launch_vy": self.sol["launch_vy"], "rpm_target": self.sol["rpm"], "rpm": rpm,
               "feeding": int(self.t <= self.feeding_until), "shots": sum(1 for c in self.counts if c <= self.t),
               "mark": self.mark, "forward_power": powers[0] if powers is not None else math.nan,
               "strafe_power": powers[1] if powers is not None else math.nan,
               "motion_miss": self.sol["motion_miss"], "fire_held": 0 if self.sol["steady"] else 1}
        self.rows.append(row)
        self.mark = 0

    def land(self, sol):
        """Where a ball lands: it leaves along the turret's real angle (the command turret_delay ago),
        flies the aimed distance in the TRUE flight time, keeping the robot's velocity. Returns its mark."""
        tr, rng = self.truth, self.rng
        direction = self.h + math.radians(self.turret_at(self.t - tr["turret_delay"]))
        d = sol["distance"]
        flight = tr["k"] * lookup(self.s["SHOT_FLIGHT_TIME"], d)
        ex = self.x + d * math.cos(direction) + self.vx * flight + rng.gauss(0, tr["ball_noise"]) - self.goal[0]
        ey = self.y + d * math.sin(direction) + self.vy * flight + rng.gauss(0, tr["ball_noise"]) - self.goal[1]
        rx, ry = self.goal[0] - self.x, self.goal[1] - self.y
        length = math.hypot(rx, ry)
        rx, ry = rx / length, ry / length
        along, across = ex * rx + ey * ry, ex * -ry + ey * rx
        ahead = 1.0
        if self.spin:
            ahead = 1.0 if self.om > 0 else -1.0
        elif self.travel:
            ahead = 1.0 if -ry * self.travel[0] + rx * self.travel[1] > 0 else -1.0
        if abs(across) < LATERAL_ROOM and abs(along) < DEPTH_ROOM:
            return 1
        if abs(across) / LATERAL_ROOM >= abs(along) / DEPTH_ROOM:
            return 2 if across * ahead > 0 else 3
        return 5 if along > 0 else 4

    def fire(self, balls, spacing):
        for j in range(balls):
            self.balls.append({"solve": self.t + j * spacing, "sol": None, "release": None, "done": False})
        self.feeding_until = self.t + (balls - 1) * spacing + self.truth["release"] + 0.05

    def hold(self, seconds, accel=150.0):
        end = self.t + seconds
        while self.t < end:
            self.step((0.0, 0.0), 0.0, accel)

    def teleport(self, x, y):
        """Moves the robot while stopped, with a 1 s break in the log (as if logging paused)."""
        self.t += 1.0
        self.x, self.y, self.h = x, y, 0.0
        self.vx = self.vy = self.om = 0.0
        self.pedro = [0.0, 0.0, 0.0]
        for lst, v in zip(self.hist, (self.t, 0.0, 0.0, 0.0)):
            lst.append(v)

    def finish_volley(self):
        """Driver 2's mark: scored if every ball scored, else the most common miss."""
        while self.balls:
            self.step()
        self.hold(0.6)
        misses = [c for c in self.volley if c != 1]
        self.mark = Counter(misses).most_common(1)[0][0] if misses else 1
        self.volley, self.travel, self.spin, self.rpm_offset = [], None, False, 0.0
        self.hold(0.2)


def run_drills(sim, plan=None):
    """Move Shot Tune's drills in a shuffled order: across, radial, braking, spinning, standing, and 30 s driven
    by the sticks (TeleOp). plan: these drills instead, in this order."""
    rng = sim.rng
    gx, gy = sim.goal
    if plan is not None:
        run_plan(sim, plan)
        return
    plan = [("across", v, d) for v in (20, 28, 36, 44, 52, 60, 68, 75) for d in (1, -1)]
    plan += [("across", v, d) for v, d in ((40, 1), (56, -1), (64, 1), (72, -1), (32, 1), (48, -1), (66, 1), (58, -1))]
    plan += [("radial", v, d) for v in (30, 38, 46, 55) for d in (1, -1)] + [("radial", v, d) for v, d in ((34, 1), (50, -1), (42, 1), (52, -1))]
    plan += [("braking", v, d) for v, d in ((45, 1), (50, -1), (55, 1), (60, -1), (48, 1), (52, -1), (58, 1), (62, -1))]
    plan += [("spinning", p, 0) for p in (0.3, -0.3, 0.45, -0.45, 0.6, -0.6, 0.75, -0.75, 0.9, -0.9, 1.0, -1.0)]
    plan += [("standing", 0, 0)] * 6 + [("wheel", 50, 1), ("sticks", 30.0, 0)]
    rng.shuffle(plan)
    run_plan(sim, plan)


def run_plan(sim, plan):
    """Runs (kind, value, sign) drills in order (run_drills)."""
    rng = sim.rng
    gx, gy = sim.goal
    diag = (math.sqrt(0.5), math.sqrt(0.5))
    for kind, value, sign in plan:
        if kind in ("across", "wheel"):
            row_y = rng.choice((122.0, 127.0, 132.0))
            sim.teleport(gx - sign * 48, row_y)
            sim.hold(0.4)
            sim.travel, fired = (sign, 0.0), False
            sim.rpm_offset = -220.0 if kind == "wheel" else 0.0
            while sign * (sim.x - gx) < 28:
                sim.step((sign * value, 0.0))
                if not fired and sign * (sim.x - gx) >= -6:
                    sim.fire(3, 0.12)
                    fired = True
        elif kind == "radial":
            start = 62 if sign > 0 else 32
            sim.teleport(gx + start * diag[0], gy + start * diag[1])
            sim.hold(0.4)
            fired = False
            while True:
                dist = math.hypot(sim.x - gx, sim.y - gy)
                if (sign > 0 and dist <= 40) or (sign < 0 and dist >= 54):
                    break
                sim.step((-sign * value * diag[0], -sign * value * diag[1]))
                if not fired and ((sign > 0 and dist <= 50) or (sign < 0 and dist >= 42)):
                    sim.fire(3, 0.12)
                    fired = True
        elif kind == "braking":
            sim.teleport(gx - sign * 60, rng.choice((122.0, 127.0, 132.0)))
            sim.hold(0.4)
            while sign * (sim.x - gx) < -value * value / 500:
                sim.step((sign * value, 0.0))
            sim.travel, fired, end = (sign, 0.0), False, sim.t + 0.6
            while sim.t < end:
                sim.step((0.0, 0.0), 0.0, 250.0)
                if not fired and math.hypot(sim.vx, sim.vy) <= 0.55 * value:
                    sim.fire(2, 0.1)
                    fired = True
        elif kind == "spinning":
            sim.teleport(62.0, 131.0)
            sim.hold(0.3)
            sim.spin, end = True, sim.t + 1.8
            while sim.t < end:
                sim.step((0.0, 0.0), value)
                if not sim.balls and not sim.volley and sim.t > end - 0.8 and sim.feeding_until < sim.t - 1:
                    sim.fire(3, 0.12)
        elif kind == "sticks":
            # TeleOp: value seconds of the driver's sticks, steps of random power, staying within 30 in. of the start.
            home = (40.0, 40.0)
            sim.teleport(*home)
            sim.hold(0.3)
            end = sim.t + value
            levels = (-1.0, -0.6, -0.3, 0.0, 0.3, 0.6, 1.0)
            while sim.t < end:
                dx, dy = home[0] - sim.x, home[1] - sim.y
                far = math.hypot(dx, dy)
                if far > 30:
                    c, si = math.cos(sim.h), math.sin(sim.h)
                    f, left = round(0.6 * (dx * c + dy * si) / far, 2), round(0.6 * (-dx * si + dy * c) / far, 2)
                else:
                    f, left = rng.choice(levels), rng.choice(levels)
                turn = rng.choice((0.0, 0.0, 0.0, 0.0, 0.3, -0.3))
                segment_end = sim.t + rng.uniform(0.5, 1.2)
                while sim.t < segment_end:
                    sim.step(turn=turn, powers=(f, left))
            segment_end = sim.t + 1.0
            while sim.t < segment_end:
                sim.step(powers=(0.0, 0.0))     # let go
        else:
            sim.teleport(rng.uniform(45, 70), rng.uniform(120, 132))
            sim.hold(0.5)
            sim.fire(3, 0.12)
        sim.finish_volley()


def write_log(path, s, rows, keep_marks=True, cut_last_line=False, columns=None):
    """Writes rows the way MoveShotLog.save does (all 26 columns; columns=OLD_COLUMNS writes a log from before
    Dec 13 2026)."""
    columns = columns or COLUMNS
    def number(v, decimals):
        return "nan" if not math.isfinite(v) else f"{v:.{decimals}f}"

    def table(rows_):
        return ";".join(f"{d}:{v}" for d, v in rows_)

    with open(path, "w") as f:
        for key, value in s.items():
            if key in ("alliance", "legacy"):
                continue
            if isinstance(value, bool):
                text = "true" if value else "false"
            elif isinstance(value, list):
                text = table(value)
            else:
                text = repr(float(value))
            f.write(f"# {key}={text}\n")
        f.write("# alliance=RED\n# tag=selftest\n")
        f.write(",".join(columns) + "\n")
        for r in rows:
            parts = []
            for c in columns:
                if c in LOG_DECIMALS:
                    parts.append(number(r[c], LOG_DECIMALS[c]))
                else:
                    parts.append(str(int(r[c] if c != "mark" or keep_marks else 0)))
            f.write(",".join(parts) + "\n")
        if cut_last_line:
            f.write("12.3456,58.20,13")            # a cut-off last line, as when the robot loses power mid-write


def selftest(args):
    """Runs made-up drills with known errors through the whole analysis and checks the answers."""
    global JSON_ONLY
    folder = Path(tempfile.mkdtemp(prefix="sotm_tune_selftest_"))
    s = dict(DEFAULTS)
    s.update(LEAD=True, PREDICT=True, LEAD_ITERATIONS=3, alliance="RED")
    # The drive model is off the settings (85, 70, 0.25) on purpose: A6 must find it and recommend it.
    base = dict(vel_delay=0.05, vel_tau=0.015, max_turn_deg=420.0, turn_tau=0.11, release=0.03, ball_noise=1.0,
                max_forward=78.0, max_strafe=62.0, drive_tau=0.18)
    true_lag = base["vel_delay"] + base["vel_tau"]
    scenarios = [("slow table", dict(base, k=1.3, turret_delay=0.12)), ("right table", dict(base, k=1.0, turret_delay=0.08))]
    show, all_ok, first_log = JSON_ONLY, True, None
    for i, (name, truth) in enumerate(scenarios):
        sim = DrillSim(s, truth, seed=i + 1)
        run_drills(sim)
        path = folder / f"moveshot-selftest-{i}.csv"
        write_log(path, s, sim.rows)
        first_log = first_log or (path, sim.rows)
        JSON_ONLY = True
        res = analyze(path, args)
        JSON_ONLY = show
        lag = res["lag"]["xy"]["lag"] if res["lag"].get("xy") else math.nan
        check = res["_check"]
        vec_diff = max((abs(v[0] - check["predicted"][row][0][0]) + abs(v[1] - check["predicted"][row][0][1])
                        for row, v in check["first_column"].items()), default=math.nan)
        scale, turret, turn = res["marks"].get("scale", {}), res["marks"].get("turret", {}), res["turn"]
        drive, port = res["drive"], res["prediction"]["port"]
        say(f"{name}: true flight time = table x {truth['k']}, turret {truth['turret_delay'] * 1000:.0f} ms "
            f"(set {s['TURRET_LATENCY_SEC'] * 1000:.0f}), Pedro's velocity ~{true_lag * 1000:.0f} ms late, {len(sim.rows)} rows")
        say(f"   found: velocity lag {lag * 1000:.0f} ms; port check {'PASS' if res['port_ok'] else 'FAIL'}; "
            f"vector replay vs port {vec_diff:.1e} in; flight time x {fmt(scale.get('best'), '', 2)} "
            f"({fmt(scale.get('low'), '', 2)} to {fmt(scale.get('high'), '', 2)}), change recommended {scale.get('recommend')}; "
            f"turret delay {fmt(turret.get('best', math.nan) * 1000, ' ms')} "
            f"({fmt(turret.get('low', math.nan) * 1000, '')} to {fmt(turret.get('high', math.nan) * 1000, ' ms')}); "
            f"turn model {fmt(turn.get('max_rate'), ' deg/s')}, {fmt(turn.get('tau'), ' s', 3)}; "
            f"drive model {fmt(drive.get('max_forward'), '', 1)} / {fmt(drive.get('max_strafe'), '', 1)} in/s, "
            f"{fmt(drive.get('tau'), ' s', 3)} (true {truth['max_forward']:.0f} / {truth['max_strafe']:.0f}, "
            f"{truth['drive_tau']:.2f}), explains {fmt(drive.get('r2', math.nan) * 100, '%')}; "
            f"{port.get('from_sticks', 0)} aimed rows from the sticks; gate held {port.get('held', {}).get('logged')} rows, "
            f"replay agrees on {fmt(port.get('held', {}).get('same', math.nan) * 100, '%', 1)}; "
            f"volleys by drill {res['marks'].get('by_drill')}")
        checks = [("velocity lag within 15 ms", abs(lag - true_lag) <= 0.015),
                  ("port check passes", res["port_ok"]),
                  ("vector replay matches the port", vec_diff < 1e-6),
                  ("turn model MAX within 10%", abs(turn.get("max_rate", 0) / truth["max_turn_deg"] - 1) <= 0.10),
                  ("turn model time constant within 30%", abs(turn.get("tau", 0) / truth["turn_tau"] - 1) <= 0.30),
                  ("port check replays DrivePredictor on the stick rows", port.get("from_sticks", 0) > 1000),
                  ("port check compares the motion miss and the hold", "miss" in port and "held" in port),
                  ("drive model forward speed within 10%", abs(drive.get("max_forward", 0) / truth["max_forward"] - 1) <= 0.10),
                  ("drive model strafe speed within 10%", abs(drive.get("max_strafe", 0) / truth["max_strafe"] - 1) <= 0.10),
                  ("drive model time constant within 30%", abs(drive.get("tau", 0) / truth["drive_tau"] - 1) <= 0.30)]
        checks.append((f"turret delay within 20 ms of {truth['turret_delay'] * 1000:.0f}",
                       abs(turret.get("best", 9) - truth["turret_delay"]) <= 0.02))
        recommended = {r["name"]: r["new"] for r in res["recommendations"]}
        checks.append(("recommends DrivePredictor's three numbers",
                       all(n in recommended for n in ("MAX_FORWARD_SPEED", "MAX_STRAFE_SPEED", "TIME_CONSTANT_SEC"))))
        if truth["turret_delay"] != s["TURRET_LATENCY_SEC"]:
            checks.append(("recommends a new TURRET_LATENCY_SEC", "TURRET_LATENCY_SEC" in recommended))
        else:
            checks.append(("no turret change recommended", "TURRET_LATENCY_SEC" not in recommended))
        if truth["k"] != 1.0:
            checks += [("flight time error direction (longer)", scale.get("best", 0) > 1),
                       (f"flight time scale within 0.12 of {truth['k']}", abs(scale.get("best", 0) - truth["k"]) <= 0.12),
                       ("recommends a flight-time change", bool(scale.get("recommend")))]
        else:
            checks.append(("no flight-time change recommended", not scale.get("recommend")))
        for label, ok in checks:
            all_ok &= bool(ok)
            say(f"   {'PASS' if ok else 'FAIL'}  {label}")
    # The same log with every mark removed and a cut-off last line: part B must say so, not crash.
    path = folder / "moveshot-selftest-nomarks.csv"
    write_log(path, s, first_log[1], keep_marks=False, cut_last_line=True)
    JSON_ONLY = True
    try:
        res = analyze(path, args)
        ok = res["marks"]["volleys"] == 0 and res["sanity"]["rows"] > 0
        detail = f"{res['marks']['volleys']} volleys, a cut-off line skipped: {read_log(path)['rows_skipped'] >= 1}"
    except Exception as e:          # the point of this check is that nothing throws
        ok, detail = False, repr(e)
    JSON_ONLY = show
    all_ok &= ok
    say(f"no marks, cut-off last line: {'PASS' if ok else 'FAIL'} ({detail})")
    # A log from before Dec 13 2026: 22 columns, no new settings, written by the old ShotSolver. It must load, be
    # replayed with the old solver (port check passes, no false mismatch), and say A6 has nothing to fit.
    old_s = {k: v for k, v in s.items() if k not in NEW_KEYS}
    old_s["legacy"] = True
    sim = DrillSim(old_s, dict(base, k=1.0, turret_delay=0.08), seed=11)
    run_drills(sim, plan=[("across", 40, 1), ("across", 55, -1), ("radial", 40, 1), ("braking", 50, 1),
                          ("spinning", 0.6, 0), ("standing", 0, 0)])
    path = folder / "moveshot-selftest-old22.csv"
    write_log(path, old_s, sim.rows, columns=OLD_COLUMNS)
    JSON_ONLY = True
    try:
        res = analyze(path, args)
        old_log = read_log(path)
        port = res["prediction"]["port"]
        ok = (port["legacy"] and res["port_ok"] and not old_log["new_columns"] and res["drive"] == {}
              and bool(np.all(np.isnan(old_log["forward_power"]))) and int(old_log["fire_held"].sum()) == 0)
        detail = f"legacy replay {port['legacy']}, port check {'PASS' if res['port_ok'] else 'FAIL'}, {len(old_log['t_s'])} rows"
    except Exception as e:          # the point of this check is that nothing throws
        ok, detail = False, repr(e)
    JSON_ONLY = show
    all_ok &= ok
    say(f"old 22-column log, old settings: {'PASS' if ok else 'FAIL'} ({detail})")
    # Streamed rows: both widths taken, an old one filled to 26, anything else refused.
    ok = (row_ok([0.0] * 22) and row_ok([0.0] * 26) and not row_ok([0.0] * 23)
          and len(full_row([0.0] * 22)) == 26 and math.isnan(full_row([0.0] * 22)[22]) and full_row([1.0] * 26)[25] == 1.0)
    all_ok &= ok
    say(f"stream rows of 22 and 26 columns: {'PASS' if ok else 'FAIL'}")
    say(f"logs kept in {folder}")
    say("SELFTEST " + ("PASSED" if all_ok else "FAILED"))
    return all_ok


# ---------------------------------------------------------------- main

def main():
    global JSON_ONLY
    ap = argparse.ArgumentParser(description="Tune shooting on the move from the robot's move-shot logs.")
    ap.add_argument("logs", nargs="*", help="CSV logs from /sdcard/FIRST/moveshotlogs")
    ap.add_argument("--pull", action="store_true", help="adb pull the robot's logs, then analyze the newest")
    ap.add_argument("--selftest", action="store_true", help="check the analysis on made-up drills with known errors")
    ap.add_argument("--plot", action="store_true", help="save a PNG next to each log (needs matplotlib)")
    ap.add_argument("--json", action="store_true", help="print the results as JSON only")
    args = ap.parse_args()
    JSON_ONLY = args.json
    if args.selftest:
        sys.exit(0 if selftest(args) else 1)
    paths = list(args.logs)
    if args.pull:
        paths.append(str(pull_logs()))
    if not paths:
        ap.print_help()
        sys.exit(2)
    results = [analyze(p, args) for p in paths]
    for r in results:
        r.pop("_check", None)
    if JSON_ONLY:
        print(json.dumps(results, indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o)))


if __name__ == "__main__":
    main()
