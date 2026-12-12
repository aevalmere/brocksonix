#!/usr/bin/env python3
"""Shooter tuner: reads the flywheel logs the robot writes (ShooterLog.java), fits a model of
the wheel, and recommends KF, KV, KP and KI for Shooter.java, with the reasons.

    python tools/shooter_tune.py --pull                # copy the logs off the robot, analyze the newest
    python tools/shooter_tune.py log.csv [more.csv]    # analyze these logs (several: compared at the end)
    python tools/shooter_tune.py --selftest            # no robot: made-up logs from known wheels
Options: --plot (PNG next to the log), --aggressive, --lambda SECONDS, --noise-frac F, --json.

The model, in the units the hub gives us (RPM, battery volts, power -1..1):
    tau * dw/dt = G * (power * volts) - c - w      while the motor pushes
    dw/dt = -k * w - b                             while it coasts (it can't brake: MIN_POWER is 0)
The wheel follows whichever of the two slows it LESS (a motor that can only push never makes the
wheel slow down faster than coasting). The RPM we read is w from theta seconds ago (the hub
averages over its last 50 ms), rounded to steps of 42.86 RPM.

Numpy only for the math. matplotlib is optional (only for --plot).
"""
import argparse
import bisect
import json
import math
import os
import random
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parent.parent
ROBOT_LOG_DIR = "/sdcard/FIRST/shooterlogs"
LOCAL_LOG_DIR = REPO / ".claude" / "shooterlogs"
ROBOT_LOG_CAPACITY = 90000          # ShooterLog.CAPACITY: a log this long filled the buffer
STEP_RPM = 20 * 60 / 28             # one step of the hub's velocity reading, about 42.86 RPM
DIP_MIN_RPM = 120                   # a ball dip goes at least this far under target
MIN_GM_DB = 6.0                     # the least gain margin we recommend
MIN_PM_DEG = 45.0                   # the least phase margin we recommend

# Shooter.java's values, used when a log's metadata doesn't have them.
DEFAULTS = {"KF": 0.0, "KV": 0.000181, "KP": 0.007, "KI": 0.0, "KD": 0.0, "MIN_POWER": 0.0,
            "RPM_TOLERANCE": 90.0, "NOMINAL_VOLTS": 12.0, "RAMP_DOWN_RPM_PER_SEC": 3000.0}
COLUMNS = ["t_s", "target_rpm", "sent_rpm", "rpm", "power", "volts", "feeding", "open_loop", "phase"]
PHASE_NAMES = {0: "normal OpMode", 1: "open-loop staircase", 2: "coast-down",
               3: "closed-loop target steps", 4: "closed loop with balls"}

JSON_ONLY = False


def say(text=""):
    """Prints a line of the report (nothing in --json mode)."""
    if not JSON_ONLY:
        print(text)


# ---------------------------------------------------------------- reading a log

def read_log(path):
    """Reads one CSV log: '# key=value' lines, the header, then rows. Bad or cut-off lines are skipped."""
    with open(path, encoding="utf-8", errors="replace") as f:
        return parse_log(f, path)


def parse_log(lines, path="stream"):
    """read_log on lines already in memory (a file, or rows captured by tools/tune_link.py)."""
    meta, rows, header, skipped = {}, [], None, 0
    for line in lines:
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
    missing = [c for c in ("t_s", "rpm", "power") if c not in header]
    if missing:
        raise ValueError(f"{path}: missing columns {missing}")
    data = np.array(rows)
    log = {"path": str(path), "meta": meta, "rows_read": len(rows), "rows_skipped": skipped}
    fill = {"target_rpm": 0.0, "volts": float("nan"), "feeding": 0.0, "open_loop": 0.0, "phase": 0.0}
    for name in COLUMNS:
        if name in header:
            log[name] = data[:, header.index(name)]
        elif name == "sent_rpm":
            log[name] = None
        else:
            log[name] = np.full(len(data), fill[name])
    if log["sent_rpm"] is None:
        log["sent_rpm"] = log["target_rpm"].copy()
    # Drop rows with no time, speed or power, and rows whose time goes backward.
    good = np.isfinite(log["t_s"]) & np.isfinite(log["rpm"]) & np.isfinite(log["power"])
    keep = np.zeros(len(data), bool)
    last_t = -np.inf
    for i in np.flatnonzero(good):
        if log["t_s"][i] > last_t:
            keep[i] = True
            last_t = log["t_s"][i]
    log["rows_skipped"] += int(len(data) - keep.sum())
    for name in COLUMNS:
        log[name] = log[name][keep]
    volts = log["volts"]
    if not np.isfinite(volts).any():
        volts[:] = 12.0
        log["volts_missing"] = True
    else:
        # A missing reading takes the one before it (the first ones take the first good one).
        idx = np.where(np.isfinite(volts), np.arange(len(volts)), 0)
        np.maximum.accumulate(idx, out=idx)
        volts[:] = volts[idx]
        first = np.flatnonzero(np.isfinite(volts))[0]
        volts[:first] = volts[first]
    for name in ("feeding", "open_loop", "phase"):
        log[name] = np.nan_to_num(log[name]).astype(int)
    return log


def gains_from_meta(meta):
    """The gains the run used, from the log's '#' lines, with Shooter.java's defaults for any missing."""
    gains = dict(DEFAULTS)
    for key in DEFAULTS:
        try:
            gains[key] = float(meta[key])
        except (KeyError, ValueError):
            pass
    return gains


def runs(mask, t, max_gap=0.2):
    """Index arrays of the stretches where mask is true, split at time gaps over max_gap seconds."""
    out, start = [], None
    for i in range(len(mask)):
        if mask[i] and start is None:
            start = i
        broken = (not mask[i]) or (i > 0 and start is not None and i > start and t[i] - t[i - 1] > max_gap)
        if start is not None and broken:
            end = i if not mask[i] else i
            if end > start:
                out.append(np.arange(start, end))
            start = i if mask[i] else None
    if start is not None:
        out.append(np.arange(start, len(mask)))
    return out


# ---------------------------------------------------------------- 1. sanity

def sanity(log):
    """Loop timing, battery, RPM range and encoder trouble. Returns a dict and prints it."""
    t, rpm, power = log["t_s"], log["rpm"], log["power"]
    dt = np.diff(t)
    info = {
        "rows": len(t), "duration_s": float(t[-1] - t[0]),
        "dt_median_ms": float(np.median(dt) * 1000), "dt_p95_ms": float(np.percentile(dt, 95) * 1000),
        "dt_max_ms": float(dt.max() * 1000), "rate_hz": float(1 / np.median(dt)),
        "gaps_over_100ms": int((dt > 0.1).sum()),
        "volts_min": float(log["volts"].min()), "volts_max": float(log["volts"].max()),
        "rpm_min": float(rpm.min()), "rpm_max": float(rpm.max()),
        "negative_rpm_rows": int((rpm < -STEP_RPM * 1.5).sum()),
        "zero_rpm_while_pushing_rows": int(((power > 0.3) & (np.abs(rpm) < 1)).sum()),
        "buffer_full": log["rows_read"] >= ROBOT_LOG_CAPACITY,
        "phases": {int(p): float((log["phase"] == p).sum() * np.median(dt)) for p in np.unique(log["phase"])},
    }
    say("1. SANITY")
    say(f"   {info['rows']} rows over {info['duration_s']:.1f} s ({log['rows_skipped']} bad or cut-off lines skipped)")
    say(f"   loop: median {info['dt_median_ms']:.1f} ms ({info['rate_hz']:.0f} Hz), 95% under "
        f"{info['dt_p95_ms']:.1f} ms, worst {info['dt_max_ms']:.0f} ms, {info['gaps_over_100ms']} gaps over 100 ms")
    if log.get("volts_missing"):
        say("   battery: no volts column, 12 V assumed")
    else:
        say(f"   battery: {info['volts_min']:.2f} to {info['volts_max']:.2f} V")
    say(f"   RPM: {info['rpm_min']:.0f} to {info['rpm_max']:.0f}")
    if info["negative_rpm_rows"]:
        say(f"   !! {info['negative_rpm_rows']} rows read negative RPM: ENCODER_REVERSED may be wrong")
    if info["zero_rpm_while_pushing_rows"] > 50:
        say(f"   !! {info['zero_rpm_while_pushing_rows']} rows read 0 RPM at over 0.3 power: encoder unplugged?")
    if info["buffer_full"]:
        say("   !! the log is full (ShooterLog.CAPACITY rows): later loops are missing")
    phases = ", ".join(f"{p} {PHASE_NAMES.get(p, '?')} ({s:.1f} s)" for p, s in info["phases"].items())
    say(f"   phases: {phases}")
    return info


# ---------------------------------------------------------------- the wheel model

def coast_step(w, dt, k, b):
    """Coasting wheel speed after dt seconds: dw/dt = -k*w - b."""
    if k > 1e-9:
        return (w + b / k) * math.exp(-k * dt) - b / k
    return w - b * dt


def wheel_step(w, uv, dt, m):
    """Wheel speed after dt seconds with power*volts = uv held: pushed or coasting, whichever is faster.
    Backward power (uv under 0, Shooter.MIN_POWER below 0) brakes, so the coast floor doesn't apply."""
    s = m["G"] * uv - m["c"]
    driven = s + (w - s) * math.exp(-dt / m["tau"])
    if uv >= 0 and m.get("coast_b") is not None:
        driven = max(driven, coast_step(w, dt, m["coast_k"], m["coast_b"]))
    return max(driven, 0.0)


def simulate_open(t, uv, w0, m):
    """Wheel speed at each time t[i], with uv[i] held from t[i] to t[i+1]. The same math as wheel_step, faster."""
    dt = np.diff(t)
    a = np.exp(-dt / m["tau"]).tolist()
    s = (m["G"] * uv[:-1] - m["c"]).tolist()
    braking = (uv[:-1] < 0).tolist()
    has_coast = m.get("coast_b") is not None
    if has_coast:
        k, b = m["coast_k"], m["coast_b"]
        if k > 1e-9:
            ec, off = np.exp(-k * dt).tolist(), b / k
        else:
            ec, off = None, 0.0
        bdt = (b * dt).tolist()
    w = [0.0] * len(t)
    w[0] = x = float(w0)
    for i in range(len(dt)):
        x = s[i] + (x - s[i]) * a[i]
        if has_coast and not braking[i]:
            coast = (w[i] + off) * ec[i] - off if ec is not None else w[i] - bdt[i]
            if coast > x:
                x = coast
        if x < 0.0:
            x = 0.0
        w[i + 1] = x
    return np.array(w)


def measured(t, w, theta):
    """What the hub would read: the speed theta seconds ago (no rounding, for fitting)."""
    return np.interp(t - theta, t, w, left=w[0])


def nelder_mead(f, x0, step, iters=600):
    """Minimizes f from x0 (a plain Nelder-Mead simplex search). Returns (best x, best value)."""
    pts = [np.array(x0, float)]
    for i in range(len(x0)):
        p = np.array(x0, float)
        p[i] += step[i]
        pts.append(p)
    vals = [f(p) for p in pts]
    for _ in range(iters):
        order = np.argsort(vals)
        pts, vals = [pts[i] for i in order], [vals[i] for i in order]
        size = max(np.max(np.abs(p - pts[0])) for p in pts[1:])
        if size < 1e-7 or vals[-1] - vals[0] < 1e-12 * (1 + abs(vals[0])):
            break
        centroid = np.mean(pts[:-1], axis=0)
        worst = pts[-1]
        xr = centroid + (centroid - worst)
        fr = f(xr)
        if fr < vals[0]:
            xe = centroid + 2 * (centroid - worst)
            fe = f(xe)
            pts[-1], vals[-1] = (xe, fe) if fe < fr else (xr, fr)
        elif fr < vals[-2]:
            pts[-1], vals[-1] = xr, fr
        else:
            xc = centroid + 0.5 * ((xr if fr < vals[-1] else worst) - centroid)
            fc = f(xc)
            if fc < min(fr, vals[-1]):
                pts[-1], vals[-1] = xc, fc
            else:
                pts = [pts[0]] + [pts[0] + 0.5 * (p - pts[0]) for p in pts[1:]]
                vals = [vals[0]] + [f(p) for p in pts[1:]]
    i = int(np.argmin(vals))
    return pts[i], vals[i]


# ---------------------------------------------------------------- 2. plant fit

def fit_coast(log, rows):
    """Fits the coast-down (power 0) three ways: exponential, straight line, and both. Returns a dict."""
    t = log["t_s"][rows] - log["t_s"][rows[0]]
    w = log["rpm"][rows]
    keep = w > 100                 # near 0 the wheel stops and the reading is mostly noise
    t, w = t[keep], w[keep]
    if len(t) < 20 or w[0] - w[-1] < 3 * STEP_RPM:
        return None

    def curve(params):
        w0, k, b = params
        k = max(k, 0.0)
        if k > 1e-9:
            return (w0 + b / k) * np.exp(-k * t) - b / k
        return w0 - b * t

    def sse(params, use_k=True, use_b=True):
        w0, k, b = params
        return float(np.sum((curve([w0, k if use_k else 0, b if use_b else 0]) - w) ** 2))

    lin = np.polyfit(t, w, 1)
    exp_fit, exp_sse = nelder_mead(lambda p: sse([p[0], p[1], 0], True, False) + (1e12 if p[1] < 0 else 0),
                                   [w[0], 0.2], [100, 0.1])
    both, both_sse = nelder_mead(lambda p: sse(p) + (1e12 if p[1] < 0 or p[2] < 0 else 0),
                                 [w[0], max(exp_fit[1], 0.01) / 2, -lin[0] / 2], [100, 0.05, 50])
    lin_sse = float(np.sum((np.polyval(lin, t) - w) ** 2))
    n = len(t)
    w_mid = float(np.mean(w))
    k, b = max(both[1], 0.0), max(both[2], 0.0)
    viscous = k * w_mid
    if viscous > 2 * b:
        kind = "mostly exponential (speed-dependent drag: air, bearings under load)"
    elif b > 2 * viscous:
        kind = "mostly linear (constant friction: belt, bearing preload)"
    else:
        kind = "a mix of both"
    return {"k": k, "b": b, "rmse_both": math.sqrt(both_sse / n), "rmse_exp": math.sqrt(exp_sse / n),
            "rmse_linear": math.sqrt(lin_sse / n), "kind": kind, "from_rpm": float(w[0]), "to_rpm": float(w[-1]),
            "decel_at_3000": 3000 * k + b}


def step_groups(log, rows):
    """Splits open-loop rows into steps of constant power. Returns a list of index arrays."""
    p = log["power"][rows]
    cuts = np.flatnonzero(np.abs(np.diff(p)) > 0.005) + 1
    return [g for g in np.split(rows, cuts) if len(g) > 10]


def steady_points(log, groups, frac=0.4):
    """Mean power*volts and RPM over the last frac of each step (where it should have settled)."""
    pts = []
    for g in groups:
        tail = g[int(len(g) * (1 - frac)):]
        pts.append({"power": float(np.mean(log["power"][tail])),
                    "uv": float(np.mean(log["power"][tail] * log["volts"][tail])),
                    "rpm": float(np.mean(log["rpm"][tail])),
                    "length_s": float(log["t_s"][g[-1]] - log["t_s"][g[0]])})
    return pts


def fit_plant(log):
    """Fits G, c, tau and theta by simulating the model over the logged power*volts. Prints section 2."""
    say()
    say("2. WHEEL MODEL")
    phase, power = log["phase"], log["power"]
    open_rows = np.flatnonzero((phase == 1) & (log["open_loop"] == 1))
    coast_rows = np.flatnonzero(phase == 2)
    from_open_loop = len(open_rows) > 200
    coast = fit_coast(log, coast_rows) if len(coast_rows) > 50 else None
    coast_source = "the coast-down phase"
    if coast is None:
        # No coast phase: look for closed-loop stretches where the power sat at 0 (after a target drop).
        zero = (power <= 1e-4) & (log["rpm"] > 300) & (log["open_loop"] == 0)
        longest = max(runs(zero, log["t_s"]), key=len, default=None)
        if longest is not None and log["t_s"][longest[-1]] - log["t_s"][longest[0]] > 0.3:
            coast = fit_coast(log, longest)
            coast_source = "a stretch of power 0 in closed loop"
    if from_open_loop:
        chunks = [g for g in runs((phase == 1) & (log["open_loop"] == 1), log["t_s"]) if len(g) > 20]
        source = "open-loop staircase (phase 1)"
    else:
        use = (log["open_loop"] == 0) & (log["target_rpm"] > 0) & (log["feeding"] == 0)
        chunks = [g for g in runs(use, log["t_s"]) if len(g) > 50]
        source = "closed-loop rows without balls (weaker: the power follows the RPM, so cause and effect mix)"
    if not chunks:
        say("   no usable data to fit the wheel (need phase 1, or closed-loop rows)")
        return None
    say(f"   fitted on: {source}")

    # First guess for G and c: a straight line through the settled points, rpm = G * (power*volts) - c.
    if from_open_loop:
        pts = steady_points(log, step_groups(log, open_rows))
    else:
        pts = steady_points(log, chunks, frac=0.3)
    uv = np.array([p["uv"] for p in pts])
    w_ss = np.array([p["rpm"] for p in pts])
    if len(pts) >= 2 and np.ptp(uv) > 0.5:
        G0, neg_c0 = np.polyfit(uv, w_ss, 1)
        c0 = -neg_c0
    else:
        G0 = 1 / (12 * DEFAULTS["KV"])
        c0 = 0.0
    G0 = G0 if G0 > 0 else 1 / (12 * DEFAULTS["KV"])

    t_all, rpm_all = log["t_s"], log["rpm"]
    uv_all = log["power"] * log["volts"]
    coast_params = {"coast_k": coast["k"], "coast_b": coast["b"]} if coast else {"coast_b": None}

    def model_of(x):
        return dict(G=math.exp(x[0]), c=x[1] * 100, tau=math.exp(x[2]), theta=x[3] / 10, **coast_params)

    def sse(x):
        m = model_of(x)
        if not (0 <= m["theta"] <= 0.3 and 0.01 <= m["tau"] <= 20):
            return 1e18
        total = 0.0
        for g in chunks:
            w = simulate_open(t_all[g], uv_all[g], rpm_all[g[0]], m)
            total += float(np.sum((measured(t_all[g], w, m["theta"]) - rpm_all[g]) ** 2))
        return total

    best = None
    for tau in np.geomspace(0.03, 5, 16):
        for theta in (0.0, 0.01, 0.02, 0.035, 0.05, 0.075, 0.1, 0.15):
            x = [math.log(G0), c0 / 100, math.log(tau), theta * 10]
            v = sse(x)
            if best is None or v < best[1]:
                best = (x, v)
    x, v = nelder_mead(sse, best[0], [0.05, 0.5, 0.3, 0.2])
    x, v = nelder_mead(sse, x, [0.02, 0.2, 0.1, 0.1])      # restart once: Nelder-Mead can stall
    m = model_of(x)
    n = sum(len(g) for g in chunks)
    rows = np.concatenate(chunks)
    rmse = math.sqrt(v / n)
    r2 = 1 - v / float(np.sum((rpm_all[rows] - rpm_all[rows].mean()) ** 2))
    m.update(rmse=rmse, r2=r2, from_open_loop=from_open_loop, coast=coast, chunks=chunks,
             steady_points=pts if from_open_loop else [])

    say(f"   G     = {m['G']:.1f} RPM per volt   (steady RPM = G x power x volts - c)")
    say(f"   c     = {m['c']:.0f} RPM            (friction offset; full power at 12 V tops out near "
        f"{12 * m['G'] - m['c']:.0f} RPM)")
    say(f"   tau   = {m['tau']:.3f} s           (time to cover 63% of a change while the motor pushes)")
    say(f"   theta = {m['theta'] * 1000:.0f} ms            (reading delay: the hub's 50 ms average plus the loop)")
    say(f"   fit error {rmse:.0f} RPM RMS ({rmse / STEP_RPM:.1f} reading steps), R^2 {r2:.4f}")
    if rmse > 1.5 * STEP_RPM:
        say(f"   !! FIT IS POOR: {rmse:.0f} RPM RMS is over 1.5 reading steps. The numbers below rest on a wheel "
            "the model doesn't describe well (nonlinear motor, slipping belt, or a bad log).")
    if not from_open_loop:
        say("   !! no open-loop data: run Shooter Tune for a trustworthy fit")
    if from_open_loop:
        shortest = min(p["length_s"] for p in pts)
        if shortest < 3 * m["tau"]:
            say(f"   !! the steps ({shortest:.1f} s) are under 3 tau: the wheel never settled, so G and tau trade off")
    if m["tau"] < 3 * float(np.median(np.diff(t_all))):
        say("   !! tau is only a few loops long: it can't be told apart from the delay")
    if m["theta"] >= 0.295 or m["theta"] <= 0.001:
        say(f"   !! theta ended at its limit ({m['theta'] * 1000:.0f} ms): not well determined")
    if coast:
        say(f"   coast-down (from {coast_source}, {coast['from_rpm']:.0f} to {coast['to_rpm']:.0f} RPM): "
            f"dw/dt = -{coast['k']:.3f} x RPM - {coast['b']:.0f} RPM/s, {coast['kind']}")
        say(f"     RMS error: exponential only {coast['rmse_exp']:.0f}, straight line only "
            f"{coast['rmse_linear']:.0f}, both {coast['rmse_both']:.0f} RPM")
        say(f"     at 3000 RPM it loses {coast['decel_at_3000']:.0f} RPM/s with no power: that is the fastest "
            "the wheel can come DOWN, since MIN_POWER 0 never brakes")
    else:
        say("   no coast-down data: the model can't say how fast the wheel slows with power 0 "
            "(it assumes the motor's own drag, which is too fast)")
    return m


# ---------------------------------------------------------------- 3. gains

def loop_margins(kp, K, tau, theta, T):
    """Gain margin (dB), phase margin (deg) and crossover (Hz) of P control kp on K*e^(-theta s)/(tau s + 1),
    as the robot runs it: read the RPM, then hold the power for one loop of T seconds (exact sampled model)."""
    a = math.exp(-T / tau)
    n0 = max(math.ceil(theta / T - 1e-9), 0)
    lag = math.exp(-(n0 * T - theta) / tau)
    h0 = K * (1 - lag)                       # pulse response at sample n0, then geometric with ratio a
    g = K * lag * (1 - a)
    omega = np.geomspace(1e-4, math.pi, 20000)
    zi = np.exp(-1j * omega)                 # z^-1
    L = kp * (h0 * zi ** n0 + g * zi ** (n0 + 1) / (1 - a * zi))
    mag = np.abs(L)
    ph = np.degrees(np.unwrap(np.angle(L)))
    pm, gm, f_cross = math.inf, math.inf, None
    down = np.flatnonzero((mag[:-1] >= 1) & (mag[1:] < 1))
    if len(down):
        i = down[0]
        pm = 180 + ph[i]
        f_cross = omega[i] / (2 * math.pi * T)
    cross = np.flatnonzero((ph[:-1] > -180) & (ph[1:] <= -180))
    if len(cross):
        gm = -20 * math.log10(mag[cross[0]])
    return gm, pm, f_cross


def margins_ok(gm, pm):
    return gm >= MIN_GM_DB and pm >= MIN_PM_DEG


def choose_kp(m, T, lam=None, aggressive=False, noise_frac=0.25):
    """KP from lambda tuning on the fitted plant, then capped for reading noise and loop margins."""
    K = 12 * m["G"]                     # RPM per unit of nominal (12 V) power
    theta_eff = m["theta"] + T / 2      # holding the power for a loop adds half a loop of delay

    def rule(lmb):
        return m["tau"] / (K * (lmb + theta_eff))

    if lam is not None:
        how = f"lambda {lam * 1000:.0f} ms (given)"
    elif aggressive:
        lam = 3 * theta_eff
        for cand in np.geomspace(3 * theta_eff, 0.05 * theta_eff, 80):
            if not margins_ok(*loop_margins(rule(cand), K, m["tau"], m["theta"], T)[:2]):
                break
            lam = cand
        how = f"lambda {lam * 1000:.0f} ms (--aggressive: the fastest that keeps {MIN_GM_DB:.0f} dB / {MIN_PM_DEG:.0f} deg)"
    else:
        lam = theta_eff
        how = f"lambda = delay = {lam * 1000:.0f} ms (default)"
    kp_rule = rule(lam)
    kp_noise = noise_frac / STEP_RPM
    kp, limit = (kp_rule, "the lambda rule") if kp_rule <= kp_noise else (kp_noise, "the noise cap")
    gm, pm, fc = loop_margins(kp, K, m["tau"], m["theta"], T)
    while not margins_ok(gm, pm) and kp > 1e-6:
        kp *= 0.95
        limit = "the margin limit"
        gm, pm, fc = loop_margins(kp, K, m["tau"], m["theta"], T)
    return {"KP": kp, "lambda": lam, "how": how, "kp_rule": kp_rule, "kp_noise": kp_noise, "limit": limit,
            "gm": gm, "pm": pm, "f_cross": fc, "K": K, "theta_eff": theta_eff}


def steady_misses(log, m, gains_new, windows):
    """RPM the new feedforward would miss by at each settled point: (measured power - new FF) / new KP."""
    out = []
    for p in m["steady_points"]:
        line = gains_new["KF"] + gains_new["KV"] * p["rpm"]
        out.append({"where": f"staircase {p['power']:.2f}", "rpm": p["rpm"],
                    "resid_power": p["uv"] / 12 - line, "settled": p["length_s"] > 3 * m["tau"]})
    for wdw in windows:
        # A window where the power bangs against 0 or 1 says little about the steady line: the
        # wheel coasts on the zeros, so its average speed sits higher than the line predicts.
        line = gains_new["KF"] + gains_new["KV"] * wdw["rpm"]
        out.append({"where": f"closed loop {wdw['target']:.0f}", "rpm": wdw["rpm"],
                    "resid_power": wdw["uv"] / 12 - line,
                    "settled": not wdw["clipped"] and wdw["chatter"] < 0.05})
    for o in out:
        o["miss_rpm"] = o["resid_power"] / gains_new["KP"]
    return out


def recommend(log, m, old, score_old, args):
    """Section 3: KF, KV, KP, KI (and KD 0) with the reasons, and the Java lines to paste."""
    say()
    say("3. GAINS (Shooter.java units: power per RPM at 12 V)")
    T = float(np.median(np.diff(log["t_s"])))
    new = dict(old)
    new["KV"] = 1 / (12 * m["G"])
    new["KF"] = m["c"] / (12 * m["G"])
    say(f"   KV = 1 / (12 G) = {new['KV']:.7f}, KF = c / (12 G) = {new['KF']:.4f}")
    if m["steady_points"]:
        say("   the steady line power*volts/12 = KF + KV*rpm at each staircase step (last 40% of the step):")
        for p in m["steady_points"]:
            line = new["KF"] + new["KV"] * p["rpm"]
            resid = p["uv"] / 12 - line
            say(f"     power {p['power']:.2f}: {p['rpm']:6.0f} RPM, needs {p['uv'] / 12:.4f}, line {line:.4f}, "
                f"off by {resid:+.4f} ({resid * 12 * m['G']:+.0f} RPM)")
        resid = [p["uv"] / 12 - new["KF"] - new["KV"] * p["rpm"] for p in m["steady_points"]]
        if len(resid) >= 3 and max(abs(r) for r in resid) * 12 * m["G"] > 2 * STEP_RPM:
            say("     !! the points bend away from a straight line: the wheel is not linear, so one KV can't fit "
                "every speed; KP or KI makes up the rest")

    pick = choose_kp(m, T, args.lam, args.aggressive, args.noise_frac)
    new["KP"] = pick["KP"]
    say(f"   KP rule (lambda / IMC tuning of a first-order-plus-delay wheel, feedforward on top):")
    say(f"     KP = tau / (K x (lambda + theta_eff)), K = 12 G = {pick['K']:.0f} RPM per unit power,")
    say(f"     theta_eff = theta + loop/2 = {pick['theta_eff'] * 1000:.0f} ms, {pick['how']}")
    say(f"     rule gives {pick['kp_rule']:.5f}; noise cap: one {STEP_RPM:.1f} RPM reading step may move the power "
        f"at most {args.noise_frac:.2f}, so KP <= {pick['kp_noise']:.5f}")
    say(f"     chosen KP = {new['KP']:.5f}, set by {pick['limit']}")
    fc = f", crossover {pick['f_cross']:.1f} Hz" if pick["f_cross"] else ""
    say(f"     loop margins at a {T * 1000:.1f} ms loop: gain {pick['gm']:.1f} dB, phase {pick['pm']:.0f} deg{fc}")
    gm_o, pm_o, _ = loop_margins(old["KP"], pick["K"], m["tau"], m["theta"], T)
    verdict = "fine" if margins_ok(gm_o, pm_o) else "UNDER the limits: expect ringing or a limit cycle"
    say(f"     old KP {old['KP']:.5f}: gain {gm_o:.1f} dB, phase {pm_o:.0f} deg ({verdict})")
    if not margins_ok(pick["gm"], pick["pm"]):
        say("   !! no KP meets the margins: not recommending a KP change")
        new["KP"] = old["KP"]

    misses = steady_misses(log, m, new, score_old.get("windows", []))
    usable = [o for o in misses if o["settled"]]
    worst = max((abs(o["miss_rpm"]) for o in usable), default=0.0)
    tol = old["RPM_TOLERANCE"]
    say(f"   KI: with the new KF and KV, P alone would sit off target by (power the wheel needed - feedforward) / KP:")
    for o in usable:
        say(f"     {o['where']:>22}: {o['miss_rpm']:+.0f} RPM")
    skipped = len(misses) - len(usable)
    if skipped:
        say(f"     ({skipped} closed-loop windows left out: the power chattered or hit 0 or 1 there, or a step never "
            "settled, so the average doesn't show the steady need)")
    if not usable:
        say("     no settled points to judge by: KI left as it was")
    if not usable:
        new["KI"] = old["KI"]
    elif worst > tol / 3:
        new["KI"] = new["KP"] / m["tau"]
        say(f"     worst {worst:.0f} RPM is over a third of RPM_TOLERANCE ({tol / 3:.0f}): PI with integral time "
            f"tau, KI = KP / tau = {new['KI']:.5f} power per RPM-second")
    else:
        new["KI"] = 0.0
        say(f"     worst {worst:.0f} RPM is under a third of RPM_TOLERANCE ({tol / 3:.0f}): KI = 0")
    if new["KI"] == 0 and old["KI"] == 0:
        say("     (a lower KP leaves more of any feedforward miss as error: a battery or wheel change that moves the "
            "line by 0.01 power is " + f"{0.01 / new['KP']:.0f} RPM off with this KP)")
    new["KD"] = 0.0
    say("   KD: 0. The reading moves in 43 RPM steps, so one step in one loop reads as thousands of RPM/s,")
    say("     and the motor can't brake (MIN_POWER 0): Shooter.java's KD comment saw the wheel sit 400 RPM high.")

    say()
    say("   Paste into Shooter.java:")
    for key in ("KF", "KV", "KP", "KI"):
        was = old[key]
        change = f"{(new[key] - was) / was * 100:+.0f}%" if was else ("new" if new[key] else "same")
        fmt = "{:.7f}" if key == "KV" else "{:.5f}"
        say(f"    public static double {key} = {fmt.format(new[key])};".ljust(48) + f"// was {was:g} ({change})")
    return new, pick


# ---------------------------------------------------------------- 4. score

def closed_loop_mask(log):
    """Rows to score: closed loop with a target, phases 3-4 in a tune log, else all of them."""
    mask = (log["open_loop"] == 0) & (log["target_rpm"] > 0)
    if np.isin(log["phase"], [3, 4]).any():
        mask &= np.isin(log["phase"], [3, 4])
    return mask


def score(log, tol):
    """Per-step and per-ball numbers for the closed-loop rows. Returns a dict (no printing)."""
    t, target, rpm, power = log["t_s"], log["target_rpm"], log["rpm"], log["power"]
    feeding = log["feeding"]
    knows_feeding = bool(feeding.any())
    mask = closed_loop_mask(log)
    segs = []
    for r in runs(mask, t):
        cuts = np.flatnonzero(np.abs(np.diff(target[r])) > 1) + 1
        segs += [s for s in np.split(r, cuts) if t[s[-1]] - t[s[0]] >= 0.5]
    steps, dips, windows = [], [], []
    prev_rpm = None
    for s in segs:
        goal = target[s[0]]
        fed = np.flatnonzero(feeding[s])
        calm = s[:fed[0]] if len(fed) else s           # step numbers only before the first ball
        err = rpm[calm] - goal
        step = {"target": float(goal), "start_rpm": float(rpm[s[0]])}
        if len(calm) > 5 and abs(err[0]) > tol:
            up = err[0] < 0
            inside = np.flatnonzero(np.abs(err) < tol)
            if len(inside):
                i = inside[0]
                step["rise"] = float(t[calm[i]] - t[calm[0]])
                after = err[i:]
                step["overshoot"] = float(max(0.0, after.max() if up else -after.min()))
                outside = np.flatnonzero(np.abs(err) >= tol)
                last_out = outside[-1]
                if last_out < len(err) - 1:
                    step["settle"] = float(t[calm[last_out + 1]] - t[calm[0]])
        last = calm[t[calm] >= t[calm[-1]] - 1.0] if len(calm) else calm
        if len(last) > 10 and ("settle" in step or abs(rpm[calm[0]] - goal) <= tol):
            e = rpm[last] - goal
            step.update(ss_err=float(e.mean()), ss_std=float(e.std()), chatter=float(power[last].std()))
            windows.append({"target": float(goal), "rpm": float(rpm[last].mean()),
                            "uv": float(np.mean(power[last] * log["volts"][last])),
                            "chatter": float(power[last].std()),
                            "clipped": bool(np.any((power[last] <= 0.01) | (power[last] >= 0.99)))})
        steps.append(step)
        # Ball dips: stretches under target - tol that start after the wheel was at target.
        low = rpm[s] < goal - tol
        for d in runs(low, t[s], max_gap=1.0):
            first = s[d[0]]
            if d[0] == 0 or (rpm[s][d].min() > goal - DIP_MIN_RPM):
                continue
            before = s[max(d[0] - 30, 0):d[0]]
            if np.any(rpm[before] < goal - tol):
                continue
            if knows_feeding:
                near = (t >= t[first] - 0.3) & (t <= t[s[d[-1]]])
                if not feeding[near].any():
                    continue
            recovered = d[-1] < len(s) - 1
            dips.append({"depth": float(goal - rpm[s][d].min()), "target": float(goal),
                         "recovery": float(t[s[d[-1] + 1]] - t[first]) if recovered else None})
    rows = np.flatnonzero(mask)
    summary = {"steps": steps, "dips": dips, "windows": windows,
               "mae": float(np.mean(np.abs(rpm[rows] - target[rows]))) if len(rows) else None}
    for key in ("rise", "overshoot", "settle", "ss_err", "ss_std", "chatter"):
        vals = [s_[key] for s_ in steps if key in s_]
        summary[key] = float(np.median(vals)) if vals else None
    depths = [d["depth"] for d in dips]
    recs = [d["recovery"] for d in dips if d["recovery"] is not None]
    summary["dip_depth"] = float(np.median(depths)) if depths else None
    summary["dip_depth_worst"] = float(max(depths)) if depths else None
    summary["recovery"] = float(np.median(recs)) if recs else None
    summary["recovery_worst"] = float(max(recs)) if recs else None
    summary["unrecovered"] = sum(1 for d in dips if d["recovery"] is None)
    return summary


def fmt(v, unit="", digits=0):
    return "-" if v is None else f"{v:.{digits}f}{unit}"


def overall_line(sc):
    """One line to compare two runs."""
    return (f"rise {fmt(sc['rise'], ' s', 2)} | overshoot {fmt(sc['overshoot'], ' RPM')} | settle "
            f"{fmt(sc['settle'], ' s', 2)} | steady {fmt(sc['ss_err'], '', 0)} +/- {fmt(sc['ss_std'], ' RPM')} | "
            f"chatter {fmt(sc['chatter'], '', 3)} | ball dip {fmt(sc['dip_depth'], ' RPM')} back in "
            f"{fmt(sc['recovery'], ' s', 2)} (worst {fmt(sc['recovery_worst'], ' s', 2)}) | "
            f"mean |error| {fmt(sc['mae'], ' RPM')}")


def print_score(sc, tol):
    """Section 4."""
    say()
    say(f"4. HOW THE LOGGED RUN DID (within {tol:.0f} RPM counts as there)")
    if not sc["steps"]:
        say("   no closed-loop rows with a target: nothing to score")
        return
    say("   target   from   rise   overshoot  settle   steady error  chatter")
    for s in sc["steps"]:
        say(f"   {s['target']:6.0f} {s['start_rpm']:6.0f}  {fmt(s.get('rise'), ' s', 2):>6}  "
            f"{fmt(s.get('overshoot'), ' RPM'):>9}  {fmt(s.get('settle'), ' s', 2):>6}  "
            f"{fmt(s.get('ss_err'), '', 0):>5} +/- {fmt(s.get('ss_std'), ''):>3}  {fmt(s.get('chatter'), '', 3):>6}")
    if sc["dips"]:
        say(f"   {len(sc['dips'])} ball dips: depth median {sc['dip_depth']:.0f}, worst {sc['dip_depth_worst']:.0f} RPM; "
            f"back within {tol:.0f} in median {fmt(sc['recovery'], ' s', 2)}, worst {fmt(sc['recovery_worst'], ' s', 2)}"
            + (f", {sc['unrecovered']} never came back" if sc["unrecovered"] else ""))
    else:
        say("   no ball dips found")
    say("   WHOLE RUN: " + overall_line(sc))


# ---------------------------------------------------------------- 5. prediction

def next_sent(target, sent, rpm, dt, ramp):
    """Shooter.updateSentRpm: up at once, down at most ramp RPM/s; turning on starts from the wheel's speed."""
    if target <= 0:
        return 0.0
    if sent <= 0:
        return max(target, rpm)
    if target >= sent or ramp <= 0:
        return target
    return max(target, sent - ramp * min(dt, 0.1))


def controller_power(g, sent, rpm, volts, integral, dt):
    """Shooter.pidPower without kD and kA: returns (power, integral)."""
    if sent <= 0:
        return 0.0, 0.0
    error = sent - rpm
    comp = g["NOMINAL_VOLTS"] / max(volts, 8.0)
    rest = (g["KF"] + g["KV"] * sent + g["KP"] * error) * comp
    low = min(max(g["MIN_POWER"], -1.0), 0.0)
    before = rest + g["KI"] * integral * comp
    at_limit = (before >= 1 and error > 0) or (before <= low and error < 0)
    if not at_limit and dt > 0:
        integral += error * min(dt, 0.1)
    integral = min(max(integral, -1 / g["KI"]), 1 / g["KI"]) if g["KI"] > 0 else 0.0
    return min(max(rest + g["KI"] * integral * comp, low), 1.0), integral


def simulate_closed_loop(m, g, schedule, balls, dt, volts, start_rpm):
    """Runs the robot's controller on the fitted wheel: the hub's 50 ms average ending theta - 25 ms
    ago, 42.86 RPM rounding, power 0..1.
    schedule: [(target, seconds, phase)]. balls: [(time, depth)]. Returns a log-like dict."""
    ends = np.cumsum([s[1] for s in schedule])
    n = int(ends[-1] / dt)
    t = np.arange(n) * dt
    hist_t = [-1.0, 0.0]
    hist_area = [0.0, float(start_rpm)]           # running integral of w, for the hub's 50 ms average
    window = 0.05
    lag = max(m["theta"] - window / 2, 0.0)   # theta counts half the window already
    w, sent, integral = float(start_rpm), 0.0, 0.0
    cols = {c: np.zeros(n) for c in COLUMNS}
    hits = sorted(balls)
    hi = 0
    for i in range(n):
        j = min(int(np.searchsorted(ends, t[i], side="right")), len(schedule) - 1)
        target, _, phase = schedule[j]
        a1, a2 = np.interp([t[i] - lag - window, t[i] - lag], hist_t, hist_area)
        rpm = round((a2 - a1) / window / STEP_RPM) * STEP_RPM
        sent = next_sent(target, sent, rpm, dt, g["RAMP_DOWN_RPM_PER_SEC"])
        p, integral = controller_power(g, sent, rpm, volts, integral, dt)
        feeding = any(abs(t[i] - (bt + 0.1)) < 0.15 for bt, _ in hits)
        for name, v in zip(COLUMNS, (t[i], target, sent, rpm, p, volts, feeding, 0, phase)):
            cols[name][i] = v
        w_before = w
        w = wheel_step(w, p * volts, dt, m)
        while hi < len(hits) and hits[hi][0] <= t[i] + dt:
            w = max(w - hits[hi][1], 0.0)
            hi += 1
        hist_t.append(t[i] + dt)
        hist_area.append(hist_area[-1] + (w_before + w) / 2 * dt)
    log = {"t_s": cols["t_s"], "target_rpm": cols["target_rpm"], "sent_rpm": cols["sent_rpm"], "rpm": cols["rpm"],
           "power": cols["power"], "volts": cols["volts"]}
    for name in ("feeding", "open_loop", "phase"):
        log[name] = cols[name].astype(int)
    return log


def ball_hit_for(m, g, target, depth, dt, volts):
    """How much RPM a ball must take off the wheel so the old gains show the measured dip depth
    (the reading is late and averaged, so the dip it shows is shallower than the hit)."""
    hit = depth
    for _ in range(4):
        sim = simulate_closed_loop(m, g, [(target, 2.0, 4)], [(1.0, hit)], dt, volts, target)
        seen = target - sim["rpm"][int(0.9 / dt):].min()
        if seen <= 0:
            break
        hit *= depth / seen
    return hit


def prediction_plan(log, sc_old):
    """Target steps to simulate (the logged ones, or Shooter Tune's) and a ball test after them."""
    mask = closed_loop_mask(log) & (log["feeding"] == 0)
    if (log["phase"] == 3).any():
        mask &= log["phase"] == 3
    schedule = []
    for r in runs(mask, log["t_s"]):
        cuts = np.flatnonzero(np.abs(np.diff(log["target_rpm"][r])) > 1) + 1
        for s in np.split(r, cuts):
            length = log["t_s"][s[-1]] - log["t_s"][s[0]]
            if length >= 1.0 and not log["feeding"][s].any():
                goal = float(log["target_rpm"][s[0]])
                if schedule and schedule[-1][0] == goal:      # one target split by balls: keep it one step
                    schedule[-1] = (goal, schedule[-1][1] + float(length), 3)
                else:
                    schedule.append((goal, float(length), 3))
    start = float(log["rpm"][np.flatnonzero(mask)[0]]) if mask.any() else 0.0
    if not schedule:
        schedule = [(r, 3.0, 3) for r in (2500, 3200, 3750, 3200, 2500)]
        start = 0.0
    schedule = schedule[:8]
    depth = sc_old["dip_depth"] or 300.0
    ball_target = float(np.median([d["target"] for d in sc_old["dips"]])) if sc_old["dips"] else 3450.0
    t0 = sum(s[1] for s in schedule)
    schedule.append((ball_target, 4.0, 4))
    balls = [(t0 + 1.0 + i, depth) for i in range(3)]
    return schedule, balls, start, depth


def predict(log, m, old, new, sc_old):
    """Section 5: old and new gains on the fitted wheel, side by side, and whether the model matches the log."""
    say()
    say("5. PREDICTION (the fitted wheel in simulation; battery held steady, no kD or kA)")
    dt = float(np.median(np.diff(log["t_s"])))
    mask = closed_loop_mask(log)
    volts = float(np.median(log["volts"][mask])) if mask.any() else float(np.median(log["volts"]))
    schedule, balls, start, depth = prediction_plan(log, sc_old)
    hit = ball_hit_for(m, old, schedule[-1][0], depth, dt, volts)
    balls = [(bt, hit) for bt, _ in balls]
    say(f"   steps: {', '.join(f'{s[0]:.0f}' for s in schedule[:-1])} RPM, then 3 balls at {schedule[-1][0]:.0f} "
        f"(each takes {hit:.0f} RPM off the wheel, so the old gains show the measured {depth:.0f} RPM dip); "
        f"{volts:.2f} V, {dt * 1000:.1f} ms loop")
    sim_old = score(simulate_closed_loop(m, old, schedule, balls, dt, volts, start), old["RPM_TOLERANCE"])
    sim_new = score(simulate_closed_loop(m, new, schedule, balls, dt, volts, start), old["RPM_TOLERANCE"])
    rows = [("rise (s)", "rise", 2), ("overshoot (RPM)", "overshoot", 0), ("settle (s)", "settle", 2),
            ("steady error (RPM)", "ss_err", 0), ("steady +/- (RPM)", "ss_std", 0), ("chatter (power)", "chatter", 3),
            ("ball recovery (s)", "recovery", 2), ("worst recovery (s)", "recovery_worst", 2),
            ("mean |error| (RPM)", "mae", 0)]
    say("                        measured   sim old   sim new")
    for label, key, d in rows:
        say(f"   {label:<20} {fmt(sc_old.get(key), '', d):>9} {fmt(sim_old[key], '', d):>9} {fmt(sim_new[key], '', d):>9}")
    trust, reasons = True, []
    if sc_old["steps"]:
        for key, rel, absolute, what in (("rise", 0.4, 0.15, "rise time"), ("overshoot", 1.0, 100, "overshoot"),
                                         ("ss_std", 1.0, 20, "steady wobble")):
            a, b = sc_old.get(key), sim_old.get(key)
            if a is not None and b is not None and abs(a - b) > max(rel * abs(a), absolute):
                trust = False
                reasons.append(f"{what}: logged {a:.2f}, simulated {b:.2f}")
    if trust:
        say("   the old-gains simulation matches the log closely enough to trust the comparison")
    else:
        say("   !! the old-gains simulation does NOT match the log, so don't trust the new-gains column either:")
        for r in reasons:
            say(f"      {r}")
        say("      likely causes: the battery sagging under load, a nonlinear motor, kD/kA on in the log, or a delay "
            "the model misses")
    return sim_old, sim_new, trust


def limits(m, old, new, volts, dip):
    """The physical limits: what no gain can change."""
    say()
    say("LIMITS NO GAIN CAN FIX")
    top = m["G"] * volts - m["c"]
    for goal in (3200, 3750):
        if goal < top:
            say(f"   spin-up 0 to {goal} at full power, {volts:.1f} V: {m['tau'] * math.log(top / (top - goal)):.2f} s "
                f"(power is pinned at 1, so only voltage and the wheel set this)")
        else:
            say(f"   !! {goal} RPM is above the top speed at {volts:.1f} V ({top:.0f})")
    if m["coast"]:
        k, b = m["coast"]["k"], m["coast"]["b"]
        if k > 1e-9:
            down = math.log((3750 + b / k) / (3250 + b / k)) / k
        else:
            down = 500 / b if b > 0 else math.inf
        say(f"   coming down 3750 to 3250: {down:.2f} s of coasting (MIN_POWER 0, friction alone)")
    goal = 3450
    if goal + DEFAULTS["RPM_TOLERANCE"] < top:
        rec = m["tau"] * math.log((top - goal + dip) / (top - goal + DEFAULTS["RPM_TOLERANCE"])) + m["theta"]
        say(f"   a {dip:.0f} RPM ball dip at {goal}: back within tolerance in about {rec:.2f} s at full power "
            "(reading delay included), whatever KP is")
    for name, g in (("old", old), ("new", new)):
        ff = g["KF"] + g["KV"] * goal
        sat = (volts / 12 - ff) / g["KP"] if g["KP"] > 0 else math.inf
        say(f"   {name} KP {g['KP']:.5f}: full power for any dip over {max(sat, 0):.0f} RPM at {goal}"
            + ("; a dip that big is all full power, so KP barely matters there" if sat < dip else ""))


# ---------------------------------------------------------------- whole run

def analyze(path, args):
    """Runs sections 1 to 5 on one log. Returns a dict of the results."""
    log = read_log(path)
    old = gains_from_meta(log["meta"])
    say("=" * 78)
    say(f"{path}  (tag {log['meta'].get('tag', '?')})")
    say("=" * 78)
    result = {"path": str(path), "old_gains": old, "sanity": sanity(log)}
    m = fit_plant(log)
    sc_old = score(log, old["RPM_TOLERANCE"])
    result["score"] = {k: v for k, v in sc_old.items() if k not in ("windows",)}
    if m is None:
        print_score(sc_old, old["RPM_TOLERANCE"])
        return result
    result["model"] = {k: m[k] for k in ("G", "c", "tau", "theta", "rmse", "r2", "from_open_loop")}
    result["model"]["coast"] = m["coast"]
    new, pick = recommend(log, m, old, sc_old, args)
    result["new_gains"] = new
    result["kp_choice"] = {k: pick[k] for k in ("kp_rule", "kp_noise", "limit", "gm", "pm", "lambda")}
    print_score(sc_old, old["RPM_TOLERANCE"])
    sim_old, sim_new, trust = predict(log, m, old, new, sc_old)
    result["sim_old"] = {k: v for k, v in sim_old.items() if k not in ("windows", "steps", "dips")}
    result["sim_new"] = {k: v for k, v in sim_new.items() if k not in ("windows", "steps", "dips")}
    result["model_trusted"] = trust
    volts = float(np.median(log["volts"]))
    limits(m, old, new, volts, sc_old["dip_depth"] or 300.0)
    if args.plot:
        plot(log, m, path)
    return result


def plot(log, m, path):
    """Saves a PNG next to the log: RPM with the model's fit, power, and battery."""
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        say("   (no matplotlib: --plot skipped)")
        return
    t = log["t_s"]
    fig, ax = plt.subplots(3, 1, sharex=True, figsize=(12, 8), gridspec_kw={"height_ratios": [3, 1, 1]})
    ax[0].plot(t, log["rpm"], lw=0.7, label="measured RPM")
    ax[0].plot(t, log["target_rpm"], lw=1, label="target")
    ax[0].plot(t, log["sent_rpm"], lw=0.8, ls="--", label="sent (sliding target)")
    uv = log["power"] * log["volts"]
    for i, g in enumerate(m["chunks"]):
        w = simulate_open(t[g], uv[g], log["rpm"][g[0]], m)
        ax[0].plot(t[g], measured(t[g], w, m["theta"]), lw=1, color="k", label="model" if i == 0 else None)
    ax[0].set_ylabel("RPM")
    ax[0].legend(loc="upper left", fontsize=8)
    ax[1].plot(t, log["power"], lw=0.7)
    ax[1].set_ylabel("power")
    ax[2].plot(t, log["volts"], lw=0.7)
    ax[2].set_ylabel("volts")
    ax[2].set_xlabel("seconds")
    fig.tight_layout()
    out = Path(path).with_suffix(".png")
    fig.savefig(out, dpi=110)
    plt.close(fig)
    say(f"   plot: {out}")


# ---------------------------------------------------------------- adb

def find_adb():
    """adb on PATH, then ANDROID_HOME / ANDROID_SDK_ROOT, then local.properties' sdk.dir, then %LOCALAPPDATA%."""
    name = "adb.exe" if os.name == "nt" else "adb"
    found = shutil.which("adb")
    if found:
        return found
    sdks = [os.environ.get("ANDROID_HOME"), os.environ.get("ANDROID_SDK_ROOT")]
    props = REPO / "local.properties"
    if props.exists():
        for line in props.read_text(errors="replace").splitlines():
            if line.strip().startswith("sdk.dir="):
                sdks.append(line.split("=", 1)[1].strip().replace("\\:", ":").replace("\\\\", "\\"))
    if os.environ.get("LOCALAPPDATA"):
        sdks.append(os.path.join(os.environ["LOCALAPPDATA"], "Android", "Sdk"))
    for sdk in sdks:
        if sdk and Path(sdk, "platform-tools", name).exists():
            return str(Path(sdk, "platform-tools", name))
    return None


def pull_logs():
    """Copies the robot's logs into .claude/shooterlogs/ and returns the newest. Exits if no robot."""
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
    logs = sorted(LOCAL_LOG_DIR.rglob("shooter-*.csv"), key=lambda p: p.name)
    if not logs:
        print(f"No logs in {ROBOT_LOG_DIR} on the robot. Run Shooter Tune (or an OpMode with Shooter.LOG on) first.")
        sys.exit(2)
    return logs[-1]


# ---------------------------------------------------------------- self-test

def make_test_log(path, plant, seed, closed_only=False):
    """Writes a made-up log from a known wheel, the way the robot would: Shooter Tune's 4 phases
    (or, closed_only, just closed loop marked phase 0), the hub's 50 ms velocity window and
    integer encoder counts, 5 ms +/- 1 ms loops with hiccups, a sagging battery read every 250 ms,
    and balls that knock the wheel down."""
    rng = random.Random(seed)
    g = dict(DEFAULTS)
    if closed_only:
        plan = [(0, 3.0, "closed", r) for r in (3200, 2500, 3750, 3200)] + [(0, 8.0, "closed", 3450)]
    else:
        plan = ([(1, 4.0, "open", p) for p in (0.3, 0.4, 0.5, 0.6, 0.7)] + [(2, 5.0, "open", 0.0)]
                + [(3, 3.0, "closed", r) for r in (2500, 3200, 3750, 3200, 2500)] + [(4, 8.0, "closed", 3450)])
    ends = np.cumsum([p[1] for p in plan])
    t_ball0 = ends[-2]
    balls = [t_ball0 + s for s in (1.5, 1.9, 2.3, 5.0, 5.4, 5.8)]
    feed_windows = [(t_ball0 + 1.4, t_ball0 + 2.6), (t_ball0 + 4.9, t_ball0 + 6.1)]

    def true_volts(power):
        return plant["V0"] - plant["R"] * power

    w, pos, t = 0.0, 0.0, 0.0
    hist_t, hist_pos = [0.0], [0.0]
    sent, integral, volts_read, last_read, power, dt = 0.0, 0.0, true_volts(0), -1.0, 0.0, 0.005
    rows, ball_i = [], 0

    def count_at(x):
        i = bisect.bisect_right(hist_t, x) - 1
        if i < 0:
            return 0
        if i >= len(hist_t) - 1:
            return math.floor(hist_pos[-1])
        f = (x - hist_t[i]) / (hist_t[i + 1] - hist_t[i])
        return math.floor(hist_pos[i] + f * (hist_pos[i + 1] - hist_pos[i]))

    while t < ends[-1]:
        j = int(np.searchsorted(ends, t, side="right"))
        phase, _, kind, value = plan[j]
        x = t - plant["extra"]
        ticks_per_s = (count_at(x) - count_at(x - 0.05)) / 0.05
        rpm = ticks_per_s * 60 / 28
        if t - last_read >= 0.25:
            volts_read, last_read = round(true_volts(power) + rng.gauss(0, 0.01), 3), t
        if kind == "open":
            power, target, sent, integral, open_loop = value, 0.0, 0.0, 0.0, 1
        else:
            target, open_loop = value, 0
            sent = next_sent(target, sent, rpm, dt, g["RAMP_DOWN_RPM_PER_SEC"])
            power, integral = controller_power(g, sent, rpm, volts_read, integral, dt)
        feeding = int(any(a <= t <= b for a, b in feed_windows))
        rows.append((t, target, sent, rpm, power, volts_read, feeding, open_loop, phase))
        dt = rng.uniform(0.004, 0.006) + (0.02 if rng.random() < 0.01 else 0.0)
        steps = max(1, round(dt / 0.001))
        for _ in range(steps):
            h = dt / steps
            w_new = wheel_step(w, power * true_volts(power), h, plant)
            pos += (w + w_new) / 2 * h * 28 / 60
            w = w_new
            hist_t.append(hist_t[-1] + h)
            hist_pos.append(pos)
        while ball_i < len(balls) and balls[ball_i] <= t + dt:
            w = max(w - plant["ball"] * rng.uniform(0.85, 1.15), 0.0)
            ball_i += 1
        t += dt
    with open(path, "w") as f:
        for key in ("KF", "KV", "KP", "KI", "KD", "MIN_POWER", "RPM_TOLERANCE", "NOMINAL_VOLTS"):
            f.write(f"# {key}={g[key]}\n")
        f.write(f"# tag={'test' if closed_only else 'tune'}\n")
        f.write(",".join(COLUMNS) + "\n")
        for r in rows:
            f.write(f"{r[0]:.4f},{r[1]:.1f},{r[2]:.1f},{r[3]:.1f},{r[4]:.4f},{r[5]:.3f},{r[6]},{r[7]},{r[8]}\n")
        f.write("12.3456,3450.0,34")        # a cut-off last line, as when the robot loses power mid-write


def selftest(args):
    """Fits made-up logs from three known wheels and checks the answers. Returns True if all pass."""
    global JSON_ONLY
    folder = Path(tempfile.mkdtemp(prefix="shooter_tune_selftest_"))
    plants = [
        dict(name="medium wheel", G=470, c=140, tau=0.6, extra=0.012, coast_k=0.20, coast_b=110, V0=12.6, R=0.8, ball=300),
        dict(name="light wheel", G=500, c=90, tau=0.25, extra=0.008, coast_k=0.30, coast_b=80, V0=12.8, R=0.9, ball=350),
        dict(name="heavy wheel", G=455, c=200, tau=1.2, extra=0.015, coast_k=0.12, coast_b=150, V0=12.5, R=0.7, ball=200),
    ]
    all_ok = True
    show = JSON_ONLY
    for i, plant in enumerate(plants):
        path = folder / f"shooter-selftest-{i}-tune.csv"
        make_test_log(path, plant, seed=i + 1)
        JSON_ONLY = True                 # keep the full report quiet; print only the checks
        res = analyze(path, args)
        JSON_ONLY = show
        m, new = res["model"], res["new_gains"]
        true_kv = 1 / (12 * plant["G"])
        checks = [
            ("G within 3%", abs(m["G"] / plant["G"] - 1), 0.03),
            ("tau within 15%", abs(m["tau"] / plant["tau"] - 1), 0.15),
            ("KV within 3%", abs(new["KV"] / true_kv - 1), 0.03),
            ("new gains no worse (mean |error|)", res["sim_new"]["mae"] / res["sim_old"]["mae"] - 1, 0.01),
        ]
        say(f"{plant['name']}: true G {plant['G']} c {plant['c']} tau {plant['tau']} delay ~{(plant['extra'] + 0.025) * 1000:.0f} ms"
            f" | fit G {m['G']:.1f} c {m['c']:.0f} tau {m['tau']:.3f} theta {m['theta'] * 1000:.0f} ms, "
            f"RMSE {m['rmse']:.0f} RPM, R^2 {m['r2']:.4f}")
        say(f"   KV {new['KV']:.7f} (true {true_kv:.7f}), KF {new['KF']:.4f}, KP {new['KP']:.5f} "
            f"({res['kp_choice']['limit']}, {res['kp_choice']['gm']:.1f} dB, {res['kp_choice']['pm']:.0f} deg), KI {new['KI']:.5f}")
        say(f"   sim old: mean |error| {res['sim_old']['mae']:.0f} RPM, recovery {fmt(res['sim_old']['recovery'], ' s', 2)};"
            f" sim new: {res['sim_new']['mae']:.0f} RPM, recovery {fmt(res['sim_new']['recovery'], ' s', 2)};"
            f" model trusted: {res['model_trusted']}")
        for label, err, limit in checks:
            ok = err <= limit
            all_ok &= ok
            say(f"   {'PASS' if ok else 'FAIL'}  {label} ({err * 100:+.1f}%)")
    path = folder / "shooter-selftest-closedloop-test.csv"
    make_test_log(path, plants[0], seed=9, closed_only=True)
    JSON_ONLY = True
    try:
        res = analyze(path, args)
        ok = "model" in res
        detail = f"fit G {res['model']['G']:.1f} (true {plants[0]['G']}), tau {res['model']['tau']:.3f}" if ok else "no fit"
    except Exception as e:          # the point of this check is that nothing throws
        ok, detail = False, repr(e)
    JSON_ONLY = show
    all_ok &= ok
    say(f"closed-loop-only log (phase 0, the fallback): {'PASS' if ok else 'FAIL'}, {detail}")
    say(f"logs kept in {folder}")
    say("SELFTEST " + ("PASSED" if all_ok else "FAILED"))
    return all_ok


# ---------------------------------------------------------------- main

def main():
    global JSON_ONLY
    ap = argparse.ArgumentParser(description="Fit the shooter flywheel from robot logs and recommend gains.")
    ap.add_argument("logs", nargs="*", help="CSV logs from /sdcard/FIRST/shooterlogs")
    ap.add_argument("--pull", action="store_true", help="adb pull the robot's logs, then analyze the newest")
    ap.add_argument("--selftest", action="store_true", help="check the fit on made-up logs from known wheels")
    ap.add_argument("--plot", action="store_true", help="save a PNG next to each log (needs matplotlib)")
    ap.add_argument("--aggressive", action="store_true", help="the fastest KP that keeps 6 dB / 45 deg")
    ap.add_argument("--lambda", dest="lam", type=float, help="closed-loop time constant in seconds (smaller: faster)")
    ap.add_argument("--noise-frac", type=float, default=0.25,
                    help="most power one 43 RPM reading step may move (default 0.25)")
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
    if len(results) > 1:
        say()
        say("COMPARISON (measured)")
        for r in results:
            say(f"   {Path(r['path']).name}: {overall_line(r['score'])}")
    if JSON_ONLY:
        print(json.dumps(results, indent=1, default=lambda o: None))


if __name__ == "__main__":
    main()
