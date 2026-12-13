#!/usr/bin/env python3
"""Measure and tune transfer2 over the tune link, with Shooter Test running (it has the link).

    python tools/transfer2_tune.py status
    python tools/transfer2_tune.py autotune                     # no balls, wheel off: fits kF, kV, kP
    python tools/transfer2_tune.py hold --mode open [--seconds 4]    # transfer2 alone, open loop at TRANSFER2_POWER
    python tools/transfer2_tune.py hold --mode closed [--seconds 4]  # transfer2 alone, closed loop at T2_SHOOT_RPM
    python tools/transfer2_tune.py balls --rpm 3200 [--seconds 20] [--closed]   # wheel on, rail on: you feed balls
    python tools/transfer2_tune.py --selftest                    # a fake robot on this computer
Options: --host (default 192.168.43.1), --port (8765), --adb-forward.

It sets ShooterTest.REMOTE_WHEEL, REMOTE_RAIL, REMOTE_T2_ALONE and REMOTE_AUTOTUNE (the robot turns them
off after 1.5 s of silence, and so does this script at the end, on an error and on Ctrl-C). The robot
streams "t" rows: t_s, wheel_target_rpm, wheel_rpm, t2_target_rpm, t2_rpm, t2_power, volts, rail, wheel_on.
Each run's rows are saved under .claude/transfer2logs/. Stdlib only, plus tune_link.py's connection.
"""
import argparse
import math
import socketserver
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import tune_link as tl  # noqa: E402

COLUMNS = ("t_s", "wheel_target_rpm", "wheel_rpm", "t2_target_rpm", "t2_rpm", "t2_power", "volts", "rail", "wheel_on")
SWITCHES = ("REMOTE_WHEEL", "REMOTE_RAIL", "REMOTE_T2_ALONE", "REMOTE_AUTOTUNE")
LOGS = Path(__file__).resolve().parent.parent / ".claude" / "transfer2logs"
DIP_RPM = 150          # the same dip FireControl calls a shot (SHOT_DIP_RPM)


def all_off(link):
    for name in SWITCHES:
        try:
            link.set(f"ShooterTest.{name}", False)
        except tl.LinkError:
            pass


def save(rows, label):
    LOGS.mkdir(parents=True, exist_ok=True)
    path = LOGS / f"transfer2-{datetime.now():%Y%m%d-%H%M%S}-{label}.csv"
    with open(path, "w") as f:
        f.write(",".join(COLUMNS) + "\n")
        for r in rows:
            f.write(",".join(f"{x:.4f}" for x in r) + "\n")
    return path


def capture(link, seconds):
    """Rows the robot streams for this many seconds (wall clock)."""
    link.capture_t = []
    time.sleep(seconds)
    rows, link.capture_t = link.capture_t, None
    if link.ping_error:
        raise tl.LinkError(link.ping_error)
    if not rows:
        raise tl.LinkError("no transfer2 rows came back: is Shooter Test (with the transfer2 stream) the OpMode that is running?")
    return rows


STALL_SECONDS = 3.0


def capture_guarded(link, seconds):
    """Like capture, but ends early (and says so) when transfer2 sits under 50 RPM with power over 0.5 for STALL_SECONDS: a jammed ball."""
    link.capture_t = []
    start = time.monotonic()
    stalled = False
    while time.monotonic() - start < seconds:
        time.sleep(0.25)
        rows = link.capture_t
        if rows:
            recent = [r for r in rows if r[0] >= rows[-1][0] - STALL_SECONDS]
            if rows[-1][0] - rows[0][0] >= STALL_SECONDS and all(abs(r[4]) < 50 and r[5] > 0.5 for r in recent):
                stalled = True
                break
    rows, link.capture_t = link.capture_t, None
    if link.ping_error:
        raise tl.LinkError(link.ping_error)
    if not rows:
        raise tl.LinkError("no transfer2 rows came back: is Shooter Test (with the transfer2 stream) the OpMode that is running?")
    if stalled:
        print(f"!! transfer2 stalled (under 50 RPM at power over 0.5 for {STALL_SECONDS:.0f} s): a ball is jammed. Rail turned off.")
    return rows


def stats(values):
    n = len(values)
    mean = sum(values) / n
    var = sum((v - mean) ** 2 for v in values) / n
    return mean, math.sqrt(var), min(values), max(values)


def cmd_status(link, args):
    print(link.hello)
    for cls in ("Transfer", "ShooterTest"):
        for k, v in link.list(cls).items():
            print(f"  {cls}.{k} = {v}")


def cmd_autotune(link, args):
    old = {k: link.get(f"Transfer.{k}") for k in ("T2_KF", "T2_KV", "T2_KP")}
    link.ok("stream on 2")
    link.capture_t = []
    link.set("ShooterTest.REMOTE_AUTOTUNE", True)
    t0 = time.monotonic()
    state = 1
    while time.monotonic() - t0 < 30:
        time.sleep(0.4)
        state = int(link.get("ShooterTest.AUTOTUNE_STATE"))
        if state in (2, 3):
            break
    rows, link.capture_t = link.capture_t, None
    if state not in (2, 3):
        raise tl.LinkError("the autotune never finished (is the wheel off, the rail off and no gamepad switch on?)")
    steps = [link.get(f"ShooterTest.AUTOTUNE_STEP_RPM[{i}]") for i in range(5)]
    print("steps (power -> settled RPM):", ", ".join(f"{p:.2f}: {r:.0f}" for p, r in zip((0.3, 0.45, 0.6, 0.75, 0.9), steps)))
    if rows:
        print("saved", save(rows, "autotune"))
    if state == 3:
        print("PROBLEM: it didn't turn or the RPM reads the wrong way. Nothing was written. Check Transfer.T2_ENCODER_REVERSED, REVERSED_2 and the encoder cable.")
        return
    new = {k: link.get(f"Transfer.{k}") for k in ("T2_KF", "T2_KV", "T2_KP")}
    print(f"lag tau = {link.get('ShooterTest.AUTOTUNE_TAU'):.3f} s")
    for k in new:
        print(f"  {k}: {old[k]} -> {new[k]}")
    print("\nJava (Transfer.java):")
    print(f"    public static double T2_KF = {new['T2_KF']:.5f};")
    print(f"    public static double T2_KV = {new['T2_KV']:.7f};")
    print(f"    public static double T2_KP = {new['T2_KP']:.6f};")


def is_remote(link):
    return "remote-tune" in str(getattr(link, "hello", ""))


def remote_off(link):
    for line in ("rail release", "wheel release"):
        try:
            link.cmd(line)
        except tl.LinkError:
            pass


def cmd_hold(link, args):
    if is_remote(link):
        return remote_hold(link, args)
    open_loop = args.mode == "open"
    was = link.get("ShooterTest.T2_ALONE_OPEN_LOOP")
    link.ok("stream on 2")
    try:
        link.set("ShooterTest.T2_ALONE_OPEN_LOOP", open_loop)
        link.set("ShooterTest.REMOTE_T2_ALONE", True)
        time.sleep(1.5)            # spin up
        rows = capture(link, args.seconds)
    finally:
        all_off(link)
        try:
            link.set("ShooterTest.T2_ALONE_OPEN_LOOP", was)
        except tl.LinkError:
            pass
    rpm = stats([r[4] for r in rows])
    power = stats([r[5] for r in rows])
    volts = stats([r[6] for r in rows])
    print(f"transfer2 alone, {args.mode} loop, {len(rows)} rows")
    print(f"  RPM    mean {rpm[0]:.0f}  std {rpm[1]:.0f}  min {rpm[2]:.0f}  max {rpm[3]:.0f}   (target {rows[-1][3]:.0f})")
    print(f"  power  mean {power[0]:.3f}  std {power[1]:.3f}   battery {volts[0]:.2f} V")
    print("  saved", save(rows, f"hold-{args.mode}"))


def dips(rows):
    """Times where the wheel RPM fell DIP_RPM under its highest value of the last 0.3 s: one per ball."""
    out, in_dip, bottom = [], False, 0
    for i, r in enumerate(rows):
        recent = [x[2] for x in rows[max(0, i - 15):i + 1]]
        if in_dip:
            bottom = min(bottom, r[2])
            if r[2] > bottom + DIP_RPM / 2:
                in_dip = False
        elif r[2] < max(recent) - DIP_RPM:
            in_dip, bottom = True, r[2]
            out.append(i)
    return out


def remote_hold(link, args):
    """Remote Tune: transfer2 alone (intake and transfer off), open loop at --power or closed loop at --rpm."""
    open_loop = args.mode == "open"
    link.ok("stream on 2")
    try:
        if open_loop:
            link.cmd(f"rail transfer2 {args.power}")
        else:
            link.cmd(f"rail rpm {args.rpm if args.rpm else link.get('Transfer.T2_SHOOT_RPM')}")
        time.sleep(1.5)
        rows = capture_guarded(link, args.seconds)
    finally:
        remote_off(link)
    rpm = stats([r[4] for r in rows])
    power = stats([r[5] for r in rows])
    volts = stats([r[6] for r in rows])
    print(f"transfer2 alone, {args.mode} loop, {len(rows)} rows")
    print(f"  RPM    mean {rpm[0]:.0f}  std {rpm[1]:.0f}  min {rpm[2]:.0f}  max {rpm[3]:.0f}   (target {rows[-1][3]:.0f})")
    print(f"  power  mean {power[0]:.3f}  std {power[1]:.3f}   battery {volts[0]:.2f} V")
    print("  saved", save(rows, f"hold-{args.mode}"))


def fit_gains(points):
    """Least squares of battery-scaled power against RPM: (kF, kV, rms power error). points: (power, rpm, volts)."""
    n = len(points)
    xs = [p[1] for p in points]
    ys = [p[0] * 12.0 / p[2] for p in points]
    sx, sy = sum(xs), sum(ys)
    sxx = sum(x * x for x in xs)
    sxy = sum(x * y for x, y in zip(xs, ys))
    kv = (n * sxy - sx * sy) / (n * sxx - sx * sx)
    kf = (sy - kv * sx) / n
    rms = math.sqrt(sum((y - (kf + kv * x)) ** 2 for x, y in zip(xs, ys)) / n)
    return kf, kv, rms


def cmd_sweep(link, args):
    if not is_remote(link):
        raise tl.LinkError("sweep needs Remote Tune (rail commands); in Shooter Test use autotune")
    link.ok("stream on 2")
    points = []
    try:
        for p in args.powers:
            link.cmd(f"rail transfer2 {p}")
            time.sleep(1.5)
            rows = capture_guarded(link, args.seconds)
            rpm, std = stats([r[4] for r in rows])[:2]
            volts = stats([r[6] for r in rows])[0]
            points.append((p, rpm, volts))
            print(f"  power {p:.2f}: {rpm:6.0f} RPM (std {std:.0f}), {volts:.2f} V", flush=True)
            if rpm < 50 and p > 0.5:
                print("  !! stalled: stopping the sweep")
                break
    finally:
        remote_off(link)
    usable = [pt for pt in points if pt[1] > 150]
    if len(usable) < 3:
        print("not enough points above the breakaway speed to fit")
        return
    kf, kv, rms = fit_gains(usable)
    print(f"fit over {len(usable)} powers: kF {kf:.4f}  kV {kv:.6f}   (rms {rms:.3f} power, about {rms / kv:.0f} RPM)")
    print(f"  starting kP: {kv * 1.7:.6f} (a rule of thumb, kV x 1.7; tune it with a ball in)")
    print("  Java:")
    print(f"    public static double T2_KF = {kf:.4f};")
    print(f"    public static double T2_KV = {kv:.6f};")
    if args.apply:
        link.set("Transfer.T2_KF", kf)
        link.set("Transfer.T2_KV", kv)
        print("  written to the robot (live): copy them into Transfer.java")


def remote_feed(link, args):
    """Remote Tune: wheel on, the rail at the powers given, you feed balls; same report as Shooter Test's balls."""
    t2rpm = args.t2rpm if args.t2rpm else link.get("Transfer.T2_SHOOT_RPM")
    link.ok("stream on 2")
    try:
        link.cmd(f"wheel target {args.rpm}")
        print(f"wheel on at {args.rpm:.0f} RPM, waiting for it...", flush=True)
        t0 = time.monotonic()
        while time.monotonic() - t0 < 25:
            time.sleep(0.3)
            row = link.latest_t
            if row and abs(row[2] - args.rpm) < 100:
                break
        else:
            raise tl.LinkError("the wheel never got within 100 RPM of the target")
        link.cmd(f"rail intake {args.intake}")
        link.cmd(f"rail transfer {args.transfer}")
        if args.closed:
            link.cmd(f"rail rpm {t2rpm}")
        else:
            link.cmd(f"rail transfer2 {args.power}")
        mode = f"closed loop {t2rpm:.0f} RPM" if args.closed else f"open loop {args.power}"
        print(f"rail on (intake {args.intake}, transfer {args.transfer}, transfer2 {mode}). Feed balls now: {args.seconds:.0f} s", flush=True)
        rows = capture_guarded(link, args.seconds)
    finally:
        remote_off(link)
    print("saved", save(rows, f"feed-{'closed' if args.closed else 'open'}-{int(args.rpm)}"))
    report_balls(rows)


def report_balls(rows):
    found = dips(rows)
    print(f"{len(found)} wheel dips (one per ball that reached the wheel)")
    mean, std, low, high = stats([r[4] for r in rows])
    print(f"transfer2 RPM over the run: mean {mean:.0f}  min {low:.0f}  max {high:.0f}   power mean {stats([r[5] for r in rows])[0]:.3f}")
    for n, i in enumerate(found, 1):
        window = rows[max(0, i - 5):i + 10]
        print(f"  ball {n} at {rows[i][0] - rows[0][0]:.2f} s: wheel {rows[i][2]:.0f} RPM, "
              f"transfer2 {stats([w[4] for w in window])[0]:.0f} mean, down to {min(w[4] for w in window):.0f}")
    if len(found) >= 2:
        gaps = [rows[b][0] - rows[a][0] for a, b in zip(found, found[1:])]
        print("  gaps between balls (s):", ", ".join(f"{g:.2f}" for g in gaps))


def cmd_watch(link, args):
    """Move Shot Tune (the real Robot, driven like Main TeleOp): only reads. Prints a timeline of what transfer2 was told and did."""
    link.ok("stream on 2")
    print(f"watching {args.seconds:.0f} s: load, fill, shoot as you would in a match.", flush=True)
    rows = capture_watch(link, args.seconds)
    print("saved", save(rows, "watch"))
    # Timeline: a line each time transfer2's power or the rail flag changes.
    print("  time   t2_power  rail  t2_rpm  wheel_rpm  volts")
    last = None
    for r in rows:
        key = (round(r[5], 1), int(r[7]))
        if key != last:
            print(f"  {r[0] - rows[0][0]:6.2f}  {r[5]:+7.2f}  {int(r[7]):4d}  {r[4]:6.0f}  {r[2]:9.0f}  {r[6]:5.2f}")
            last = key
    found = dips(rows)
    print(f"{len(found)} wheel dips (one per ball that reached the wheel)")
    for n, i in enumerate(found, 1):
        window = rows[max(0, i - 5):i + 10]
        print(f"  ball {n} at {rows[i][0] - rows[0][0]:.2f} s: wheel {rows[i][2]:.0f} RPM, "
              f"transfer2 {stats([w[4] for w in window])[0]:.0f} mean, down to {min(w[4] for w in window):.0f}")
    if len(found) >= 2:
        gaps = [rows[b][0] - rows[a][0] for a, b in zip(found, found[1:])]
        print("  gaps between balls (s):", ", ".join(f"{g:.2f}" for g in gaps))
    stuck = [r for r in rows if r[5] > 0.5 and abs(r[4]) < 50]
    if stuck:
        print(f"  transfer2 pushed over 0.5 power but read under 50 RPM in {len(stuck)} rows ({len(stuck) * 0.05:.1f} s about): stalled")


def capture_watch(link, seconds):
    link.capture_t = []
    time.sleep(seconds)
    rows, link.capture_t = link.capture_t, None
    if link.ping_error:
        raise tl.LinkError(link.ping_error)
    if not rows:
        raise tl.LinkError("no transfer2 rows came back: is Move Shot Tune (with the transfer2 stream) the OpMode that is running?")
    return rows


def cmd_balls(link, args):
    if is_remote(link):
        return remote_feed(link, args)
    was_closed = link.get("Transfer.T2_CLOSED_LOOP")
    link.ok("stream on 2")
    try:
        link.set("Transfer.T2_CLOSED_LOOP", bool(args.closed))
        link.set("ShooterTest.TARGET_RPM", float(args.rpm))
        link.set("ShooterTest.REMOTE_WHEEL", True)
        print(f"wheel on at {args.rpm:.0f} RPM, waiting for it...")
        t0 = time.monotonic()
        while time.monotonic() - t0 < 25:
            time.sleep(0.3)
            row = link.latest_t
            if row and abs(row[2] - args.rpm) < 100:
                break
        else:
            raise tl.LinkError("the wheel never got within 100 RPM of the target")
        link.set("ShooterTest.REMOTE_RAIL", True)
        print(f"rail on ({'closed' if args.closed else 'open'} loop transfer2). Feed balls now: {args.seconds:.0f} s")
        rows = capture_guarded(link, args.seconds)
    finally:
        all_off(link)
        try:
            link.set("Transfer.T2_CLOSED_LOOP", was_closed)
        except tl.LinkError:
            pass
    print("saved", save(rows, f"balls-{'closed' if args.closed else 'open'}-{int(args.rpm)}"))
    found = dips(rows)
    print(f"{len(found)} wheel dips (one per ball that reached the wheel)")
    t2 = [r[4] for r in rows]
    mean, std, low, high = stats(t2)
    print(f"transfer2 RPM over the run: mean {mean:.0f}  min {low:.0f}  max {high:.0f}   power mean {stats([r[5] for r in rows])[0]:.3f}")
    for n, i in enumerate(found, 1):
        window = rows[max(0, i - 5):i + 10]
        print(f"  ball {n} at {rows[i][0] - rows[0][0]:.2f} s: wheel {rows[i][2]:.0f} RPM, "
              f"transfer2 {stats([w[4] for w in window])[0]:.0f} mean, down to {min(w[4] for w in window):.0f}")
    if len(found) >= 2:
        gaps = [rows[b][0] - rows[a][0] for a, b in zip(found, found[1:])]
        print("  gaps between balls (s):", ", ".join(f"{g:.2f}" for g in gaps))


# ---------------------------------------------------------------- a fake robot for --selftest

class Fake(socketserver.StreamRequestHandler):
    values = {}

    def handle(self):
        v = Fake.values
        self.wfile.write(b"hello tunelink 1 fake\n")
        streaming = [False]
        lock = threading.Lock()

        def write(text):
            with lock:
                self.wfile.write((text + "\n").encode())

        def streamer():
            t = 0.0
            while True:
                time.sleep(0.02)
                t += 0.02
                if not streaming[0]:
                    continue
                wheel_on = v["ShooterTest.REMOTE_WHEEL"]
                rail = v["ShooterTest.REMOTE_RAIL"]
                alone = v["ShooterTest.REMOTE_T2_ALONE"]
                wheel = v["ShooterTest.TARGET_RPM"] if wheel_on else 0
                if wheel_on and rail and int(t * 2.5) % 2 == 0 and (t * 2.5) % 1 < 0.2:
                    wheel -= 300
                t2 = 3900 if alone else (3500 if rail and wheel_on else 0)
                try:
                    write(f"t {t:.4f},{wheel:.1f},{wheel:.1f},0.0,{t2:.1f},0.8,12.0,{int(rail)},{int(wheel_on)}")
                except (OSError, ValueError):
                    return
        threading.Thread(target=streamer, daemon=True).start()
        t_start = [None]
        for raw in self.rfile:
            parts = raw.decode().split()
            if not parts:
                continue
            if parts[0] == "ping":
                write("ok pong 1 5")
            elif parts[0] == "stream":
                streaming[0] = parts[1] == "on"
                write("ok")
            elif parts[0] == "get":
                if parts[1] == "ShooterTest.AUTOTUNE_STATE" and t_start[0] and time.monotonic() - t_start[0] > 1.0:
                    v["ShooterTest.AUTOTUNE_STATE"] = 2
                write(f"ok {parts[1]}={self.fmt(v.get(parts[1], 0.0))}")
            elif parts[0] == "set":
                val = {"true": True, "false": False}.get(parts[2], None)
                v[parts[1]] = val if val is not None else float(parts[2])
                if parts[1] == "ShooterTest.REMOTE_AUTOTUNE" and val:
                    t_start[0] = time.monotonic()
                    v["ShooterTest.AUTOTUNE_STATE"] = 1
                    v["Transfer.T2_KF"], v["Transfer.T2_KV"], v["Transfer.T2_KP"] = 0.05, 0.00018, 0.0004
                write(f"ok {parts[1]}={self.fmt(v[parts[1]])}")
            elif parts[0] == "list":
                write(f"ok {parts[1]} " + " ".join(f"{k.split('.')[1]}={self.fmt(x)}" for k, x in v.items() if k.startswith(parts[1] + ".")))
            else:
                write("err unknown")

    @staticmethod
    def fmt(x):
        return str(x).lower() if isinstance(x, bool) else repr(x)


def selftest():
    names = [f"ShooterTest.{s}" for s in SWITCHES] + ["ShooterTest.T2_ALONE_OPEN_LOOP", "ShooterTest.TARGET_RPM",
            "ShooterTest.AUTOTUNE_STATE", "ShooterTest.AUTOTUNE_TAU", "Transfer.T2_CLOSED_LOOP", "Transfer.T2_KF",
            "Transfer.T2_KV", "Transfer.T2_KP"] + [f"ShooterTest.AUTOTUNE_STEP_RPM[{i}]" for i in range(5)]
    Fake.values = {n: (False if n.rsplit(".", 1)[1].startswith(("REMOTE", "T2_ALONE", "T2_CLOSED")) else 1000.0) for n in names}
    Fake.values["ShooterTest.AUTOTUNE_STATE"] = 0
    server = socketserver.ThreadingTCPServer(("127.0.0.1", 0), Fake)
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    link = tl.Link("127.0.0.1", server.server_address[1])
    try:
        cmd_status(link, None)
        cmd_autotune(link, None)
        cmd_hold(link, argparse.Namespace(mode="open", seconds=1.0))
        cmd_balls(link, argparse.Namespace(rpm=3200.0, seconds=2.0, closed=True))
        assert not any(Fake.values[f"ShooterTest.{s}"] for s in SWITCHES), "switches must end off"
    finally:
        link.close()
        server.shutdown()
    print("selftest ok")


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--host", default=tl.DEFAULT_HOST)
    p.add_argument("--port", type=int, default=tl.DEFAULT_PORT)
    p.add_argument("--adb-forward", action="store_true")
    p.add_argument("--selftest", action="store_true")
    sub = p.add_subparsers(dest="command")
    sub.add_parser("status")
    sub.add_parser("autotune")
    h = sub.add_parser("hold")
    h.add_argument("--mode", choices=("open", "closed"), default="open")
    h.add_argument("--seconds", type=float, default=4.0)
    h.add_argument("--power", type=float, default=0.8, help="Remote Tune, open loop: transfer2 power (default 0.8)")
    h.add_argument("--rpm", type=float, help="Remote Tune, closed loop: transfer2 RPM (default: Transfer.T2_SHOOT_RPM)")
    w = sub.add_parser("watch")
    w.add_argument("--seconds", type=float, default=40.0)
    b = sub.add_parser("balls")
    b.add_argument("--rpm", type=float, required=True)
    b.add_argument("--seconds", type=float, default=20.0)
    b.add_argument("--closed", action="store_true")
    b.add_argument("--intake", type=float, default=1.0, help="Remote Tune: intake power (default 1.0)")
    b.add_argument("--transfer", type=float, default=1.0, help="Remote Tune: transfer power (default 1.0)")
    b.add_argument("--power", type=float, default=0.8, help="Remote Tune, open loop: transfer2 power (default 0.8)")
    b.add_argument("--t2rpm", type=float, help="Remote Tune, closed loop: transfer2 RPM (default: Transfer.T2_SHOOT_RPM)")
    sw = sub.add_parser("sweep", help="Remote Tune: transfer2 open loop at several powers, no balls, fits kF and kV")
    sw.add_argument("--powers", type=lambda s: [float(x) for x in s.split(",")], default=[0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0])
    sw.add_argument("--seconds", type=float, default=6.0, help="per power, after 1.5 s of spin-up")
    sw.add_argument("--apply", action="store_true", help="write the fitted T2_KF and T2_KV to the robot (copy them into Transfer.java)")
    args = p.parse_args(argv)
    if args.selftest:
        return selftest()
    if not args.command:
        p.error("give a command")
    link = tl.connect(args)
    try:
        {"status": cmd_status, "autotune": cmd_autotune, "hold": cmd_hold, "balls": cmd_balls, "watch": cmd_watch,
         "sweep": cmd_sweep}[args.command](link, args)
    except KeyboardInterrupt:
        print("stopped")
    finally:
        all_off(link)
        link.close()


if __name__ == "__main__":
    try:
        main()
    except tl.LinkError as e:
        sys.exit(f"error: {e}")
