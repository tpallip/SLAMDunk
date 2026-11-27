"""Drive 20 mm straight, then a triangle, holding the heading closely.

The heading comes from the robot's odometry (theta in the telemetry). All
targets are fixed at the start, in the odometry frame, so errors don't add
up from one side to the next:

    lead-in: 20 mm straight on, then stop
    triangle: equilateral, first side straight on from the lead-in, turns
    of 120 deg at each corner (acw: left, cw: right), ending back at the
    end of the lead-in, facing the way it started

On a straight the robot is sent "cmd <v> <omega>" every telemetry record
(10 ms), with omega steering out both the heading error and the sideways
offset from the side's line (Stanley style):

    omega = k_heading * (heading_err - atan(k_offset * offset / v))

It speeds up from rest over --ramp ms and slows down for the end of the side.
A turn is the firmware's "turn" (encoder counts), then the odometry heading
is checked once the robot is still and small turns are sent until it's
within --tol deg.

Run with logger.py going (teleop and hub on):

    python tools/triangle.py
    python tools/triangle.py --side 150 --dir cw --speed 60

Saves every record with the controller's values to logs/triangle/run_NN.csv.
"""
import argparse
import csv
import json
import math
import socket
import threading
import time
from pathlib import Path

from move_test import wait_for_done
from trajectory_controller import TELEMETRY, Telemetry

HOST = "127.0.0.1"
TELEOP_PORT, HUB_PORT = 9100, 9200
ROOT = Path(__file__).resolve().parent.parent
CONFIG = ROOT / "config" / "lokum.json"
LOG_DIR = ROOT / "logs" / "triangle"

LEAD_MM = 20.0
SIDE_MM = 200.0
SPEED = 60.0          # mm/s on the straights
TURN_SPEED = 40.0     # wheel speed in turns, mm/s
K_HEADING = 4.0       # 1/s: omega per rad of heading error
K_OFFSET = 2.0        # 1/s: Stanley gain on the sideways offset
MIN_V = 45.0          # slowest forward speed while still driving, mm/s
MIN_WHEEL = 20.0      # inner wheel kept at least this fast on a straight, mm/s
DECEL = 150.0         # mm/s^2 for the slow down at the end of a side
STOP_LEAD_S = 0.06    # send the stop this many seconds of travel early (coasting)
TOL_DEG = 0.4         # turn corrections until the heading is this close
MAX_FIXES = 4
MAX_OFF_MM = 30       # give up if this far off the side's line


def parse_args():
    p = argparse.ArgumentParser(description="20 mm straight, then a triangle, holding the heading.")
    p.add_argument("--lead", type=float, default=LEAD_MM, help=f"straight before the triangle, mm (default {LEAD_MM:g})")
    p.add_argument("--side", type=float, default=SIDE_MM, help=f"triangle side, mm (default {SIDE_MM:g})")
    p.add_argument("--dir", choices=["acw", "cw"], default="acw")
    p.add_argument("--speed", type=float, default=SPEED, help=f"mm/s (default {SPEED:g})")
    p.add_argument("--turn-speed", type=float, default=TURN_SPEED, help=f"mm/s (default {TURN_SPEED:g})")
    p.add_argument("--ramp", type=float, default=300, help="speed up from rest over this many ms (default 300)")
    p.add_argument("--tol", type=float, default=TOL_DEG, help=f"heading tolerance after a turn, deg (default {TOL_DEG:g})")
    p.add_argument("--gap", type=float, default=0.5, help="pause after each side and turn, s (default 0.5)")
    p.add_argument("--out", type=Path, help="CSV to save (default logs/triangle/run_NN.csv)")
    return p.parse_args()


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def plan(start, lead, side, direction):
    """Straight segments (x0, y0, x1, y1, heading) and the heading after each corner."""
    x, y, th = start
    sign = 1 if direction == "acw" else -1
    pts = [(x, y)]
    x, y = x + lead * math.cos(th), y + lead * math.sin(th)
    pts.append((x, y))
    headings = [th, th]
    for k in range(3):
        h = th + sign * k * math.radians(120)
        x, y = x + side * math.cos(h), y + side * math.sin(h)
        pts.append((x, y))
        headings.append(h)
    segments = [(*pts[i], *pts[i + 1], headings[i + 1]) for i in range(4)]
    # after each segment: none after the lead-in, a corner after each side
    turns = [None] + [th + sign * k * math.radians(120) for k in (1, 2, 3)]
    return segments, turns


def straight_step(row, seg, v_max, t0, ramp_ms):
    """(v, omega rad/s, values) for this record, or None once the end is reached."""
    x0, y0, x1, y1, h = seg
    length = math.hypot(x1 - x0, y1 - y0)
    c, s = math.cos(h), math.sin(h)
    dx, dy = row["x_mm"] - x0, row["y_mm"] - y0
    along = c * dx + s * dy
    off = -s * dx + c * dy          # + = left of the line
    rem = length - along
    v = v_max
    if ramp_ms > 0 and row["t_ms"] - t0 < ramp_ms:
        k = (row["t_ms"] - t0) / ramp_ms
        v = max(MIN_V, v * k * k * (3 - 2 * k))
    v = min(v, max(MIN_V, math.sqrt(2 * DECEL * max(rem, 0))))
    values = {"along_mm": along, "off_mm": off, "rem_mm": rem}
    if rem <= v * STOP_LEAD_S:
        return None, values
    head_err = wrap(h - row["theta_rad"])
    omega = K_HEADING * (head_err - math.atan(K_OFFSET * off / v))
    values["head_err_deg"] = math.degrees(head_err)
    return (v, omega), values


def next_file():
    n = 1
    while (LOG_DIR / f"run_{n:02d}.csv").exists():
        n += 1
    return LOG_DIR / f"run_{n:02d}.csv"


def main():
    args = parse_args()
    cfg = json.loads(CONFIG.read_text())
    half_b = cfg["wheel_separation_mm"] / 2
    try:
        sock = socket.create_connection((HOST, TELEOP_PORT), timeout=3)
        telemetry = Telemetry(HUB_PORT)
    except OSError as e:
        print(f"can't reach the logger ({e}). Is logger.py running with teleop and hub?")
        return
    greeting = sock.recv(256).decode("utf-8", errors="replace").strip()
    if not greeting.startswith("connected"):
        print(greeting or "logger closed the connection")
        return
    send = lambda command: sock.sendall(command.encode() + b"\n")
    replies = bytearray()

    out = args.out or next_file()
    out.parent.mkdir(parents=True, exist_ok=True)
    extra = ["phase", "segment", "along_mm", "off_mm", "rem_mm", "head_err_deg", "v_cmd", "omega_deg_s"]
    f = open(out, "w", newline="")
    writer = csv.writer(f)
    writer.writerow(TELEMETRY + extra)
    state = {"phase": "start", "segment": -1, "values": {}}
    stop_rec = threading.Event()

    def record():
        while not stop_rec.is_set():
            row = telemetry.next()
            if row is None:
                continue
            vals = state["values"]
            writer.writerow([f"{row[k]:g}" for k in TELEMETRY] + [state["phase"], state["segment"]]
                            + [f"{vals[k]:.3f}" if k in vals else "" for k in extra[2:]])

    def wait_still(timeout=3.0):
        """Latest record once the encoders haven't changed for 200 ms."""
        end = time.monotonic() + timeout
        last, same, row = None, 0, None
        while time.monotonic() < end:
            row = telemetry.next()
            if row is None:
                continue
            enc = (row["enc_left"], row["enc_right"])
            same = same + 1 if enc == last else 0
            last = enc
            if same >= 20:
                break
        return row

    def heading_error(target):
        row = wait_still()
        return wrap(target - row["theta_rad"]), row

    recorder = threading.Thread(target=record, daemon=True)
    summary = []
    try:
        send("manual")
        send("set accel_mm_s2 0")   # the speed profile is done here
        time.sleep(0.5)
        row = wait_still()
        if row is None:
            print("no telemetry on the hub")
            return
        recorder.start()
        start = (row["x_mm"], row["y_mm"], row["theta_rad"])
        segments, turns = plan(start, args.lead, args.side, args.dir)
        print(f"start ({start[0]:.1f}, {start[1]:.1f}) mm, {math.degrees(start[2]):.2f} deg")

        for i, seg in enumerate(segments):
            name = "lead-in" if i == 0 else f"side {i}"
            state.update(phase="straight", segment=i)
            t0, worst_head, worst_off = None, 0.0, 0.0
            while True:
                row = telemetry.next()
                if row is None:
                    raise RuntimeError("telemetry stopped")
                t0 = row["t_ms"] if t0 is None else t0
                cmd, values = straight_step(row, seg, args.speed, t0, args.ramp)
                if cmd is None:
                    state["values"] = values
                    break
                v, omega = cmd
                # keep the inner wheel turning forwards
                max_omega = max(v - MIN_WHEEL, 0) / half_b
                omega = max(-max_omega, min(max_omega, omega))
                if abs(values["off_mm"]) > MAX_OFF_MM:
                    raise RuntimeError(f"{values['off_mm']:.0f} mm off {name}")
                worst_head = max(worst_head, abs(values["head_err_deg"]))
                worst_off = max(worst_off, abs(values["off_mm"]))
                send(f"cmd {v:.1f} {math.degrees(omega):.2f}")
                state["values"] = {**values, "v_cmd": v, "omega_deg_s": math.degrees(omega)}
            send("cmd 0 0")
            state.update(phase="stop", values={})
            err, row = heading_error(seg[4])
            _, values = straight_step(row, seg, args.speed, 0, 0)
            print(f"{name}: end {values['rem_mm']:+.1f} mm short, {values['off_mm']:+.1f} mm off, "
                  f"heading {math.degrees(err):+.2f} deg (worst on the way {worst_head:.2f} deg, {worst_off:.1f} mm)")
            summary.append((name, values["rem_mm"], values["off_mm"], math.degrees(err)))
            time.sleep(args.gap)

            target = turns[i]
            if target is None:
                continue
            state.update(phase="turn", segment=i)
            err, _ = heading_error(target)
            fixes = 0
            while abs(math.degrees(err)) > args.tol and fixes <= MAX_FIXES:
                fixes += 1
                send(f"turn {math.degrees(err):.2f} {args.turn_speed:g}")
                result = wait_for_done(sock, replies, 15)
                if result is None or not result.startswith("#I turn"):
                    raise RuntimeError(f"turn: {result or 'no reply'}")
                err, _ = heading_error(target)
            print(f"corner {i}: heading {math.degrees(err):+.2f} deg after {fixes} turn(s)")
            state.update(phase="pause", values={})
            time.sleep(args.gap)

        print("done")
        for name, rem, off, head in summary:
            print(f"  {name:8s} short {rem:+5.1f} mm  off {off:+5.1f} mm  heading {head:+.2f} deg")
    except (RuntimeError, KeyboardInterrupt) as e:
        print(f"stopped: {e or 'interrupted'}")
    finally:
        try:
            send("stop")
            send(f"set accel_mm_s2 {cfg.get('accel_mm_s2', 300):g}")
        except OSError:
            pass
        time.sleep(0.5)
        stop_rec.set()
        if recorder.is_alive():
            recorder.join(timeout=1)
        sock.close()
        f.close()
    print(f"saved {out}")


if __name__ == "__main__":
    main()
