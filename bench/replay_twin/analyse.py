"""Robot replays vs twin replays of the same recordings.

    python3 bench/replay_twin/analyse.py --set dev
    python3 bench/replay_twin/analyse.py --set a1 --predict   # before the robot replays
    python3 bench/replay_twin/analyse.py --set a1

Run bench/replay_twin/run_replays.py first. Per recording:
- line offset rms (mm): the recording, each robot replay, each twin
  (twins from the true pose; the realistic twin's sensor estimate as a check),
- tracking rms (mm): off_mm, the odometry's distance from the recorded path,
  logged by the replay itself on both; free of map and placement differences,
- profile: mean line offset per 75 mm of path, twin against the mean of
  the robot's replays (rms gap and Pearson r).
- placement-free (added after the robot replays): each run's odometry path
  moved and turned onto the course centreline (start_pose.fit), rms left.
  The same for robot and twin, so it removes hand placement and the
  sensors-vs-true-pose difference; it can't see odometry error.
--predict writes the twins' numbers to predictions_<set>.csv instead.
"""
import argparse
import csv
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(ROOT / "reports/group_report"))
import path_error as pe          # noqa: E402
import make_figures as mf       # noqa: E402
import run_replays              # noqa: E402
import start_pose               # noqa: E402

HERE = Path(__file__).resolve().parent
DATA = ROOT / "reports/group_report/data/robot"
TWIN = ROOT / "logs/replay_twin"
BIN = 75


def rms(v):
    v = np.asarray(v, float)
    v = v[np.isfinite(v)]
    return float(np.sqrt(np.mean(v ** 2)))


def profile(along, off):
    edges = np.arange(0, 975, BIN)
    out = np.full(len(edges) - 1, np.nan)
    for k in range(len(out)):
        m = (along >= edges[k]) & (along < edges[k + 1]) & np.isfinite(off)
        if m.any():
            out[k] = off[m].mean()
    return out


def robot_replay(f, cfg):
    d = pe.load(f)
    a, b = pe.section(d, "driving")
    along, off = pe.offsets(d, a, b, cfg)
    return dict(line=rms(off), track=rms(d["off_mm"][a:b]), prof=profile(along, off))


def twin_replay(f):
    d = pe.load(f)
    a, b = pe.section(d, "driving")
    true = mf.true_offset(d, a, b)
    along, off = pe.offsets(d, a, b, mf.CFG_A1)  # the twin runs on lokum.json
    return dict(line=rms(true), sensor=rms(off), track=rms(d["off_mm"][a:b]), prof=profile(along, true))


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--set", choices=("dev", "a1"), default="dev")
    p.add_argument("--predict", action="store_true")
    args = p.parse_args()
    # the development runs used the A3 sensor levels, the A1 runs lokum.json's
    cfg = mf.CFG if args.set == "dev" else mf.CFG_A1
    twins = sorted(q.name for q in (TWIN / args.set).iterdir())
    recs = [rec.stem for rec, _ in run_replays.recordings(args.set)]

    if args.predict:
        out = HERE / f"predictions_{args.set}.csv"
        with open(out, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["recording", "twin", "line_rms_mm", "sensor_rms_mm", "tracking_rms_mm"])
            for name in recs:
                for t in twins:
                    r = twin_replay(TWIN / args.set / t / f"{name}.csv")
                    w.writerow([name, t, f"{r['line']:.2f}", f"{r['sensor']:.2f}", f"{r['track']:.2f}"])
                    print(f"{name:26s} {t:24s} line {r['line']:5.2f}  sensor {r['sensor']:5.2f}  tracking {r['track']:4.2f}")
        print(f"wrote {out}")
        return

    rows = []
    for name in recs:
        _, _, _, _, rec_off = mf.run_of(DATA / f"{name}.csv", cfg)
        robot = [robot_replay(f, cfg) for f in sorted((DATA / "replays").glob(f"{name}_replay?.csv"))]
        if not robot:
            print(f"{name}: no robot replays yet")
            continue
        tw = {t: twin_replay(TWIN / args.set / t / f"{name}.csv") for t in twins}
        rows.append((name, rms(rec_off), robot, tw, np.nanmean([r["prof"] for r in robot], 0)))
    if not rows:
        return

    print("line offset rms (mm): recording, robot replays, twins (true pose)")
    for name, rec, robot, tw, _ in rows:
        rr = "/".join(f"{r['line']:.1f}" for r in robot)
        print(f"  {name:26s} rec {rec:4.1f}  robot {rr:15s} "
              + "  ".join(f"{t} {tw[t]['line']:.1f}" for t in twins))

    print("\ntracking rms (mm)")
    for name, _, robot, tw, _ in rows:
        rr = "/".join(f"{r['track']:.2f}" for r in robot)
        print(f"  {name:26s} robot {rr:15s} " + "  ".join(f"{t} {tw[t]['track']:.2f}" for t in twins))

    print("\nprofile vs the mean of the robot's replays: rms gap mm, r")
    for name, _, robot, tw, rp in rows:
        parts = []
        for t in twins:
            q = tw[t]["prof"]
            m = np.isfinite(rp) & np.isfinite(q)
            parts.append(f"{t} {rms(q[m] - rp[m]):.1f} r {np.corrcoef(q[m], rp[m])[0, 1]:+.2f}")
        if len(robot) >= 2:
            a, b = robot[0]["prof"], robot[1]["prof"]
            m = np.isfinite(a) & np.isfinite(b)
            parts.append(f"(robot 1 vs 2: {rms(a[m] - b[m]):.1f}, r {np.corrcoef(a[m], b[m])[0, 1]:+.2f})")
        print(f"  {name:26s} " + "  ".join(parts))

    print("\nsummary over recordings")
    rob = np.array([np.mean([r["line"] for r in robot]) for _, _, robot, _, _ in rows])
    rec = np.array([r[1] for r in rows])
    print(f"  recordings {rec.mean():.2f} mm; robot replays {rob.mean():.2f} mm "
          f"(replay - recording, paired: {np.mean(rob - rec):+.2f} mm); "
          f"tracking {np.mean([np.mean([r['track'] for r in robot]) for _, _, robot, _, _ in rows]):.2f} mm")
    for t in twins:
        line = np.array([tw[t]["line"] for _, _, _, tw, _ in rows])
        track = np.mean([tw[t]["track"] for _, _, _, tw, _ in rows])
        inside = sum(min(r["line"] for r in robot) <= tw[t]["line"] <= max(r["line"] for r in robot)
                     for _, _, robot, tw, _ in rows)
        print(f"  {t:24s} line {line.mean():.2f} (bias {np.mean(line - rob):+.2f}, mean |error| "
              f"{np.mean(abs(line - rob)):.2f}, inside the robot's range {inside}/{len(rows)}), tracking {track:.2f}")

    print("\nplacement-free: odometry path fitted onto the centreline, rms mm")
    geo = {"robot": [], **{t: [] for t in twins if "fitted" in t}}
    for name, _, _, _, _ in rows:
        rec = start_pose.fit(DATA / f"{name}.csv")[2]
        reps = [start_pose.fit(f, "driving") for f in sorted((DATA / "replays").glob(f"{name}_replay?.csv"))]
        geo["robot"].append(np.mean([r[2] for r in reps]))
        tw = {t: start_pose.fit(TWIN / args.set / t / f"{name}.csv", "driving")[2] for t in geo if t != "robot"}
        for t, v in tw.items():
            geo[t].append(v)
        print(f"  {name:26s} recording {rec:.1f}  robot " + "/".join(f"{r[2]:.1f}" for r in reps)
              + " (start " + "/".join(f"{r[0][2]:+.1f}" for r in reps) + " deg)  "
              + "  ".join(f"{t} {v:.1f}" for t, v in tw.items()))
    rob_g = np.array(geo.pop("robot"))
    print(f"  robot replays {rob_g.mean():.2f}")
    for t, v in geo.items():
        v = np.array(v)
        print(f"  {t:24s} {v.mean():.2f} (bias {np.mean(v - rob_g):+.2f}, mean |error| {np.mean(abs(v - rob_g)):.2f})")


if __name__ == "__main__":
    main()
