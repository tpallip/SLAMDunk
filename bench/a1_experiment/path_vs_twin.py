"""Robot vs twin on each Part B test: path error, losses, and whether a twin breaks.

    python3 bench/a1_experiment/path_vs_twin.py                  # robot logs from run_sheet.csv
    python3 bench/a1_experiment/path_vs_twin.py --robot-model realistic   # dry run: a twin as the "robot"

Only analysis: the robot runs are done by hand (README, Part B). Robot logs
are read from logs/a1_experiment/robot/<log_name>.csv, skipping excluded
rows; twin runs from logs/a1_predictions/<model>/<test>/.

Path error between two runs: both odometry paths (signal 1, start pad to
stop), resampled every 1 mm along the path; for each point the distance to
the other path; rms over both directions. Robot run-to-run uses the 3 robot
pairs, robot-to-twin all 3 x 3 pairs.

A twin breaks on a test if (README, B1/B2):
- path: robot-to-twin path error > 2 x the robot's run-to-run error, or
- losses: the robot loses the line in >= 2 of its runs and the twin in
  none, or the other way round.

Also (README, Statistics): whether the twin's mean losses and mean offset
rms lie inside the range of the robot's runs ("in" / "low" / "high").
Offset rms is the sensor-based one for both, so they compare like for like.
"""
import argparse
import csv
import itertools
import math
import sys
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(HERE))
import line_position as lp
import path_error as pe
from twin_batch import CELLS
from twin_summary import losses, rms

CFG = lp.settings(ROOT / "config" / "lokum.json")
ROBOT_DIR = ROOT / "logs/a1_experiment/robot"
TWIN_DIR = ROOT / "logs/a1_predictions"
STEP_MM = 1.0


class Run:
    """One run's odometry path and line behaviour."""

    def __init__(self, path):
        d = pe.load(path)
        a, b = pe.section(d, "signal")
        # the robot doesn't reset its odometry on start, so put each path in
        # its own start frame (the pose when the follower starts, on the pad)
        x, y = d["x_mm"][a:b] - d["x_mm"][a], d["y_mm"][a:b] - d["y_mm"][a]
        c, s = math.cos(-d["theta_rad"][a]), math.sin(-d["theta_rad"][a])
        self.path = resample(c * x - s * y, s * x + c * y)
        self.tree = cKDTree(self.path)
        self.losses = losses(d, a, b)
        _, off = pe.offsets(d, a, b, CFG)
        self.offset_rms = rms(off)
        self.time_s = (b - a) / 100


def resample(x, y):
    """Points every STEP_MM along the path."""
    s = np.r_[0, np.cumsum(np.hypot(np.diff(x), np.diff(y)))]
    keep = np.r_[True, np.diff(s) > 0]
    s, x, y = s[keep], x[keep], y[keep]
    t = np.arange(0, s[-1], STEP_MM)
    return np.column_stack([np.interp(t, s, x), np.interp(t, s, y)])


def path_error(r1, r2):
    """rms distance between two paths, both directions."""
    d12, _ = r2.tree.query(r1.path)
    d21, _ = r1.tree.query(r2.path)
    return math.sqrt(np.mean(np.r_[d12, d21] ** 2))


def mean_pair_error(pairs):
    e = [path_error(a, b) for a, b in pairs]
    return float(np.mean(e)) if e else float("nan")


def robot_runs(test):
    """Robot runs of a test from the run sheet (excluded rows skipped)."""
    runs = []
    with open(HERE / "run_sheet.csv", newline="") as fh:
        for row in csv.DictReader(fh):
            if row["test"] != test or row["group"] == "warmup" or row["excluded"].strip():
                continue
            f = ROBOT_DIR / f"{row['log_name']}.csv"
            if f.exists():
                runs.append(Run(f))
    return runs


def twin_runs(model, test):
    return [Run(f) for f in sorted((TWIN_DIR / model / test).glob("seed*.csv"))]


def breaks(robot, twin, robot_spread, twin_error):
    """Which criterion, if any, says the twin breaks."""
    why = []
    if np.isfinite(robot_spread) and twin_error > 2 * robot_spread:
        why.append("path")
    r_lost = sum(r.losses > 0 for r in robot)
    t_lost = sum(t.losses > 0 for t in twin)
    if (r_lost >= 2 and t_lost == 0) or (t_lost >= 2 and r_lost == 0):
        why.append("losses")
    return "+".join(why) or "-"


def in_range(value, robot_values):
    lo, hi = min(robot_values), max(robot_values)
    return "low" if value < lo else "high" if value > hi else "in"


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--models", nargs="*", default=["ideal", "realistic"])
    p.add_argument("--robot-model", help="dry run: use this twin model's seeds as the robot")
    p.add_argument("--out", type=Path, default=HERE / "results" / "path_vs_twin.csv")
    args = p.parse_args()

    rows = []
    for test in CELLS:
        robot = twin_runs(args.robot_model, test) if args.robot_model else robot_runs(test)
        if not robot:
            continue
        spread = mean_pair_error(itertools.combinations(robot, 2))
        row = {
            "test": test,
            "robot_n": len(robot),
            "robot_offset_rms_mm": np.mean([r.offset_rms for r in robot]),
            "robot_losses": np.mean([r.losses for r in robot]),
            "robot_runs_lost": sum(r.losses > 0 for r in robot),
            "robot_time_s": np.mean([r.time_s for r in robot]),
            "robot_spread_mm": spread,
        }
        for m in args.models:
            twin = twin_runs(m, test)
            err = mean_pair_error(itertools.product(robot, twin))
            row[f"{m}_path_err_mm"] = err
            row[f"{m}_ratio"] = err / spread if spread > 0 else float("nan")
            row[f"{m}_losses"] = np.mean([t.losses for t in twin])
            row[f"{m}_breaks"] = breaks(robot, twin, spread, err)
            row[f"{m}_offset_rms_mm"] = np.mean([t.offset_rms for t in twin])
            row[f"{m}_losses_range"] = in_range(row[f"{m}_losses"], [r.losses for r in robot])
            row[f"{m}_offset_range"] = in_range(row[f"{m}_offset_rms_mm"], [r.offset_rms for r in robot])
        rows.append(row)

    if not rows:
        raise SystemExit(f"no robot logs found in {ROBOT_DIR}")
    if args.robot_model:
        args.out = args.out.with_name(f"dryrun_{args.robot_model}.csv")
    args.out.parent.mkdir(exist_ok=True)
    with open(args.out, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows({k: round(v, 3) if isinstance(v, float) else v for k, v in r.items()} for r in rows)

    head = f"{'test':12s} {'n':>2s} {'rms':>5s} {'loss':>5s} {'spread':>6s}"
    for m in args.models:
        head += f" | {m[:9]:>9s} err  ratio  loss  breaks  rms   loss/rms vs robot"
    print(head)
    for r in rows:
        line = (f"{r['test']:12s} {r['robot_n']:2d} {r['robot_offset_rms_mm']:5.2f} {r['robot_losses']:5.1f}"
                f" {r['robot_spread_mm']:6.2f}")
        for m in args.models:
            line += (f" | {r[f'{m}_path_err_mm']:13.2f} {r[f'{m}_ratio']:6.1f} {r[f'{m}_losses']:5.1f}"
                     f"  {r[f'{m}_breaks']:6s} {r[f'{m}_offset_rms_mm']:5.2f}"
                     f"  {r[f'{m}_losses_range']:>4s}/{r[f'{m}_offset_range']:<4s}")
        print(line)
    speed = [r for r in rows if r["test"] in ("v120", "v130", "v140", "v150", "v160", "v170")]
    for m in args.models:
        first = next((r["test"] for r in speed if r[f"{m}_breaks"] != "-"), None)
        print(f"{m}: break speed {first or 'none up to 170'}")
    print("saved", args.out)


if __name__ == "__main__":
    main()
