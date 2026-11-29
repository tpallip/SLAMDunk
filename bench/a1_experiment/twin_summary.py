"""Per-cell metrics of twin batches from twin_batch.py.

    python3 bench/a1_experiment/twin_summary.py <model> [--dir logs/...] [--out file.csv]

One row per run, then mean / sd / range per cell. The line offset is at
DN3 (41.5 mm ahead of the axle), from the twin's true pose, so it works for
point sensors too. sensor_rms is the same offset estimated from the
readings with tools/line_position.py, as for the robot (unreliable with
point sensors, which read only 0 or 1).
"""
import argparse
import csv
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))
import line_position as lp
import path_error as pe

CFG = lp.settings(ROOT / "config" / "lokum.json")
COURSE = np.loadtxt(ROOT / "bench/path_reproduction/course_a4x6/course_centreline.csv",
                    delimiter=",", skiprows=1)
SENSOR_R = 41.5
# axle on the end pad: 50 mm back from the line's end
END_PAD = (COURSE[-1, 1] - 50 * math.cos(COURSE[-1, 3]), COURSE[-1, 2] - 50 * math.sin(COURSE[-1, 3]))


def true_offset(d, a, b):
    """Line offset at DN3 (+ = line to the robot's left)."""
    x, y, t = d["true_x_mm"][a:b], d["true_y_mm"][a:b], d["true_theta_rad"][a:b]
    sx, sy = x + SENSOR_R * np.cos(t), y + SENSOR_R * np.sin(t)
    i = np.argmin((COURSE[None, :, 1] - sx[:, None]) ** 2 + (COURSE[None, :, 2] - sy[:, None]) ** 2, axis=1)
    dx, dy = COURSE[i, 1] - sx, COURSE[i, 2] - sy
    return -np.sin(t) * dx + np.cos(t) * dy


def losses(d, a, b):
    """Search spins: PWM -35/+35 or +35/-35."""
    pl, pr = d["pwm_left"][a:b], d["pwm_right"][a:b]
    spin = (np.abs(pl) == 35) & (pl == -pr)
    return int(np.sum(np.diff(np.r_[0, spin.astype(int)]) == 1))


def rms(v):
    v = v[np.isfinite(v)]
    return math.sqrt(np.mean(v ** 2)) if len(v) else float("nan")


def score(path):
    d = pe.load(path)
    a, b = pe.section(d, "signal")
    _, off = pe.offsets(d, a, b, CFG)
    pad_mm = math.hypot(d["true_x_mm"][b - 1] - END_PAD[0], d["true_y_mm"][b - 1] - END_PAD[1])
    pl, pr = np.abs(d["pwm_left"][a:b]), np.abs(d["pwm_right"][a:b])
    return {
        "true_rms_mm": rms(true_offset(d, a, b)),
        "sensor_rms_mm": rms(off),
        "losses": losses(d, a, b),
        "end_pad": int(b < len(d["signal"]) and pad_mm < 30),
        "time_s": (b - a) / 100,
        "pwm100_pct": 100 * np.mean(np.maximum(pl, pr) >= 100),
    }


def main():
    p = argparse.ArgumentParser()
    p.add_argument("model")
    p.add_argument("--out", type=Path)
    p.add_argument("--dir", type=Path, default=ROOT / "logs/a1_experiment/twin")
    args = p.parse_args()

    rows = []
    for cell_dir in sorted(d for d in (args.dir / args.model).iterdir() if d.is_dir()):
        for f in sorted(cell_dir.glob("seed*.csv"), key=lambda f: int(f.stem[4:])):
            rows.append({"cell": cell_dir.name, "seed": int(f.stem[4:]), **score(f)})
    if args.out:
        with open(args.out, "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows({k: round(v, 3) if isinstance(v, float) else v for k, v in r.items()} for r in rows)

    print(f"{'cell':12s} {'n':>3s} {'true rms mm':>18s} {'sensor rms':>11s} {'losses/run':>15s} {'end pad':>8s} {'time s':>12s} {'PWM100 %':>9s}")
    for cell in dict.fromkeys(r["cell"] for r in rows):
        g = [r for r in rows if r["cell"] == cell]
        col = lambda k: np.array([r[k] for r in g], float)
        t, n = col("true_rms_mm"), len(g)
        ls = col("losses")
        print(f"{cell:12s} {n:3d} {t.mean():6.2f} ± {t.std(ddof=1):4.2f} [{t.min():4.1f}-{t.max():4.1f}]"
              f" {np.nanmean(col('sensor_rms_mm')):11.2f} {ls.mean():5.2f} [{ls.min():.0f}-{ls.max():.0f}]"
              f" {int(col('end_pad').sum()):5d}/{n:<2d} {col('time_s').mean():6.1f} ± {col('time_s').std(ddof=1):3.1f}"
              f" {col('pwm100_pct').mean():9.1f}")


if __name__ == "__main__":
    main()
