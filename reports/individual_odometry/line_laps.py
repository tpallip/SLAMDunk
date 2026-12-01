"""Held-out check of the odometry geometry on line-follower laps.

On the line course every straight points a multiple of 90 deg from the first
one, so the odometry heading on each straight, minus that, is odometry error.
The odometry is recomputed from the raw encoder counts with each geometry.
The runs (29 Oct - 12 Nov) were not used for any calibration or fit.

    python3 reports/individual_odometry/line_laps.py
"""
from pathlib import Path

import numpy as np
import pandas as pd
from scipy import stats

DATA = Path(__file__).resolve().parent / "data" / "line_laps"
N, R0 = 358.3, 16.26
# right/left radius ratio (mean radius kept at R0) and wheel separation
GEOMETRY = {"report": (1.0, 84.43), "refit": (0.9985, 84.56)}


def runs():
    d = pd.read_csv(DATA / "follower_20261029.csv")
    for name in ("new_150", "new_150_button", "new_100"):
        yield "20261029_" + name, d[d.run == name]
    for f in sorted(DATA.glob("*.csv")):
        if f.name != "follower_20261029.csv":
            yield f.stem.replace("run_", ""), pd.read_csv(f, comment="#")


def odometry(g, k, b):
    rl, rr = 2 * R0 / (1 + k), 2 * R0 * k / (1 + k)
    sl = 2 * np.pi * rl * np.diff(g.enc_left.values, prepend=g.enc_left.values[0]) / N
    sr = 2 * np.pi * rr * np.diff(g.enc_right.values, prepend=g.enc_right.values[0]) / N
    return np.degrees(np.cumsum((sr - sl) / b)), np.cumsum((sl + sr) / 2)


def straights(g, th):
    # following the line and turning under 10 deg/s over 1 s, for at least 0.6 s
    ok = np.zeros(len(th), bool)
    ok[50:-50] = np.abs(th[100:] - th[:-100]) < 10
    ok &= g.signal.values == 1
    edges = np.flatnonzero(np.diff(np.r_[0, ok.astype(int), 0]))
    return [(i, j) for i, j in zip(edges[::2], edges[1::2]) if j - i >= 60]


rows = []
for name, g in runs():
    for geo, (k, b) in GEOMETRY.items():
        th, s = odometry(g, k, b)
        segs = straights(g, th)
        h = np.array([th[i:j].mean() for i, j in segs])
        turned = np.array([th[(i + j) // 2] for i, j in segs]) - th[segs[0][0]] if segs else []
        if len(segs) < 8 or abs(turned[-1]) < 700:
            continue                      # too few straights or under 2 laps
        err = h - h[0] - 90 * np.round((h - h[0]) / 90)
        fit = np.polyfit(turned / 360, err, 1)
        rows.append({"run": name, "geometry": geo, "straights": len(segs), "laps": turned[-1] / 360,
                     "mean_speed_mm_s": (s[-1] - s[0]) / (len(g) * 0.01),
                     "drift_deg_per_lap": fit[0],
                     "scatter_deg": np.std(err - np.polyval(fit, turned / 360))})

df = pd.DataFrame(rows)
df.round(2).to_csv(DATA.parent / "line_laps_result.csv", index=False)
print(df.round(2).to_string(index=False))
for geo in GEOMETRY:
    x = df[df.geometry == geo]
    d = x.drift_deg_per_lap
    r = stats.linregress(x.mean_speed_mm_s, d)
    print(f"{geo}: {len(x)} runs, {x.laps.sum():.0f} laps, {x.mean_speed_mm_s.min():.0f}-{x.mean_speed_mm_s.max():.0f} mm/s;"
          f" drift {d.mean():+.2f} deg/lap (sd {d.std():.2f}, se {d.std() / np.sqrt(len(d)):.2f});"
          f" vs speed {r.slope * 10:+.3f} deg/lap per 10 mm/s, r {r.rvalue:.2f}, p {r.pvalue:.2f}")
