"""Figures and numbers for the individual odometry report.

Fig 1: wheel radius and separation from the 250 mm straights and 10-turn spins
(hand readings from bench/geometry/geometry.md, 2026-10-23).
Fig 2: square benchmark, measured vs odometry heading per lap
(logs/odom_rectangle/, 2026-11-19).

    python3 reports/individual_odometry/make_figures.py
"""
import csv
import math
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
LOGS = ROOT / "logs"
OUT = Path(__file__).resolve().parent / "figures"
OUT.mkdir(exist_ok=True)

N = 358.3
R_OLD, B_OLD = 16.0, 84.0      # geometry on the robot during the calibration runs
R0, B0 = 16.26, 84.43          # calibrated geometry, used for the square
COL = {"acw": "#1f6fb4", "cw": "#d9622b", "fwd": "#1f6fb4", "rev": "#d9622b"}

plt.rcParams.update({"font.family": "sans-serif", "font.size": 7, "axes.spines.top": False,
                     "axes.spines.right": False, "legend.frameon": False})
wrap = lambda a: (a + np.pi) % (2 * np.pi) - np.pi


# ---- calibration runs (bench/geometry/geometry.md)
# straights: encoder L, R mm (at r = 16.0), front and back end points; start centre (-317, 0)
STRAIGHTS = {
    "fwd250_03": ("fwd", 250.6, 249.7, (-15, 1.5), (-111, 1.5)),
    "fwd250_04": ("fwd", 252.5, 249.7, (-15, -6), (-110, -1)),
    "fwd250_05": ("fwd", 249.4, 251.1, (-15, -6), (-111, -4.5)),
    "back250_01": ("rev", 251.4, 249.4, (-108, 2), (-13, 6)),
    "back250_02": ("rev", 250.8, 250.6, (-110, 0), (-14, 0)),
    "back250_03": ("rev", 252.0, 250.3, (-109, -3), (-14, -2.5)),
}
# spins: encoder angle (deg, b = 84.0), heading past the start read from the marks
SPINS = {"spin10_ccw_01": (3599.7, 41.3), "spin10_ccw_02": (3601.2, 40.6), "spin10_cw_01": (-3600.4, -39.5)}

r_est = {}
for name, (d, el, er, f, b) in STRAIGHTS.items():
    cx = (f[0] + b[0]) / 2
    travel = abs(cx - (-317))
    r_est[name] = (d, R_OLD * travel / ((el + er) / 2))
r_all = np.array([v for _, v in r_est.values()])
scale = np.median(r_all) / R_OLD

b_est = {}
for name, (enc, past) in SPINS.items():
    true = math.copysign(3600, enc) + past           # 10 whole turns plus the offset past the start
    b_est[name] = B_OLD * enc / true * scale        # b at the calibrated radius
b_all = np.array(list(b_est.values()))

print("radius per straight run (mm):", {k: round(v, 3) for k, (_, v) in r_est.items()})
print(f"  median {np.median(r_all):.3f}, mean {r_all.mean():.3f} sd {r_all.std(ddof=1):.3f}")
for d in ("fwd", "rev"):
    v = [x for dd, x in r_est.values() if dd == d]
    print(f"  {d}: mean {np.mean(v):.3f}")
print("separation per spin (mm, at r = 16.26):", {k: round(v, 2) for k, v in b_est.items()})
print(f"  mean {b_all.mean():.2f} sd {b_all.std(ddof=1):.2f}")


# ---- square benchmark (same processing as notes/odometry_report/make_figures.py)
STAMPS = {"acw_02": "213348", "acw_03": "214022", "acw_04": "214337", "acw_05": "214639", "acw_06": "214849",
          "cw_02": "220014", "cw_03": "220239", "cw_04": "220526", "cw_05": "220737", "cw_06": "220923"}


def pose(front, back):
    (fx, fy), (bx, by) = front, back
    return np.array([(fx + bx) / 2, (fy + by) / 2, math.atan2(fy - by, fx - bx)])


def in_start_frame(s, e):
    c, sn = math.cos(s[2]), math.sin(s[2])
    dx, dy = e[0] - s[0], e[1] - s[1]
    return np.array([c * dx + sn * dy, -sn * dx + c * dy, wrap(e[2] - s[2])])


starts, ends = {}, {}
for r in csv.DictReader(open(LOGS / "odom_rectangle" / "measurements.csv")):
    pts = ((float(r["front_x"]), float(r["front_y"])), (float(r["back_x"]), float(r["back_y"])))
    if r["file"]:
        ends[r["file"][:-4]] = pts
    else:
        starts[r["run"].split()[0]] = pts

runs = []
for name in STAMPS:
    d = name.split("_")[0]
    o = list(csv.DictReader(open(LOGS / "odom_rectangle" / f"{name}.csv")))
    xy = np.array([[float(r["x_mm"]), float(r["y_mm"]), float(r["theta_rad"])] for r in o])
    real = in_start_frame(pose(*starts[d]), pose(*ends[name]))
    odo = in_start_frame(xy[0], xy[-1])
    e = real - odo
    e[2] = wrap(e[2])
    runs.append(dict(name=name, dir=d, real=real, odo=odo, err=e))

err = {}
for d in ("acw", "cw"):
    a = np.array([r["err"] for r in runs if r["dir"] == d])
    a[:, 2] = np.degrees(a[:, 2])
    err[d] = a
    rh = np.degrees([r["real"][2] for r in runs if r["dir"] == d])
    oh = np.degrees([r["odo"][2] for r in runs if r["dir"] == d])
    print(f"{d}: err mean {np.round(a.mean(0), 2)} sd {np.round(a.std(0, ddof=1), 2)}, "
          f"heading r = {np.corrcoef(rh, oh)[0, 1]:.2f}, real heading range {rh.min():.1f}..{rh.max():.1f}")
ea, ec = err["acw"][:, 2].mean(), err["cw"][:, 2].mean()
print(f"UMBmark: common {(ea + ec) / 2:+.2f} deg/lap, differential {(ea - ec) / 2:+.2f} deg/lap")


# ---- figure 1: calibration
fig, (a1, a2) = plt.subplots(1, 2, figsize=(3.4, 1.7), gridspec_kw={"width_ratios": [1, 1]})
x = 0
for name, (d, v) in r_est.items():
    a1.errorbar(x, v, yerr=R_OLD * 1.0 / 254, fmt="o", ms=3.5, color=COL[d], elinewidth=0.6, capsize=1.5)
    x += 1
a1.plot([], [], "o", ms=3.5, color=COL["fwd"], label="forward")
a1.plot([], [], "o", ms=3.5, color=COL["rev"], label="reverse")
a1.axhline(R_OLD, color="0.6", ls="--", lw=0.7)
a1.text(5.3, R_OLD + 0.02, "nominal 16.0", ha="right", fontsize=6, color="0.4")
a1.axhline(np.median(r_all), color="k", lw=0.7)
a1.text(2.5, np.median(r_all) + 0.02, f"used {np.median(r_all):.2f}", ha="center", fontsize=6)
a1.set_ylim(15.9, 16.5); a1.set_xticks([]); a1.set_xlabel("250 mm straight runs")
a1.set_ylabel("wheel radius (mm)")
a1.legend(loc="upper left", fontsize=6, handletextpad=0.2, borderaxespad=0.2)

for i, (name, v) in enumerate(b_est.items()):
    a2.plot(i, v, "s", ms=3.5, color=COL["acw"] if "ccw" in name else COL["cw"])
for val, lab, ls in ((84.0, "ruler / nominal 84.0", "--"), (85.2, "CAD 85.2", ":")):
    a2.axhline(val, color="0.6", ls=ls, lw=0.7)
    a2.text(2.3, val + 0.06, lab, ha="right", fontsize=6, color="0.4")
a2.axhline(B0, color="k", lw=0.7)
a2.text(2.3, B0 + 0.06, f"used {B0:.2f}", ha="right", fontsize=6)
a2.set_xlim(-0.5, 2.5); a2.set_ylim(83.7, 85.5); a2.set_xticks([0, 1, 2], ["acw", "acw", "cw"])
a2.set_xlabel("10-turn spins"); a2.set_ylabel("wheel separation (mm)")
fig.tight_layout(pad=0.3, w_pad=1.0)
fig.savefig(OUT / "fig1_calibration.pdf")
fig.savefig(OUT / "fig1_calibration.png", dpi=200)


# ---- figure 2: measured vs odometry heading per lap
fig, ax = plt.subplots(figsize=(3.4, 1.6))
lim = (-8.5, 1)
ax.plot(lim, lim, color="0.6", lw=0.8, ls="--", label="odometry = measured")
for d, label in (("acw", "anticlockwise"), ("cw", "clockwise")):
    oh = np.degrees([r["odo"][2] for r in runs if r["dir"] == d])
    rh = np.degrees([r["real"][2] for r in runs if r["dir"] == d])
    ax.errorbar(oh, rh, yerr=1.0, fmt="o", ms=3.5, color=COL[d], elinewidth=0.6, capsize=2,
                label=f"{label}: {err[d][:, 2].mean():+.2f} ± {err[d][:, 2].std(ddof=1):.2f}°")
    ax.plot(lim, np.array(lim) + err[d][:, 2].mean(), color=COL[d], lw=0.7, alpha=0.6)
ax.set_xlim(lim); ax.set_ylim(lim)
ax.set_xlabel("odometry heading change over lap (deg)")
ax.set_ylabel("measured (deg)")
ax.legend(loc="upper left", fontsize=6, handletextpad=0.3)
fig.tight_layout(pad=0.3)
fig.savefig(OUT / "fig2_square_heading.pdf")
fig.savefig(OUT / "fig2_square_heading.png", dpi=200)
print(f"figures in {OUT}")
