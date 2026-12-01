"""Figures for the group report, from the runs copied into data/.

    python3 reports/group_report/make_figures.py

data/robot/  real robot follower logs (logger CSV, 10 ms rows), replays/ the
             pure pursuit replays of path runs
data/twin/   twin logs (same columns plus the true pose)

Names: rect_ (rectangle) or path_ (path course), the speed (v120, v170) or
pwm45 (raw PWM follower), the follower gain (kp40-kp110), then run<n> for the
robot, or the twin model and seed: point/spots sensors, dead0/dead50 motor
dead time. MANIFEST.csv maps each robot file to its original log.
Line offsets come from the sensor readings with tools/line_position.py, the
same way for robot and twin. Writes figures/*.pdf and prints the numbers
quoted in main.tex.
"""
import glob
import math
import re
import sys
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
sys.path.insert(0, str(ROOT / "tools"))
import line_position as lp
import path_error as pe

# the report's runs used the A3-calibrated levels; lokum.json now has the A1 ones
CFG = lp.settings(ROOT / "config" / "lokum_a3.json")
# the A1 experiment (bench/a1_experiment, files a1_*) ran with the A1 levels
CFG_A1 = lp.settings(ROOT / "config" / "lokum.json")
COURSE = np.loadtxt(ROOT / "bench/path_reproduction/course_a4x6/course_centreline.csv",
                    delimiter=",", skiprows=1)
OUT = HERE / "figures"
BIN = 50          # mm along the path
A4_SCALE = 1.085  # the 19 Nov A4 tiles printed ~8 % small (odometry fit to the course)
plt.rcParams.update({"font.size": 8, "axes.titlesize": 8, "legend.fontsize": 7,
                     "font.family": "sans-serif"})


def run_of(path, cfg=CFG):
    d = pe.load(path)
    a, b = pe.section(d, "signal")
    along, off = pe.offsets(d, a, b, cfg)
    return d, a, b, along, off


def losses(d, a, b):
    """Search spins: PWM -35/+35 or +35/-35."""
    pl, pr = d["pwm_left"][a:b], d["pwm_right"][a:b]
    spin = (np.abs(pl) == 35) & (pl == -pr)
    return int(np.sum(np.diff(np.r_[0, spin.astype(int)]) == 1))


def binned(along, off):
    edges = np.arange(0, 950, BIN)
    out = np.full(len(edges), np.nan)
    for i, e in enumerate(edges):
        v = off[(along >= e) & (along < e + BIN)]
        if np.any(np.isfinite(v)):
            out[i] = np.nanmean(v)
    return edges + BIN / 2, out


def rms(v):
    v = v[np.isfinite(v)]
    return math.sqrt(np.mean(v ** 2))


def true_offset(d, a, b):
    """Line offset at DN3 from the twin's true pose (+ = line to the left).
    The stage-2 twin's point sensors read 0 or 1, so line_position can't be used on it."""
    x, y, t = d["true_x_mm"][a:b], d["true_y_mm"][a:b], d["true_theta_rad"][a:b]
    sx, sy = x + 41.5 * np.cos(t), y + 41.5 * np.sin(t)
    out = np.empty(len(sx))
    for k, (px, py, th) in enumerate(zip(sx, sy, t)):
        i = np.argmin((COURSE[:, 1] - px) ** 2 + (COURSE[:, 2] - py) ** 2)
        dx, dy = COURSE[i, 1] - px, COURSE[i, 2] - py
        out[k] = -math.sin(th) * dx + math.cos(th) * dy
    return out


def first_loss_mm(d, a, b):
    """Distance along the path where the first search spin starts."""
    pl, pr = d["pwm_left"][a:b], d["pwm_right"][a:b]
    spin = np.flatnonzero((np.abs(pl) == 35) & (pl == -pr))
    along = np.r_[0, np.cumsum(np.hypot(np.diff(d["x_mm"][a:b]), np.diff(d["y_mm"][a:b])))]
    return along[spin[0]] if len(spin) else math.nan


def offset_figure():
    """Plot 1: line offset along the path at 120 mm/s, A1 experiment: robot,
    ideal (stage-2) twin, realistic twin."""
    fig, ax = plt.subplots(figsize=(3.3, 2.25))
    ideal = []
    for f in sorted(glob.glob(str(HERE / "data/twin/a1_v120_kp55_ki300_ideal_*.csv"))):
        d = pe.load(Path(f))
        a, b = pe.section(d, "signal")
        along = np.r_[0, np.cumsum(np.hypot(np.diff(d["x_mm"][a:b]), np.diff(d["y_mm"][a:b])))]
        x, y = binned(along, true_offset(d, a, b))
        ideal.append(y)
    ideal = np.array(ideal)
    ax.fill_between(x, np.nanmin(ideal, 0), np.nanmax(ideal, 0), color="0.45", alpha=0.2, lw=0)
    ax.plot(x, np.nanmean(ideal, 0), color="0.45", lw=1.3, ls="--", label=f"stage-2 twin, {len(ideal)} runs")
    twin = []
    for f in sorted(glob.glob(str(HERE / "data/twin/a1_v120_kp55_ki300_realistic_*.csv"))):
        _, _, _, al, off = run_of(Path(f), CFG_A1)
        x, y = binned(al, off)
        twin.append(y)
    twin = np.array(twin)
    ax.fill_between(x, np.nanmin(twin, 0), np.nanmax(twin, 0), color="tab:orange", alpha=0.25, lw=0)
    ax.plot(x, np.nanmean(twin, 0), color="tab:orange", lw=1.5, label=f"realistic twin, {len(twin)} runs")
    robot, first = [], []
    for i, f in enumerate(sorted(glob.glob(str(HERE / "data/robot/a1_v120_kp55_ki300_run?.csv")))):
        d, a, b, al, off = run_of(Path(f), CFG_A1)
        x, y = binned(al, off)
        robot.append(y)
        first.append(first_loss_mm(d, a, b))
        ax.plot(x, y, color="tab:blue", lw=0.9, marker="o", ms=2, label="robot, 3 runs" if i == 0 else None)
    loss_at = np.nanmin(first)
    ax.axvline(loss_at, color="tab:red", lw=0.6, ls=":")
    ax.text(loss_at + 8, -5.6, "robot first loses the line", color="tab:red", fontsize=6.5)
    ax.axhline(0, color="0.7", lw=0.5)
    ax.set_xlabel("distance along the path (mm)")
    ax.set_ylabel("line offset at the sensors (mm)")
    ax.set_xlim(0, 925)
    ax.set_ylim(-6.5, 13)
    ax.legend(loc="upper left", frameon=False)
    fig.subplots_adjust(left=0.17, right=0.98, bottom=0.17, top=0.97)
    fig.savefig(OUT / "offset_120.pdf")
    plt.close(fig)

    robot = np.array(robot)
    rm, tm, im = robot.mean(0), twin.mean(0), np.nanmean(ideal, 0)
    print(f"A1 120 mm/s: robot first losses at {np.round(first).astype(int)} mm")
    own = [rms(robot[i][x < 400] - np.delete(robot, i, 0).mean(0)[x < 400]) for i in range(len(robot))]
    print(f"A1 120 mm/s: robot run vs mean of the others, first 400 mm {np.mean(own):.1f} mm")
    for name, m in (("realistic", tm), ("ideal", im)):
        ok = np.isfinite(rm) & np.isfinite(m)
        f4 = ok & (x < 400)
        print(f"A1 120 mm/s {name} twin vs robot means: r {np.corrcoef(rm[ok], m[ok])[0, 1]:+.2f}, "
              f"rms gap first 400 mm {rms(rm[f4] - m[f4]):.1f} mm, whole path {rms(rm[ok] - m[ok]):.1f} mm")
    print("A1 120 mm/s offset rms: ideal twin (true pose)", [round(rms(true_offset(*pe_section(f))), 2)
          for f in sorted(glob.glob(str(HERE / "data/twin/a1_v120_kp55_ki300_ideal_*.csv")))],
          "realistic", [round(rms(run_of(Path(f), CFG_A1)[4]), 2)
                        for f in sorted(glob.glob(str(HERE / "data/twin/a1_v120_kp55_ki300_realistic_*.csv")))],
          "robot", [round(rms(run_of(Path(f), CFG_A1)[4]), 2)
                    for f in sorted(glob.glob(str(HERE / "data/robot/a1_v120_kp55_ki300_run?.csv")))])


def pe_section(f):
    d = pe.load(Path(f))
    a, b = pe.section(d, "signal")
    return d, a, b


def losses_panel(ax, groups, keys, labels, xlabel, legend):
    """Losses per run: each run a dot, the mean a bar, n under each group."""
    for gi in range(len(keys)):
        if gi % 2 == 0:
            ax.axvspan(gi - 0.5, gi + 0.5, color="0.94", lw=0, zorder=0)
    for k, (label, folder, pattern, colour, marker) in enumerate(groups):
        by_key = {}
        for f in sorted(glob.glob(str(HERE / "data" / folder / f"{pattern}.csv"))):
            key = next(c for c in keys if f"_{c}_" in Path(f).name)
            d = pe.load(Path(f))
            a, b = pe.section(d, "signal")
            by_key.setdefault(key, []).append(losses(d, a, b))
        for key, vals in by_key.items():
            x0 = keys.index(key) + (k - 1) * 0.28
            vals = np.array(vals)
            # spread equal values sideways so every run shows
            xs = np.empty(len(vals))
            for v in np.unique(vals):
                idx = np.flatnonzero(vals == v)
                xs[idx] = x0 + (np.arange(len(idx)) - (len(idx) - 1) / 2) * 0.045
            ax.plot([x0, x0], [vals.min(), vals.max()], color=colour, lw=0.8, zorder=2)
            ax.scatter(xs, vals, color=colour, marker=marker, s=11, edgecolors="white",
                       linewidths=0.4, zorder=3, label=label if legend and key == keys[0] else None)
            ax.plot([x0 - 0.1, x0 + 0.1], [vals.mean()] * 2, color=colour, lw=1.6, zorder=4)
            ax.text(x0, -2.6, f"{len(vals)}", ha="center", va="center", fontsize=5, color=colour)
        print(f"170 mm/s {xlabel} {label}: " + ", ".join(f"{c} {by_key.get(c)}" for c in keys))
    ax.set_xticks(range(len(keys)), labels)
    ax.set_xlim(-0.5, len(keys) - 0.5)
    ax.set_xlabel(xlabel)
    ax.set_ylim(-4.2, 55)
    ax.set_yticks(range(0, 51, 10))


def losses_figure():
    """Plot 2: line losses per run at 170 mm/s, A1 experiment: (a) vs gain at
    ki 300, (b) vs ki at gain 55. Stage-2 twin, realistic twin, robot."""
    def groups(sel):
        return [("stage-2 twin", "twin", f"a1_v170_{sel}_ideal_*", "0.45", "s"),
                ("realistic twin", "twin", f"a1_v170_{sel}_realistic_*", "tab:orange", "D"),
                ("robot", "robot", f"a1_v170_{sel}_run?", "tab:blue", "o")]
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(3.3, 1.38), sharey=True)
    losses_panel(ax1, groups("kp*_ki300"), ["kp40", "kp55", "kp80", "kp110"], ["40", "55", "80", "110"],
                 "(a) gain $k_p$, $k_i$ 300", True)
    losses_panel(ax2, groups("kp55_ki*"), ["ki0", "ki150", "ki300", "ki450"], ["0", "150", "300", "450"],
                 "(b) $k_i$, $k_p$ 55", False)
    ax1.set_ylabel("losses per run")
    ax1.text(-0.62, -2.6, "n", ha="right", va="center", fontsize=5, color="0.3")
    fig.legend(loc="upper center", ncol=4, frameon=False, handletextpad=0.2, columnspacing=1.0,
               bbox_to_anchor=(0.55, 1.02))
    fig.subplots_adjust(left=0.135, right=0.99, bottom=0.27, top=0.85, wspace=0.08)
    fig.savefig(OUT / "losses_170.pdf")
    plt.close(fig)


A1_TESTS = [("v120_kp55_ki300", "120"), ("v130_kp55_ki300", "130"), ("v140_kp55_ki300", "140"),
            ("v150_kp55_ki300", "150"), ("v160_kp55_ki300", "160"), ("v170_kp55_ki300", "170"),
            ("v170_kp40_ki300", "$k_p$\n40"), ("v170_kp80_ki300", "$k_p$\n80"), ("v170_kp110_ki300", "$k_p$\n110"),
            ("v170_kp55_ki0", "$k_i$\n0"), ("v170_kp55_ki150", "$k_i$\n150"), ("v170_kp55_ki450", "$k_i$\n450")]


def a1_scores(pattern, cfg=CFG_A1):
    """Losses and sensor-based offset rms of every A1 file matching pattern."""
    out = []
    for f in sorted(glob.glob(str(HERE / "data" / f"{pattern}.csv"))):
        d, a, b, al, off = run_of(Path(f), cfg)
        out.append((losses(d, a, b), rms(off)))
    return np.array(out)


def delay_figure():
    """Plot 3 (discussion): every A1 test, robot vs the frozen realistic twin
    and the same twin with a 20 ms sensor delay (found after the robot runs)."""
    groups = [("realistic", "twin/a1_{t}_realistic_*", "tab:orange", "D", -0.3),
              ("+10 ms", "twin/a1_{t}_delay10_*", "tab:pink", "^", -0.1),
              ("+20 ms", "twin/a1_{t}_delay20_*", "tab:red", "v", 0.1),
              ("robot", "robot/a1_{t}_run?", "tab:blue", "o", 0.3)]
    fig, axs = plt.subplots(2, 1, figsize=(3.3, 1.62), sharex=True)
    means = {}
    for label, pattern, colour, marker, dx in groups:
        m = []
        for i, (t, _) in enumerate(A1_TESTS):
            v = a1_scores(pattern.format(t=t))
            m.append(v.mean(0))
            for ax, col in zip(axs, (0, 1)):
                ax.plot([i + dx] * 2, [v[:, col].min(), v[:, col].max()], color=colour, lw=0.7)
                ax.scatter(i + dx, v[:, col].mean(), color=colour, marker=marker, s=8, zorder=3,
                           label=label if (i == 0 and col == 0) else None)
        means[label] = np.array(m)
    for i in range(len(A1_TESTS)):
        if i % 2 == 0:
            for ax in axs:
                ax.axvspan(i - 0.5, i + 0.5, color="0.94", lw=0, zorder=0)
    for ax in axs:
        ax.axvline(5.5, color="0.6", lw=0.5)
    axs[0].set_ylabel("losses/run")
    axs[0].set_ylim(0, 64)
    axs[1].set_ylabel("rms (mm)")
    axs[1].set_ylim(0, 13)
    axs[1].set_xticks(range(len(A1_TESTS)), [l for _, l in A1_TESTS], rotation=0, fontsize=5.5)
    axs[1].set_xlim(-0.5, len(A1_TESTS) - 0.5)
    fig.legend(loc="upper center", ncol=4, frameon=False, handletextpad=0.2, columnspacing=0.8,
               bbox_to_anchor=(0.56, 1.03), fontsize=6.5)
    fig.subplots_adjust(left=0.135, right=0.99, bottom=0.2, top=0.86, hspace=0.12)
    fig.savefig(OUT / "delay.pdf")
    plt.close(fig)
    robot = means["robot"]
    for label in ("realistic", "+10 ms", "+20 ms"):
        m = means[label]
        print(f"A1 all tests, {label}: losses mean |error| {np.mean(np.abs(m[:, 0] - robot[:, 0])):.1f} "
              f"(twin mean {m[:, 0].mean():.1f}, robot {robot[:, 0].mean():.1f}); "
              f"offset rms mean |error| {np.mean(np.abs(m[:, 1] - robot[:, 1])):.2f} mm")


def course_figure():
    """Setup: both courses at the same scale, start poses and the hard spots."""
    from PIL import Image
    fig, (ra, pa) = plt.subplots(1, 2, figsize=(3.3, 1.75), gridspec_kw={"width_ratios": [420, 430]})
    # rectangle: DigitalTwin/surface.png, 1 px = 1 mm; start on the left line, facing down (acw)
    img = np.asarray(Image.open(ROOT / "DigitalTwin/surface.png").convert("L"))
    ra.imshow(img, cmap="gray", extent=(0, img.shape[1], img.shape[0], 0))
    ra.annotate("", (75, 148 + 45), (75, 148), arrowprops=dict(arrowstyle="->", color="tab:blue", lw=1.2))
    ra.plot(75, 148, "+", color="tab:red", ms=6)
    ra.text(210, 290, "(a) rectangle, A3", ha="center", va="top", fontsize=7)
    ra.set_ylim(img.shape[0] + 40, -5)
    # path course, start frame (axle on the start pad, facing +x)
    x, y = COURSE[:, 1], COURSE[:, 2]
    pa.plot(x, y, color="k", lw=2.5, solid_capstyle="butt")
    for px, py, th in ((0, 0, 0), (x[-1] - 50 * math.cos(COURSE[-1, 3]),
                                   y[-1] - 50 * math.sin(COURSE[-1, 3]), COURSE[-1, 3])):
        a = np.radians(np.linspace(-60, 60, 30)) + th
        for r in (33, 50):
            pa.plot(px + r * np.cos(a), py + r * np.sin(a), color="k", lw=0.8)
        pa.plot(px, py, "+", color="tab:red", ms=6)
    pa.annotate("", (55, 0), (0, 0), arrowprops=dict(arrowstyle="->", color="tab:blue", lw=1.2))
    s = COURSE[:, 0]
    for target, label in ((60 + 0.5 * math.pi * 110, "1"), (60 + 0.5 * math.pi * 110 + 0.5 * math.pi * 95, "2")):
        i = int(np.argmin(np.abs(s - target)))
        pa.plot(x[i], y[i], "o", color="tab:red", ms=4)
        pa.text(x[i] + 12, y[i] - 12, label, color="tab:red", fontsize=7)
    pa.text(200, -75, "(b) path course, A1", ha="center", va="top", fontsize=7)
    pa.set_xlim(-60, 420)
    pa.set_ylim(-110, 440)
    for ax in (ra, pa):
        ax.set_aspect("equal")
        ax.axis("off")
    fig.tight_layout(pad=0.1, w_pad=0.3)
    fig.savefig(OUT / "course.pdf")
    plt.close(fig)


def architecture_figure():
    """System architecture, and the four stages of the investigation."""
    from matplotlib.patches import FancyBboxPatch
    fig, ax = plt.subplots(figsize=(3.3, 2.75))
    ax.set_xlim(0, 100)
    ax.set_ylim(0, 84)
    ax.axis("off")

    def box(x, y, w, h, title, body, colour):
        ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.3,rounding_size=1.5",
                                    fc=colour, ec="0.3", lw=0.7))
        ax.text(x + 1.2, y + h - 1.2, title, fontsize=6.3, weight="bold", va="top")
        ax.text(x + 1.2, y + h - 5.4, body, fontsize=5.3, va="top", linespacing=1.25)

    def arrow(x0, y0, x1, y1, text="", both=False, dx=0.8, dy=0.0):
        ax.annotate("", (x1, y1), (x0, y0), arrowprops=dict(
            arrowstyle="<->" if both else "->", lw=0.8, color="0.25"))
        if text:
            ax.text((x0 + x1) / 2 + dx, (y0 + y1) / 2 + dy, text, fontsize=5.2, color="0.25")

    real, twin, tool = "#dbe9f6", "#fde3c8", "#e6e6e6"
    box(1, 62, 34, 21, "Pololu 3pi+", "5 IR line sensors DN1-DN5\n2 DC motors, encoders\n(358.3 counts/rev)", real)
    box(48, 62, 51, 21, "StampC3 controller (10 ms)",
        "line follower: waiting -> following\n<-> searching -> stopped\nwheel speed PI + feedforward\nodometry, settings", real)
    arrow(35.6, 72, 47.4, 72, "I2C", both=True, dy=1.2, dx=-2.5)
    box(30, 34, 40, 18, "Logger (laptop)",
        "sends robot.json on connect\nCSV logs, teleop, hub", tool)
    arrow(73, 61.4, 62, 52.6, "WiFi TCP:\ntelemetry 10 ms,\ncommands, settings", both=True, dx=7, dy=-5)
    box(1, 3, 47, 26, "Digital Twin (Processing)",
        "same controller: Controller.pde,\nWheelSpeedController.pde\nmodels: sensor spot, motor line\n+ lag + dead time, odometry,\ncourse image 1 px/mm", twin)
    box(55, 3, 44, 26, "Analysis",
        "twin_replay (checks logic matches)\ncompare_runs (laps, searches)\nline_position, path_error\n(line offset at the sensors)", tool)
    arrow(40, 33.4, 26, 29.6, "live hub", dx=-11, dy=0.5)
    arrow(60, 33.4, 75, 29.6, "logs", dx=1.5, dy=0.5)
    ax.text(1, 0.2, "settings: one file, config/robot.json, for robot and twin", fontsize=5.2, color="0.25")
    fig.tight_layout(pad=0.1)
    fig.savefig(OUT / "architecture.pdf")
    plt.close(fig)


def pwm100_share(d, a, b):
    """Share of following cycles with a motor at PWM 100 (%)."""
    pl, pr = np.abs(d["pwm_left"][a:b]), np.abs(d["pwm_right"][a:b])
    return 100 * np.mean(np.maximum(pl, pr) >= 100)


def windup_trace(d, a, b, kp, ki, v=170.0, ramp_ms=600.0, vmin=40.0, s_lo=245, s_hi=280, cfg=CFG):
    """The follower's integral and turn, rebuilt from the logged readings with
    the firmware's formula (the integral isn't logged), around the S-bend."""
    lev = cfg["white"], cfg["black"]
    raw = np.column_stack([d[k] for k in ("dn1", "dn2", "dn3", "dn4", "dn5")])[a:b]
    n = np.clip((raw - lev[0]) / (lev[1] - lev[0]), 0, 1)
    t = d["t_ms"][a:b]
    along = np.r_[0, np.cumsum(np.hypot(np.diff(d["x_mm"][a:b]), np.diff(d["y_mm"][a:b])))]
    spin = (np.abs(d["pwm_left"][a:b]) == 35) & (d["pwm_left"][a:b] == -d["pwm_right"][a:b])
    integral, out = 0.0, []
    for k in range(1, len(t)):
        e = n[k, 1] - n[k, 3]
        x = min(1.0, (t[k] - t[0]) / ramp_ms)
        max_turn = max(v * x * x * (3 - 2 * x) - vmin, 0.0)
        if not spin[k]:
            integral = float(np.clip(integral + e * ki * (t[k] - t[k - 1]) / 1000, -max_turn, max_turn))
        if s_lo <= along[k] <= s_hi:
            out.append((along[k], e, integral, float(np.clip(kp * e + integral, -max_turn, max_turn))))
    return out


def map_line_width(image, rows=None, cols=None):
    """Line width on a twin map (mm): darkness summed across straight cuts."""
    from PIL import Image
    a = 1 - np.asarray(Image.open(ROOT / "DigitalTwin" / image).convert("L"), float) / 255
    cuts = [a[:, c] for c in cols] if cols is not None else [a[r, :] for r in rows]
    widths = []
    for cut in cuts:
        dark = cut > 0.02
        i = 0
        while i < len(cut):
            if dark[i]:
                j = i
                while j < len(cut) and dark[j]:
                    j += 1
                w = cut[i:j].sum()
                if 12 < w < 25:
                    widths.append(w)
                i = j
            else:
                i += 1
    return np.median(widths)


def evidence_numbers():
    """Other numbers quoted in the text, so each one can be traced to data."""
    # 0. the offset metric on the A1 realistic twin, against its true pose
    errs = []
    for f in sorted(glob.glob(str(HERE / "data/twin/a1_*_realistic_*.csv"))):
        d, a, b, al, off = run_of(Path(f), CFG_A1)
        errs.append(rms(off - true_offset(d, a, b)))
    print(f"A1 realistic twin, sensor offset vs true pose: {min(errs):.1f}-{max(errs):.1f} mm rms, "
          f"median {np.median(errs):.1f} ({len(errs)} runs)")
    robot = sorted(glob.glob(str(HERE / "data/robot/path_v120_kp55_run?.csv")))
    # 1. how well the sensor-based offset matches the twin's true pose
    errs = []
    for f in sorted(glob.glob(str(HERE / "data/twin/path_v1*_spots_dead50*.csv"))):
        d, a, b, al, off = run_of(Path(f))
        errs.append(rms(off - true_offset(d, a, b)))
    print(f"realistic twin, sensor offset vs true pose: {min(errs):.1f}-{max(errs):.1f} mm rms ({len(errs)} runs)")
    # 2. what the replays add to each recording's error
    for speed in ("v120", "v170"):
        rec, rep = [], []
        for f in sorted(glob.glob(str(HERE / f"data/robot/replays/path_{speed}_*_replay1.csv"))):
            base = Path(f).name.replace("_replay1.csv", "")
            _, _, _, _, off = run_of(HERE / "data/robot" / f"{base}.csv")
            rec.append(off[np.isfinite(off)])
            for k in (1, 2):
                dr = pe.load(HERE / "data/robot/replays" / f"{base}_replay{k}.csv")
                ra, rb = pe.section(dr, "driving")
                _, ro = pe.offsets(dr, ra, rb, CFG)
                rep.append(ro[np.isfinite(ro)])
        r1, r2 = rms(np.concatenate(rec)), rms(np.concatenate(rep))
        print(f"{speed}: recordings {r1:.1f} mm rms, replays {r2:.1f} mm rms, replay adds {r2 - r1:.1f} mm")
    # 3. the A1 print reads darker than the calibrated black
    lev = np.array(CFG["black"])
    for label, files in (("A1 print, 120 mm/s", robot),
                         ("A4 tiles", [str(HERE / "data/robot/path_v120_kp55_a4tiles.csv")])):
        p99 = []
        for f in files:
            d = pe.load(Path(f))
            a, b = pe.section(d, "signal")
            p99.append([np.percentile(d[k][a + 60:b - 20], 99) for k in ("dn2", "dn3", "dn4")])
        print(f"{label}: DN2/3/4 line reading p99 {np.round(np.mean(p99, 0)).astype(int)}, "
              f"calibrated black {lev[1:4].astype(int)}")
    # 4. PWM 100 share at 170 mm/s, kp 110 (A1 runs)
    for label, pattern in (("robot", "robot/a1_v170_kp110_ki300_run?"),
                           ("realistic twin", "twin/a1_v170_kp110_ki300_realistic_*"),
                           ("stage-2 twin", "twin/a1_v170_kp110_ki300_ideal_*")):
        sh = []
        for f in sorted(glob.glob(str(HERE / "data" / f"{pattern}.csv"))):
            d = pe.load(Path(f))
            a, b = pe.section(d, "signal")
            sh.append(pwm100_share(d, a, b))
        print(f"A1 170 mm/s kp 110 {label}: motor at PWM 100 for {np.mean(sh):.0f} % of the run")
    # 5. integral windup at the first loss, 170 mm/s, kp 55, ki 300 (A1 robot runs)
    for f in sorted(glob.glob(str(HERE / "data/robot/a1_v170_kp55_ki300_run?.csv"))):
        d = pe.load(Path(f))
        a, b = pe.section(d, "signal")
        tr = windup_trace(d, a, b, kp=55, ki=300, s_lo=230, s_hi=300, cfg=CFG_A1)
        lost = [x for x in tr if x[1] < -0.8]
        msg = f"first loss at {first_loss_mm(d, a, b):.0f} mm"
        if lost:
            s_, e_, i_, turn = lost[0]
            msg += f"; at {s_:.0f} mm error {e_:+.2f}, integral {i_:+.0f} mm/s, net turn {turn:+.0f} mm/s"
        print(f"A1 windup {Path(f).name}: {msg}")
    # 5b. where the A1 robot runs lost the line, and the speed sweep
    pos, by_speed = [], {}
    for f in sorted(glob.glob(str(HERE / "data/robot/a1_*.csv"))):
        d = pe.load(Path(f))
        a, b = pe.section(d, "signal")
        pl, pr = d["pwm_left"][a:b], d["pwm_right"][a:b]
        spin = (np.abs(pl) == 35) & (pl == -pr)
        along = np.r_[0, np.cumsum(np.hypot(np.diff(d["x_mm"][a:b]), np.diff(d["y_mm"][a:b])))]
        pos += list(along[np.flatnonzero(np.diff(np.r_[0, spin.astype(int)]) == 1)])
        m = re.match(r"a1_v(\d+)_kp55_ki300_run", Path(f).name)
        if m:
            by_speed.setdefault(int(m.group(1)), []).append(losses(d, a, b))
    pos = np.array(pos)
    print(f"A1 robot: {len(pos)} losses, {100 * np.mean((pos >= 250) & (pos < 700)):.0f} % between 250 and 700 mm")
    print("A1 robot losses per run by speed:", {v: by_speed[v] for v in sorted(by_speed)})
    # 5c. sensor delay at 170 mm/s, kp 110, per run
    for m_ in ("delay10", "delay20"):
        n = [losses(*pe_section(f)) for f in sorted(glob.glob(str(HERE / f"data/twin/a1_v170_kp110_ki300_{m_}_*.csv")))]
        print(f"A1 kp 110 {m_}: losses per run {n}")
    # 6. line widths on the twin maps (sets the sensor-spot shift)
    print(f"map line width: path course {map_line_width('surface_path.png', cols=range(150, 205, 5)):.1f} mm, "
          f"rectangle {map_line_width('surface.png', rows=range(0, 297, 7)):.1f} mm")


def replay_table():
    """Path reproduction: rms path error of the robot's recordings and their pure
    pursuit replays, against each twin's path error when following the same
    course at the same settings (the twin has no replay of its own)."""
    def twin_rms(pattern, true=False):
        r = []
        for f in sorted(glob.glob(str(HERE / "data/twin" / f"{pattern}.csv"))):
            d, a, b, al, off = run_of(Path(f))
            r.append(rms(true_offset(d, a, b)) if true else rms(off))
        return np.mean(r)
    print("path error rms (mm): recording, replay (range), realistic twin, stage-2 twin")
    for label, robot, twin in (("120 mm/s kp 55", "path_v120_kp55_run?", "path_v120_kp55"),
                               ("170 mm/s kp 80", "path_v170_kp80_run?", "path_v170_kp80"),
                               ("170 mm/s kp 40", "path_v170_kp40_run?", "path_v170_kp40")):
        rec, rep, per = [], [], []
        for f in sorted(glob.glob(str(HERE / "data/robot/replays" / f"{robot}_replay1.csv"))):
            base = Path(f).name.replace("_replay1.csv", "")
            _, _, _, _, off = run_of(HERE / "data/robot" / f"{base}.csv")
            rec.append(off[np.isfinite(off)])
            for k in (1, 2):
                d = pe.load(HERE / "data/robot/replays" / f"{base}_replay{k}.csv")
                a, b = pe.section(d, "driving")
                _, o = pe.offsets(d, a, b, CFG)
                rep.append(o[np.isfinite(o)])
                per.append(rms(o))
        print(f"  {label}: replay / stage-2 twin = {rms(np.concatenate(rep)) / twin_rms(twin + '_point_dead0_*', true=True):.1f}x")
        print(f"  {label}: {rms(np.concatenate(rec)):.1f}, {rms(np.concatenate(rep)):.1f} "
              f"({min(per):.1f}-{max(per):.1f}), {twin_rms(twin + '_spots_dead50*'):.1f}, "
              f"{twin_rms(twin + '_point_dead0_*', true=True):.1f}")


def replay_box_figure():
    """Path reproduction path error (rms, mm) per configuration: the robot's
    pure pursuit replays against each twin's following runs."""
    configs = [("120 mm/s\n$k_p$ 55", "path_v120_kp55"),
               ("170 mm/s\n$k_p$ 80", "path_v170_kp80"),
               ("170 mm/s\n$k_p$ 40", "path_v170_kp40")]
    groups = [("robot (replays)", "tab:blue"), ("realistic twin", "tab:orange"), ("stage-2 twin", "0.45")]
    data = {}
    for _, cfg in configs:
        rep = []
        for f in sorted(glob.glob(str(HERE / "data/robot/replays" / f"{cfg}_run?_replay?.csv"))):
            d = pe.load(Path(f))
            a, b = pe.section(d, "driving")
            _, o = pe.offsets(d, a, b, CFG)
            rep.append(rms(o))
        real = [rms(run_of(Path(f))[4]) for f in sorted(glob.glob(str(HERE / "data/twin" / f"{cfg}_spots_dead50*.csv")))]
        st2 = []
        for f in sorted(glob.glob(str(HERE / "data/twin" / f"{cfg}_point_dead0_*.csv"))):
            d = pe.load(Path(f))
            a, b = pe.section(d, "signal")
            st2.append(rms(true_offset(d, a, b)))
        data[cfg] = [rep, real, st2]
        print(f"replay box {cfg}: robot replays {np.round(rep, 1)}, realistic {np.round(real, 1)}, stage-2 {np.round(st2, 1)}")
    fig, ax = plt.subplots(figsize=(3.3, 1.55))
    for ci, (_, cfg) in enumerate(configs):
        if ci % 2 == 0:
            ax.axvspan(ci - 0.5, ci + 0.5, color="0.94", lw=0, zorder=0)
        for k, (label, colour) in enumerate(groups):
            vals = np.array(data[cfg][k])
            x0 = ci + (k - 1) * 0.27
            bp = ax.boxplot(vals, positions=[x0], widths=0.2, patch_artist=True, showfliers=False,
                            medianprops=dict(color="k", lw=1), whiskerprops=dict(color=colour),
                            capprops=dict(color=colour), boxprops=dict(edgecolor=colour, facecolor="none"))
            jit = (np.arange(len(vals)) - (len(vals) - 1) / 2) * 0.03
            ax.scatter(x0 + jit, vals, color=colour, s=9, zorder=3,
                       label=label if ci == 0 else None)
            ax.text(x0, -0.9, f"{len(vals)}", ha="center", va="center", fontsize=5.5, color=colour)
    ax.text(-0.6, -0.9, "n", ha="right", va="center", fontsize=5.5, color="0.3")
    ax.set_xticks(range(len(configs)), [c[0] for c in configs])
    ax.set_xlim(-0.5, len(configs) - 0.5)
    ax.set_ylim(-1.6, 10)
    ax.set_yticks(range(0, 11, 2))
    ax.set_ylabel("rms error (mm)")
    ax.legend(loc="lower left", bbox_to_anchor=(-0.02, 1.0), ncol=3, frameon=False,
              handletextpad=0.2, columnspacing=1.0)
    fig.subplots_adjust(left=0.12, right=0.99, bottom=0.25, top=0.85)
    fig.savefig(OUT / "replay_box.pdf")
    plt.close(fig)


def summary():
    """Numbers quoted in the text."""
    for label, pattern in (("robot 120 A1", "robot/path_v120_kp55_run?"),
                           ("stage-2 twin 120 (sensor estimate unreliable)", "twin/path_v120_kp55_point_dead0*"),
                           ("robot 120 A4 tiles", "robot/path_v120_kp55_a4tiles"),
                           ("twin 120 spots+dead50", "twin/path_v120_kp55_spots_dead50*"),
                           ("twin 120 spots, no dead time", "twin/path_v120_kp55_spots_dead0*")):
        r, n, t = [], [], []
        for f in sorted(glob.glob(str(HERE / "data" / f"{pattern}.csv"))):
            d, a, b, al, off = run_of(Path(f))
            r.append(rms(off))
            n.append(losses(d, a, b))
            t.append((b - a) / 100)
        print(f"{label}: offset rms {min(r):.1f}-{max(r):.1f} mm (mean {np.mean(r):.1f}), "
              f"losses {n}, time {min(t):.1f}-{max(t):.1f} s")


if __name__ == "__main__":
    OUT.mkdir(exist_ok=True)
    architecture_figure()
    course_figure()
    offset_figure()
    losses_figure()
    delay_figure()  # not in the paper; prints the delay numbers quoted in the discussion
    summary()
    evidence_numbers()
    replay_table()
