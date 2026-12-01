"""Plots of the A1 experiment: robot runs against the ideal and realistic twins.

    python3 bench/a1_experiment/plot_results.py

Scores every robot run in run_sheet.csv and every twin run in
logs/a1_predictions/<model>/ with the same code, writes
results/per_run.csv and the figures in results/.
"""
import csv
import math
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(HERE))
import line_position as lp
import path_error as pe
from twin_summary import losses, rms, true_offset

CFG = lp.settings(ROOT / "config" / "lokum.json")
ROBOT_DIR = ROOT / "logs/a1_experiment/robot"
TWIN_DIR = ROOT / "logs/a1_predictions"
DIAG_DIR = ROOT / "logs/a1_experiment/diagnostics"
OUT = HERE / "results"
POINT_MODELS = ("ideal", "motors_only")
MODELS = ["ideal", "realistic", "spots_only", "motors_only"]
SPEEDS = ["v120", "v130", "v140", "v150", "v160", "v170"]
GAINS = [("v170_kp40", 40), ("v170", 55), ("v170_kp80", 80), ("v170_kp110", 110)]
KIS = [("v170_ki0", 0), ("v170_ki150", 150), ("v170", 300), ("v170_ki450", 450)]

COLOURS = {"robot": "#222222", "ideal": "#4C78A8", "realistic": "#E45756",
           "spots_only": "#72B7B2", "motors_only": "#F2A33A"}
LABELS = {"robot": "robot", "ideal": "ideal twin", "realistic": "realistic twin",
          "spots_only": "spots only", "motors_only": "motors only"}


def score(path):
    d = pe.load(path)
    a, b = pe.section(d, "signal")
    _, off = pe.offsets(d, a, b, CFG)
    pl, pr = d["pwm_left"][a:b], d["pwm_right"][a:b]
    spin = (np.abs(pl) == 35) & (pl == -pr)
    # share of DN2-DN4 readings part way between white and black while following
    raw = np.column_stack([d[s] for s in ("dn2", "dn3", "dn4")])[a:b][~spin]
    n = np.clip((raw - CFG["white"][1:4]) / (CFG["black"][1:4] - CFG["white"][1:4]), 0, 1)
    dist = np.sum(np.hypot(np.diff(d["x_mm"][a:b]), np.diff(d["y_mm"][a:b])))
    nl = losses(d, a, b)
    # point sensors read only 0 or 1, so a twin without spots gets its
    # offset from the true pose (as in the report); the rest from the sensors
    true = "true_x_mm" in d
    use_true = true and path.parent.parent.name in POINT_MODELS
    return {
        "offset_rms_mm": rms(true_offset(d, a, b)) if use_true else rms(off),
        "true_rms_mm": rms(true_offset(d, a, b)) if true else math.nan,
        "losses": nl,
        "losses_per_m": 1000 * nl / dist if dist > 0 else math.nan,
        "time_s": (b - a) / 100,
        "pwm100_pct": 100 * np.mean(np.maximum(np.abs(pl), np.abs(pr)) >= 100),
        "between_pct": 100 * np.mean((n > 0.1) & (n < 0.9)),
    }


def robot_rows():
    rows = []
    with open(HERE / "run_sheet.csv", newline="") as f:
        for r in csv.DictReader(f):
            if r["group"] == "warmup" or r["excluded"]:
                continue
            p = ROBOT_DIR / f"{r['log_name']}.csv"
            if p.exists():
                rows.append({"source": "robot", "test": r["test"], "run": r["run_id"], **score(p)})
    return rows


def twin_rows(model, base, tests=None):
    rows = []
    for cell in sorted(p for p in (base / model).iterdir() if p.is_dir()):
        if tests and cell.name not in tests:
            continue
        for f in sorted(cell.glob("seed*.csv")):
            rows.append({"source": model, "test": cell.name, "run": f.stem, **score(f)})
    return rows


def values(rows, source, test, key):
    return np.array([r[key] for r in rows if r["source"] == source and r["test"] == test], float)


def sweep_plot(ax, rows, tests, xs, key, sources, jitter=1.0):
    """Mean line per source, with each run as a dot."""
    k = len(sources)
    for j, s in enumerate(sources):
        dx = (j - (k - 1) / 2) * jitter
        means = []
        for t, x in zip(tests, xs):
            v = values(rows, s, t, key)
            means.append(v.mean() if len(v) else np.nan)
            ax.scatter(np.full(len(v), x + dx), v, s=14, color=COLOURS[s], alpha=0.45, lw=0)
        ax.plot(np.array(xs) + dx, means, "-o", color=COLOURS[s], ms=5, lw=1.8, label=LABELS[s])
    ax.grid(alpha=0.25)


def fig_speed(rows):
    xs = [int(t[1:]) for t in SPEEDS]
    fig, axs = plt.subplots(1, 3, figsize=(14, 4.2))
    src = ["robot", "ideal", "realistic"]
    for ax, key, title in zip(axs, ["losses", "offset_rms_mm", "between_pct"],
                              ["Line losses per run", "Line offset rms (mm)",
                               "DN2-DN4 readings between 0.1 and 0.9 (%)"]):
        sweep_plot(ax, rows, SPEEDS, xs, key, src, jitter=1.5)
        ax.set_xlabel("line speed (mm/s)")
        ax.set_title(title, fontsize=10)
    axs[0].legend(fontsize=8)
    fig.suptitle("B1/B2 speed sweep (kp 55, ki 300): robot vs both twins", fontsize=11)
    fig.tight_layout()
    fig.savefig(OUT / "fig1_speed_sweep.png", dpi=150)


def fig_gain_ki(rows):
    fig, axs = plt.subplots(2, 2, figsize=(11, 7.5))
    src = ["robot", "ideal", "realistic"]
    for col, (pairs, name) in enumerate([(GAINS, "line_gain_mm_s (kp)"), (KIS, "line_ki_mm_s")]):
        tests, xs = zip(*pairs)
        jit = (xs[-1] - xs[0]) / 120
        sweep_plot(axs[0, col], rows, tests, xs, "losses", src, jitter=jit)
        sweep_plot(axs[1, col], rows, tests, xs, "pwm100_pct" if col == 0 else "offset_rms_mm", src, jitter=jit)
        axs[0, col].set_title(f"Losses per run vs {name.split()[0]} at 170 mm/s", fontsize=10)
        axs[1, col].set_title("Time at PWM 100 (%)" if col == 0 else "Line offset rms (mm)", fontsize=10)
        axs[1, col].set_xlabel(name)
    axs[0, 0].annotate("kp 40: 2 of 4 runs lost the line\nfor good (33/31 losses in 30 s)",
                       xy=(40, 20), xytext=(52, 26), fontsize=8, arrowprops=dict(arrowstyle="->", lw=0.8))
    axs[0, 0].legend(fontsize=8)
    fig.suptitle("B3/B4 gain and ki sweeps at 170 mm/s", fontsize=11)
    fig.tight_layout()
    fig.savefig(OUT / "fig2_gain_ki.png", dpi=150)


def fig_scatter(rows):
    """Each twin's per-test mean against the robot's, every test."""
    tests = SPEEDS + [t for t, _ in GAINS + KIS if t != "v170"]
    fig, axs = plt.subplots(1, 2, figsize=(10, 4.6))
    for ax, key, title in zip(axs, ["losses", "offset_rms_mm"], ["Losses per run", "Offset rms (mm)"]):
        r = np.array([values(rows, "robot", t, key).mean() for t in tests])
        top = 0
        for s in ["ideal", "realistic"]:
            m = np.array([values(rows, s, t, key).mean() for t in tests])
            top = max(top, m.max())
            mae = np.mean(np.abs(m - r))
            rho = np.corrcoef(np.argsort(np.argsort(r)), np.argsort(np.argsort(m)))[0, 1]
            ax.scatter(r, m, color=COLOURS[s], s=30,
                       label=f"{LABELS[s]}: mean |error| {mae:.1f}, rank corr {rho:+.2f}")
        top = max(top, r.max()) * 1.08
        ax.plot([0, top], [0, top], "k--", lw=0.8)
        ax.set_xlim(0, top)
        ax.set_ylim(0, top)
        ax.set_xlabel(f"robot ({title.lower()})")
        ax.set_ylabel("twin")
        ax.set_title(f"{title}: twin vs robot, 12 tests", fontsize=10)
        ax.legend(fontsize=8, loc="upper left")
        ax.grid(alpha=0.25)
    fig.tight_layout()
    fig.savefig(OUT / "fig3_twin_vs_robot.png", dpi=150)


def fig_ablation(rows):
    tests = ["v120", "v170", "v170_kp110", "v170_ki0"]
    src = ["robot", "ideal", "spots_only", "motors_only", "realistic"]
    fig, axs = plt.subplots(1, 2, figsize=(12, 4.2))
    w = 0.16
    for ax, key, title in zip(axs, ["losses", "between_pct"],
                              ["Losses per run", "DN2-DN4 in-between readings (%)"]):
        for j, s in enumerate(src):
            m = [values(rows, s, t, key).mean() for t in tests]
            ax.bar(np.arange(len(tests)) + (j - 2) * w, m, w, color=COLOURS[s], label=LABELS[s])
        ax.set_xticks(range(len(tests)))
        ax.set_xticklabels(tests)
        ax.set_title(title, fontsize=10)
        ax.grid(axis="y", alpha=0.25)
    axs[0].legend(fontsize=8)
    fig.suptitle("Ablation: which part of the realistic twin does the work", fontsize=11)
    fig.tight_layout()
    fig.savefig(OUT / "fig4_ablation.png", dpi=150)


def fig_diagnostics(rows, diag):
    names = [n for n in ["base", "levels", "motor_left", "motor_scale", "delay10", "delay20", "delay25",
                         "delay30", "delay40", "delay20_levels", "delay25_levels"] if n in diag]
    fig, axs = plt.subplots(1, 2, figsize=(13, 4.4), sharey=False)
    for ax, test in zip(axs, ["v120", "v170"]):
        robot = values(rows, "robot", test, "losses")
        m = [np.mean([r["losses"] for r in diag[n] if r["test"] == test]) for n in names]
        sd = [np.std([r["losses"] for r in diag[n] if r["test"] == test]) for n in names]
        ax.bar(range(len(names)), m, yerr=sd, color="#E45756", alpha=0.8, capsize=3)
        ax.axhspan(robot.min(), robot.max(), color="k", alpha=0.12, label=f"robot range ({len(robot)} runs)")
        ax.axhline(robot.mean(), color="k", lw=1.2, label="robot mean")
        ax.set_xticks(range(len(names)))
        ax.set_xticklabels(names, rotation=40, ha="right", fontsize=8)
        ax.set_title(f"{test}: realistic twin + one extra effect, losses per run (5 seeds)", fontsize=10)
        ax.grid(axis="y", alpha=0.25)
    axs[0].legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(OUT / "fig5_diagnostics.png", dpi=150)


BIN = 50  # mm along the path, as in the report's offset figure
FIRST_LOSS_MM = 400  # the robot's first loss is at about 410 mm
PROFILE_TESTS = ["v120", "v150", "v170", "v170_kp110", "v170_ki0", "v170_ki450"]


def profile(path, source):
    """Mean line offset per 50 mm along the path."""
    d = pe.load(path)
    a, b = pe.section(d, "signal")
    along, off = pe.offsets(d, a, b, CFG)
    if source in POINT_MODELS:
        off = true_offset(d, a, b)
    edges = np.arange(0, 950, BIN)
    out = np.full(len(edges), np.nan)
    for i, e in enumerate(edges):
        v = off[(along >= e) & (along < e + BIN)]
        if np.any(np.isfinite(v)):
            out[i] = np.nanmean(v)
    return edges + BIN / 2, out


def profiles(source, test):
    if source == "robot":
        with open(HERE / "run_sheet.csv", newline="") as f:
            files = [ROBOT_DIR / f"{r['log_name']}.csv" for r in csv.DictReader(f)
                     if r["test"] == test and r["group"] != "warmup" and not r["excluded"]]
    else:
        files = sorted((TWIN_DIR / source / test).glob("seed*.csv"))
    out = [profile(f, source) for f in files]
    return out[0][0], np.array([p for _, p in out])


def gap(a, b):
    ok = np.isfinite(a) & np.isfinite(b)
    return math.sqrt(np.mean((a[ok] - b[ok]) ** 2)), np.corrcoef(a[ok], b[ok])[0, 1]


def fig_profiles():
    """The report's offset-along-the-path figure, for the A1 runs."""
    fig, axs = plt.subplots(2, 3, figsize=(14, 7), sharex=True)
    stats = []
    for ax, test in zip(axs.flat, PROFILE_TESTS):
        x, robot = profiles("robot", test)
        rm = np.nanmean(robot, 0)
        # the robot's own run-to-run: each run against the mean of the others
        own = np.mean([gap(robot[i], np.nanmean(np.delete(robot, i, 0), 0))[0] for i in range(len(robot))])
        f = x < FIRST_LOSS_MM
        for i, p in enumerate(robot):
            ax.plot(x, p, color=COLOURS["robot"], lw=0.8, marker="o", ms=2, alpha=0.6,
                    label=f"robot, {len(robot)} runs" if i == 0 else None)
        line = [f"robot own {own:.1f}"]
        for s in ["ideal", "realistic"]:
            _, tw = profiles(s, test)
            tm = np.nanmean(tw, 0)
            g, r = gap(rm, tm)
            g4 = gap(rm[f], tm[f])[0]
            stats.append((test, s, g, r, own))
            ax.fill_between(x, np.nanmin(tw, 0), np.nanmax(tw, 0), color=COLOURS[s], alpha=0.2, lw=0)
            ax.plot(x, tm, color=COLOURS[s], lw=1.8, label=f"{LABELS[s]}: gap {g4:.1f} mm to 400, {g:.1f} whole")
        ax.axhline(0, color="0.7", lw=0.5)
        ax.axvline(FIRST_LOSS_MM, color="0.5", lw=0.6, ls=":")
        ax.set_title(test, fontsize=10)
        ax.legend(fontsize=7, loc="upper left")
        ax.grid(alpha=0.25)
    for ax in axs[1]:
        ax.set_xlabel("distance along the path (mm)")
    for ax in axs[:, 0]:
        ax.set_ylabel("line offset (mm, + = line to the left)")
    fig.suptitle("Line offset along the path, per 50 mm: robot runs vs twin means "
                 "(gap = rms difference from the robot's mean; dotted: 400 mm, before the first loss)", fontsize=11)
    fig.tight_layout()
    fig.savefig(OUT / "fig6_offset_profiles.png", dpi=150)
    return stats


def fig_profile_gaps():
    """Gap between each twin's mean offset profile and the robot's, every test."""
    tests = SPEEDS + [t for t, _ in GAINS + KIS if t != "v170"]
    fig, axs = plt.subplots(1, 2, figsize=(13, 4), sharey=True)
    for ax, (lo, hi, name) in zip(axs, [(0, FIRST_LOSS_MM, "0-400 mm (before the first loss)"),
                                        (0, 1e9, "whole path")]):
        own, gi, gr = [], [], []
        for t in tests:
            x, robot = profiles("robot", t)
            m = (x >= lo) & (x < hi)
            rm = np.nanmean(robot, 0)
            own.append(np.mean([gap(robot[i][m], np.nanmean(np.delete(robot, i, 0), 0)[m])[0]
                                for i in range(len(robot))]))
            gi.append(gap(rm[m], np.nanmean(profiles("ideal", t)[1], 0)[m])[0])
            gr.append(gap(rm[m], np.nanmean(profiles("realistic", t)[1], 0)[m])[0])
        k = np.arange(len(tests))
        ax.bar(k - 0.2, gi, 0.4, color=COLOURS["ideal"], label=f"ideal twin (mean {np.mean(gi):.1f})")
        ax.bar(k + 0.2, gr, 0.4, color=COLOURS["realistic"], label=f"realistic twin (mean {np.mean(gr):.1f})")
        ax.scatter(k, own, marker="_", s=250, color="k", zorder=3, label="robot run-to-run")
        ax.set_xticks(k, tests, rotation=40, ha="right", fontsize=8)
        ax.set_title(f"Offset profile gap to the robot's mean, {name}: realistic closer in "
                     f"{sum(r < i for r, i in zip(gr, gi))} of {len(tests)}", fontsize=10)
        ax.grid(axis="y", alpha=0.25)
    axs[0].set_ylabel("rms gap (mm)")
    axs[0].legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(OUT / "fig8_profile_gaps.png", dpi=150)


def fig_losses_gain(rows):
    """The report's losses-vs-gain figure, for the A1 runs."""
    fig, ax = plt.subplots(figsize=(6.5, 3.4))
    src = ["ideal", "realistic", "robot"]
    for gi in range(len(GAINS)):
        if gi % 2 == 0:
            ax.axvspan(gi - 0.5, gi + 0.5, color="0.94", lw=0, zorder=0)
    for k, s in enumerate(src):
        for gi, (t, g) in enumerate(GAINS):
            v = values(rows, s, t, "losses")
            x0 = gi + (k - 1) * 0.28
            ax.plot([x0, x0], [v.min(), v.max()], color=COLOURS[s], lw=0.8)
            ax.scatter(np.full(len(v), x0), v, color=COLOURS[s], s=16, zorder=3,
                       label=LABELS[s] if gi == 0 else None)
            ax.plot([x0 - 0.1, x0 + 0.1], [v.mean()] * 2, color=COLOURS[s], lw=2)
    ax.set_xticks(range(len(GAINS)), [str(g) for _, g in GAINS])
    ax.set_xlabel("follower gain kp (line_gain_mm_s), 170 mm/s, ki 300")
    ax.set_ylabel("losses per run")
    ax.legend(fontsize=8, ncol=3, loc="upper center")
    ax.grid(axis="y", alpha=0.25)
    fig.tight_layout()
    fig.savefig(OUT / "fig7_losses_vs_gain.png", dpi=150)


def main():
    rows = robot_rows()
    for m in MODELS:
        rows += twin_rows(m, TWIN_DIR)
    diag = {}
    for d in sorted(p for p in DIAG_DIR.iterdir() if p.is_dir()):
        if d.name in ("default_check", "default_check2"):
            continue
        diag[d.name] = twin_rows(d.name, DIAG_DIR)
    with open(OUT / "per_run.csv", "w", newline="") as f:
        all_rows = rows + [r for v in diag.values() for r in v]
        w = csv.DictWriter(f, fieldnames=list(all_rows[0]))
        w.writeheader()
        w.writerows({k: round(v, 3) if isinstance(v, float) else v for k, v in r.items()} for r in all_rows)

    fig_speed(rows)
    fig_gain_ki(rows)
    fig_scatter(rows)
    fig_ablation(rows)
    fig_diagnostics(rows, diag)
    fig_losses_gain(rows)
    fig_profile_gaps()
    print("offset profile vs robot mean: rms gap mm, r (robot's own run-to-run gap)")
    for test, s, g, r, own in fig_profiles():
        print(f"{test:12s} {s:10s} gap {g:4.1f}  r {r:+.2f}   (robot own {own:.1f})")

    keys = ["losses", "losses_per_m", "offset_rms_mm", "between_pct", "pwm100_pct", "time_s"]
    print(f"{'test':12s} {'source':12s} " + " ".join(f"{k:>13s}" for k in keys))
    for t in SPEEDS + [t for t, _ in GAINS + KIS if t != "v170"]:
        for s in ["robot"] + MODELS:
            print(f"{t:12s} {s:12s} " + " ".join(f"{values(rows, s, t, k).mean():13.2f}" for k in keys))
    print("\ndiagnostics (realistic twin + one effect)")
    for n, rs in diag.items():
        for t in ["v120", "v170"]:
            g = [r for r in rs if r["test"] == t]
            print(f"{n:15s} {t:5s} " + " ".join(f"{np.mean([r[k] for r in g]):8.2f}" for k in keys))


if __name__ == "__main__":
    main()
