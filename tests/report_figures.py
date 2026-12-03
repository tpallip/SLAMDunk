"""Figures and key numbers for the two Assessment 1 individual reports.

    python tests\\report_figures.py [--out reports/individual]

Report A (response shape and noise) uses the reference sweep and the two
noise runs; report B (area seen) uses the 3 mm footprint run. Every number
quoted in the reports is printed by this script so it can be traced to data.
Needs numpy and matplotlib (requirements.txt).
"""

import argparse
import collections
import csv
from pathlib import Path

import numpy as np

from reflectance_analysis import (
    SENSORS,
    _condition_means,
    fit_logistic,
    load_rows,
    logistic_curve,
    mae,
    placement_medians,
    profile_area,
    profile_centre,
)

ROOT = Path(__file__).resolve().parent.parent
DATA = ROOT / "data" / "experiments"
SWEEP = DATA / "sweep_20261130_115331.csv"
NOISE = [DATA / "noise_20261130_122043.csv", DATA / "noise_20261130_122343.csv"]
FOOTPRINT = DATA / "footprint_20261202_133810.csv"

# Categorical slots 1-5 of the reference palette (light mode), paired with
# distinct markers so sensor identity never relies on colour alone.
COLOURS = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac"]
MARKERS = ["o", "s", "^", "D", "v"]
INK, MUTED, GRID = "#191919", "#666666", "#d9d9d9"


def _style(plt):
    plt.rcParams.update({
        "font.size": 6.5, "axes.labelsize": 6.5, "axes.titlesize": 6.5,
        "xtick.labelsize": 6, "ytick.labelsize": 6, "legend.fontsize": 5.5,
        "axes.edgecolor": MUTED, "axes.labelcolor": INK, "xtick.color": MUTED,
        "ytick.color": MUTED, "axes.grid": True, "grid.color": GRID,
        "grid.linewidth": 0.4, "axes.spines.top": False, "axes.spines.right": False,
        "lines.linewidth": 1.0, "pdf.fonttype": 42, "font.family": "sans-serif",
    })


def _dropout_mask(arr, fraction=0.85, min_sensors=3):
    """Samples where >= min_sensors read below `fraction` of their batch median."""
    return (arr < fraction * np.median(arr, axis=0)).sum(axis=1) >= min_sensors


def _batches(rows):
    by = collections.defaultdict(lambda: collections.defaultdict(dict))
    for r in rows:
        by[(r["source"], r["pct"], r["trial_num"])][r["sample_num"]][r["sensor_num"]] = (
            r["reading"], r["sample_time"])
    out = {}
    for key, samples in by.items():
        order = sorted(samples)
        out[key] = (np.array([[samples[n][s][0] for s in SENSORS] for n in order], float),
                    np.array([samples[n][1][1] for n in order], float))
    return out


# ------------------------------------------------------------ report A ---

def response_shape(out, plt):
    medians = placement_medians(load_rows([SWEEP]))
    per = {}
    shared_u, shared_v = [], []
    for s in SENSORS:
        fit = _condition_means(medians, s, "fit")
        hold = _condition_means(medians, s, "holdout")
        b, w = fit[0.0][0], fit[100.0][0]
        conv = lambda t: (np.array([p / 100 for p in t]),
                          np.array([(t[p][0] - b) / (w - b) for p in t]),
                          np.array([t[p][1] / (w - b) for p in t]))
        fu, fv, fsd = conv(fit)
        hu, hv, hsd = conv(hold)
        per[s] = dict(b=b, w=w, fu=fu, fv=fv, hu=hu, hv=hv, sd=np.r_[fsd, hsd],
                      logistic=fit_logistic(fu, fv))
        shared_u += list(fu)
        shared_v += list(fv)
    shared = fit_logistic(shared_u, shared_v)

    print("== Report A: response shape (sweep {})".format(SWEEP.name))
    print("shared logistic u0 {:.3f} k {:.2f}".format(*shared))
    for s, d in per.items():
        lin = mae(d["hv"], d["hu"])
        logi = mae(d["hv"], logistic_curve(d["hu"], *d["logistic"]))
        sh = mae(d["hv"], logistic_curve(d["hu"], *shared))
        res = d["hv"] - d["hu"]
        print("DN{} b {:.1f} s {:.1f} | held-back MAE linear {:.3f} logistic {:.3f} shared {:.3f}"
              " | linear residual {:+.3f}..{:+.3f} | placement SD(v) median {:.4f}"
              " | logistic u0 {:.3f} k {:.2f}".format(
                  s, d["b"], d["w"], lin, logi, sh, res.min(), res.max(),
                  float(np.median(d["sd"])), *d["logistic"]))
    u = np.linspace(0, 1, 100001)
    v = logistic_curve(u, *shared)
    slope = np.gradient(v, u)
    print("shared logistic: v=0.5 at u={:.3f}; dv/du at u=0,0.1,0.5,0.9,1: {}".format(
        u[np.argmin(abs(v - 0.5))],
        ", ".join("{:.2f}".format(slope[int(x * 100000)]) for x in (0, 0.1, 0.5, 0.9, 1))))

    fig, (ax, rax) = plt.subplots(1, 2, figsize=(3.45, 1.85))
    line = np.linspace(0, 1, 201)
    ax.plot(line, line, ls="--", color=MUTED, lw=0.8, label="linear $\\hat v=u$")
    ax.plot(line, logistic_curve(line, *shared), color=INK, lw=1.0,
            label="shared logistic")
    for i, (s, d) in enumerate(per.items()):
        ax.plot(d["fu"], d["fv"], MARKERS[i], color=COLOURS[i], ms=2.6, mew=0.5,
                label="DN{}".format(s))
        ax.plot(d["hu"], d["hv"], MARKERS[i], color=COLOURS[i], ms=2.6, mew=0.5,
                mfc="none")
    ax.set_xlabel("printed blackness $u$ (fraction)")
    ax.set_ylabel("normalised reading $v$")
    ax.set_title("(a) filled: fit, hollow: held back", loc="left")
    ax.legend(loc="upper left", frameon=False, handlelength=1.2, borderaxespad=0.1,
              labelspacing=0.15)
    ax.set_xlim(-0.02, 1.02)
    ax.set_ylim(-0.04, 1.08)

    band = 2 * float(np.median(np.concatenate([d["sd"] for d in per.values()])))
    rax.axhspan(-band, band, color=GRID, alpha=0.7, lw=0)
    rax.axhline(0, color=MUTED, lw=0.5)
    for model, colour, marker, label in (("linear", COLOURS[1], "s", "linear"),
                                         ("logistic", COLOURS[0], "o",
                                          "logistic (per sensor)")):
        first = True
        for d in per.values():
            pred = d["hu"] if model == "linear" else logistic_curve(d["hu"], *d["logistic"])
            order = np.argsort(d["hu"])
            rax.plot(d["hu"][order], (d["hv"] - pred)[order], marker + "-", color=colour,
                     ms=2.0, lw=0.5, alpha=0.85, label=label if first else None)
            first = False
    rax.set_xlabel("printed blackness $u$")
    rax.set_ylabel("residual $v-\\hat v$")
    rax.set_title("(b) held-back residuals", loc="left")
    rax.legend(loc="lower left", frameon=False, handlelength=1.5,
               borderaxespad=0.1)
    fig.tight_layout(pad=0.3, w_pad=0.8)
    fig.savefig(out / "A_response_shape.pdf")
    fig.savefig(out / "A_response_shape.png", dpi=200)
    plt.close(fig)
    print("residual band ±{:.4f} (2x median placement SD)".format(band))
    return per, shared


def noise(out, plt, per):
    batches = _batches(load_rows(NOISE))
    print("== Report A: noise ({})".format(", ".join(p.name for p in NOISE)))
    sd = collections.defaultdict(list)       # (sensor, pct) -> within-trial SD (clean)
    medians = collections.defaultdict(list)  # (sensor, pct) -> trial medians
    dropout_trials = []
    for (source, pct, trial), (arr, t) in sorted(batches.items()):
        mask = _dropout_mask(arr)
        if mask.any():
            dropout_trials.append((pct, trial, int(mask.sum())))
        for i, s in enumerate(SENSORS):
            medians[(s, pct)].append(float(np.median(arr[:, i])))
            if not mask.any():
                sd[(s, pct)].append(float(np.std(arr[:, i], ddof=1)))
    print("trials with dropouts (pct, trial, samples):", dropout_trials)
    pcts = sorted({k[1] for k in sd})
    for s in SENSORS:
        span = per[s]["w"] - per[s]["b"]
        print("DN{} clean within-trial SD (us): {} | in v units: {} | SD of trial medians: {}"
              .format(s, ", ".join("{:g}%:{:.1f}".format(p, np.mean(sd[(s, p)])) for p in pcts),
                      ", ".join("{:g}%:{:.4f}".format(p, np.mean(sd[(s, p)]) / span)
                                for p in pcts),
                      ", ".join("{:g}%:{:.1f}".format(p, np.std(medians[(s, p)], ddof=1))
                                for p in pcts)))

    sweep_batches = _batches(load_rows([SWEEP]))
    n_drop = sum(int(_dropout_mask(a).sum()) for a, _ in sweep_batches.values())
    n_all = sum(len(a) for a, _ in sweep_batches.values())
    n_hit = sum(bool(_dropout_mask(a).any()) for a, _ in sweep_batches.values())
    print("sweep dropouts: {} of {} samples ({:.1f}%), in {} of {} batches".format(
        n_drop, n_all, 100 * n_drop / n_all, n_hit, len(sweep_batches)))

    fig, (ax, tax) = plt.subplots(1, 2, figsize=(3.45, 1.75),
                                  gridspec_kw={"width_ratios": [1, 1.15]})
    for i, s in enumerate(SENSORS):
        ys = [np.mean(sd[(s, p)]) for p in pcts]
        ax.plot(pcts, ys, MARKERS[i] + "-", color=COLOURS[i], ms=2.6, lw=0.7,
                label="DN{}".format(s))
    ax.set_xlabel("operating point (% black)")
    ax.set_ylabel("within-placement SD (µs)")
    ax.set_title("(a) clean placements", loc="left")
    ax.set_xticks(pcts)
    ax.set_ylim(0, None)
    ax.legend(loc="lower right", frameon=False, ncol=2, handlelength=1.2,
              columnspacing=0.6, borderaxespad=0.1, labelspacing=0.15)

    key = next(k for k in batches if k[1] == 0.0 and k[2] == 2)
    arr, t = batches[key]
    clean_key = next(k for k in batches if k[1] == 0.0 and k[2] == 1)
    carr, ct = batches[clean_key]
    mask = _dropout_mask(arr)
    first = int(np.nonzero(mask)[0][0])
    lo = max(0, first - 40)
    window = slice(lo, lo + 200)
    tt = (t[window] - t[lo]) / 1000
    tax.plot((ct[:200] - ct[0]) / 1000, carr[:200, 0], color=MUTED, lw=0.6,
             label="placement 1 (clean)")
    tax.plot(tt, arr[window, 0], color=COLOURS[0], lw=0.6, label="placement 2")
    tax.plot(tt[mask[window]], arr[window, 0][mask[window]], "o", color=COLOURS[1],
             ms=2.4, label="≥3 sensors <85 % of median")
    tax.set_xlabel("time (s)")
    tax.set_ylabel("DN1 reading on white (µs)")
    tax.set_title("(b) intermittent dropouts, 0 %", loc="left")
    tax.legend(loc="center right", frameon=True, facecolor="white", edgecolor="white",
               framealpha=1.0, handlelength=1.2, borderaxespad=0.1, labelspacing=0.15)
    fig.tight_layout(pad=0.3, w_pad=0.8)
    fig.savefig(out / "A_noise.pdf")
    fig.savefig(out / "A_noise.png", dpi=200)
    plt.close(fig)


# ------------------------------------------------------------ report B ---

def footprint(out, plt):
    rows = list(csv.DictReader(FOOTPRINT.open(encoding="utf-8")))
    sensor = "3"
    refs = collections.defaultdict(list)
    batches = collections.defaultdict(list)
    for r in rows:
        if r["sensor_num"] != sensor:
            continue
        if r["role"] == "reference":
            refs[(r["test_name"], r["trial_num"])].append(int(r["sensor_reading"]))
        elif r["test_name"] == "footprintTest":
            batches[(r["trial_num"], r["direction"], float(r["target_mm"]),
                     float(r["position_mm"]))].append(int(r["sensor_reading"]))
    white = [np.median(v) for k, v in sorted(refs.items()) if "White" in k[0]]
    black = [np.median(v) for k, v in sorted(refs.items()) if "Black" in k[0]]
    W, B = float(np.median(white)), float(np.median(black))
    print("== Report B: footprint ({}, DN{})".format(FOOTPRINT.name, sensor))
    print("white placement medians {} -> W {:.1f}; black {} -> B {:.1f}".format(
        white, W, black, B))
    traverses = collections.defaultdict(list)
    errors = []
    for (trial, direction, target, position), values in batches.items():
        m = float(np.median(values))
        traverses[(trial, direction)].append(
            (position, (m - W) / (B - W), float(np.std(values, ddof=1)) / (B - W)))
        errors.append(abs(position - target))
    print("positioning |measured - target|: mean {:.2f} mm, max {:.2f} mm, n {}".format(
        np.mean(errors), np.max(errors), len(errors)))
    width = 3.0
    summary = {}
    for key, pts in sorted(traverses.items()):
        pts.sort()
        x = np.array([p[0] for p in pts])
        z = np.array([p[1] for p in pts])
        peak = float(z.max())
        area = profile_area(x, z)
        half = peak / 2
        above = np.nonzero(z >= half)[0]
        i0, i1 = above[0], above[-1]
        left = np.interp(half, [z[i0 - 1], z[i0]], [x[i0 - 1], x[i0]])
        right = np.interp(half, [z[i1 + 1], z[i1]], [x[i1 + 1], x[i1]])
        centre = profile_centre(x, z)
        noise_z = float(np.median([p[2] for p in pts]))
        summary[key] = dict(x=x, z=z, e=np.array([p[2] for p in pts]), peak=peak,
                            area=area, centre=centre)
        print("trial {} {}: peak z {:.3f} at {:+.1f} mm | width at half peak {:.2f} mm | "
              "area {:.2f} mm | area/peak {:.2f} mm | contrast area/w {:.2f} | "
              "centre {:+.2f} mm | width/peak {:.1f} mm | median sample SD in z {:.3f}".format(
                  key[0], key[1], peak, x[int(np.argmax(z))], right - left, area,
                  area / peak, area / width, centre, width / peak, noise_z))

    colours = {"increasing": COLOURS[0], "decreasing": COLOURS[1]}
    markers = {"increasing": "o", "decreasing": "s"}
    names = {"increasing": "forward pass", "decreasing": "return pass"}

    fig, ax = plt.subplots(figsize=(3.45, 1.85))
    ax.axvspan(-width / 2, width / 2, color=GRID, lw=0, label="3 mm strip (nominal)")
    for key, d in sorted(summary.items()):
        ax.errorbar(d["x"], d["z"], yerr=d["e"], fmt=markers[key[1]] + "-", ms=2.4,
                    lw=0.7, elinewidth=0.5, capsize=1.2, color=colours[key[1]],
                    label=names[key[1]])
    ax.set_xlabel("encoder-measured DN3 position from strip centre (mm)")
    ax.set_ylabel("normalised reading $z$")
    ax.set_ylim(-0.03, 0.25)
    ax.legend(loc="upper left", frameon=False, handlelength=1.4, borderaxespad=0.1,
              labelspacing=0.2)
    fig.tight_layout(pad=0.3)
    fig.savefig(out / "B_profiles.pdf")
    fig.savefig(out / "B_profiles.png", dpi=200)
    plt.close(fig)

    # Figure 2: each traverse re-centred on its own profile centre (shift stated
    # in the caption), against a point sensor and a uniform footprint whose
    # width and contrast come from the same data (descriptive, not a validation).
    mean_area = float(np.mean([d["area"] for d in summary.values()]))
    mean_peak = float(np.mean([d["peak"] for d in summary.values()]))
    L = mean_area / mean_peak
    contrast = mean_area / width
    xs = np.linspace(-12, 12, 961)
    point = np.where(np.abs(xs) <= width / 2, 1.0, 0.0)
    uniform = contrast * np.clip(np.minimum(xs + L / 2, width / 2)
                                 - np.maximum(xs - L / 2, -width / 2), 0, None) / L
    fig, ax = plt.subplots(figsize=(3.45, 1.75))
    ax.plot(xs, point, color=MUTED, lw=0.8, ls="--",
            label="point sensor (1 mm)")
    ax.plot(xs, uniform, color=INK, lw=0.9,
            label="uniform {:.0f} mm, contrast {:.2f}".format(L, contrast))
    for key, d in sorted(summary.items()):
        ax.plot(d["x"] - d["centre"], d["z"], markers[key[1]], ms=2.4,
                color=colours[key[1]], label=names[key[1]])
    ax.set_xlabel("position from profile centre (mm)")
    ax.set_ylabel("normalised reading $z$")
    ax.set_xlim(-12, 12)
    ax.set_ylim(-0.03, 1.05)
    ax.legend(loc="center right", frameon=False, handlelength=1.4, borderaxespad=0.1,
              labelspacing=0.2)
    fig.tight_layout(pad=0.3)
    fig.savefig(out / "B_models.pdf")
    fig.savefig(out / "B_models.png", dpi=200)
    plt.close(fig)
    print("uniform-footprint descriptor: L = mean area / mean peak = {:.2f} mm, "
          "contrast = {:.2f}".format(L, contrast))


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--out", type=Path, default=ROOT / "docs" / "individual" / "figures")
    args = parser.parse_args()
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    _style(plt)
    args.out.mkdir(parents=True, exist_ok=True)
    per, _ = response_shape(args.out, plt)
    noise(args.out, plt, per)
    footprint(args.out, plt)


if __name__ == "__main__":
    main()
