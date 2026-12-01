"""Sensor delay and course sensor levels: chosen on the speed tests, checked
on the gain and ki tests.

    python3 bench/a1_experiment/sensing_fit.py

Every robot run has been seen, so choosing a twin setting from them is a
fit. To keep a fair check, the setting is chosen on the 6 speed tests only
(v120-v170) and then scored on the 6 gain and ki tests it never saw.

Candidates: sensor_delay_ms 0, 10, 15, 20, each with the bench (spin)
sensor levels or with the black levels the robot read while following
(99th percentile over the 18 speed-test runs; DN2, DN4, DN5 sit at the
sensor's 2942 cap). The controller always normalises with the bench levels,
as the robot does.

Rule, fixed before any run: lowest
  mean |offset error| / mean robot offset + mean |loss error| / mean robot losses
over the 6 speed tests (offset = rms line offset from the sensors, as for
the robot). Logs: logs/a1_experiment/sensing/<model>/<test>/seed<i>.csv.
"""
import csv
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import twin_summary as ts   # noqa: E402

LOGS = ROOT / "logs/a1_experiment/sensing"
TRAIN = [f"v{v}" for v in (120, 130, 140, 150, 160, 170)]
TEST = ["v170_kp40", "v170_kp80", "v170_kp110", "v170_ki0", "v170_ki150", "v170_ki450"]
DELAYS = (0, 10, 15, 20)
# black while following, 99th percentile of the speed-test runs (white kept from the bench)
COURSE_BLACK = {"dn1": 2287, "dn2": 2942, "dn3": 2510, "dn4": 2942, "dn5": 2942}
COURSE = [f"true_{k}_black={v}" for k, v in COURSE_BLACK.items()] + ["sensor_cap=2942"]


# measured after the course runs, not chosen: 5 ms from the timing firmware
# (bench/sensor_timing/), with the bench or the course levels
MEASURED = {"delay5_bench": ["sensor_delay_ms=5"], "delay5_course": ["sensor_delay_ms=5", *COURSE]}


def models():
    out = {}
    for d in DELAYS:
        out[f"delay{d}_bench"] = [f"sensor_delay_ms={d}"]
        out[f"delay{d}_course"] = [f"sensor_delay_ms={d}", *COURSE]
    return out


def run(model, overrides, cells):
    subprocess.run([sys.executable, str(HERE / "twin_batch.py"), model, *overrides, "--dir", str(LOGS),
                    "--cells", *cells], check=True, capture_output=True)


def twin_scores(model, cells):
    out = {}
    for c in cells:
        s = [ts.score(f) for f in sorted((LOGS / model / c).glob("seed*.csv"))]
        out[c] = (np.mean([x["sensor_rms_mm"] for x in s]), np.mean([x["losses"] for x in s]),
                  np.mean([x["true_rms_mm"] for x in s]))
    return out


def robot_scores():
    rows = list(csv.DictReader(open(HERE / "results/per_run.csv")))
    out = {}
    for c in TRAIN + TEST:
        r = [x for x in rows if x["source"] == "robot" and x["test"] == c]
        out[c] = (np.mean([float(x["offset_rms_mm"]) for x in r]), np.mean([float(x["losses"]) for x in r]))
    return out


def errors(tw, rob, cells):
    off = np.mean([abs(tw[c][0] - rob[c][0]) for c in cells])
    los = np.mean([abs(tw[c][1] - rob[c][1]) for c in cells])
    score = off / np.mean([rob[c][0] for c in cells]) + los / np.mean([rob[c][1] for c in cells])
    return off, los, score


def main():
    rob = robot_scores()
    print("fit on the speed tests:")
    fits = {}
    for model, ov in models().items():
        run(model, ov, TRAIN)
        tw = twin_scores(model, TRAIN)
        off, los, score = errors(tw, rob, TRAIN)
        fits[model] = score
        print(f"  {model:16s} offset error {off:.2f} mm, loss error {los:.1f}, score {score:.3f}   "
              + " ".join(f"{c} {tw[c][0]:.1f}/{tw[c][1]:.1f}" for c in TRAIN))
    print("  robot            " + " ".join(f"{c} {rob[c][0]:.1f}/{rob[c][1]:.1f}" for c in TRAIN))
    best = min(fits, key=fits.get)
    print(f"chosen: {best}")

    print("\ncheck on the gain and ki tests (not used to choose):")
    for model in dict.fromkeys(["delay0_bench", best]):
        run(model, models()[model], TEST)
        tw = twin_scores(model, TEST)
        off, los, score = errors(tw, rob, TEST)
        print(f"  {model:16s} offset error {off:.2f} mm, loss error {los:.1f}, score {score:.3f}")
        for c in TEST:
            print(f"     {c:11s} twin {tw[c][0]:.1f} mm / {tw[c][1]:.1f} losses (true pose {tw[c][2]:.1f})"
                  f"   robot {rob[c][0]:.1f} / {rob[c][1]:.1f}")


    print("\nmeasured values only, all 12 tests (after the course runs, so not a prediction):")
    for model in ["delay0_bench", *MEASURED, "delay0_course"]:
        cells = TRAIN + TEST
        ov = MEASURED.get(model) or models()[model]
        if not all((LOGS / model / c).exists() for c in cells):
            run(model, ov, cells)
        tw = twin_scores(model, cells)
        off, los, score = errors(tw, rob, cells)
        print(f"  {model:16s} offset error {off:.2f} mm, loss error {los:.1f}, score {score:.3f}, "
              f"twin losses {np.mean([tw[c][1] for c in cells]):.1f} (robot {np.mean([rob[c][1] for c in cells]):.1f})")


if __name__ == "__main__":
    main()
