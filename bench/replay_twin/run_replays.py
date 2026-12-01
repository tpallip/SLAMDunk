"""Twin replays of the robot's recorded path-course runs, with the same pure
pursuit as tools/trajectory_controller.py (the twin's PathReplay.pde).

    python3 bench/replay_twin/run_replays.py --set dev
    python3 bench/replay_twin/run_replays.py --set a1 --delays 10

dev: the development recordings that already have robot replays
(reports/group_report/data/robot/replays/). a1: the A1 speed-sweep
recordings at 120 and 170 mm/s (Part C of bench/a1_experiment/README.md).

Each recording is replayed by the ideal and the realistic twin, from the
course's start mark ("nominal") and from where the recording really started
("fitted", start_pose.py). Logs go to
logs/replay_twin/<set>/<model>_cmd<delay>_<start>/<recording>.csv.
"""
import argparse
import re
import shutil
import subprocess
from pathlib import Path

import start_pose

ROOT = Path(__file__).resolve().parents[2]
DATA = ROOT / "reports/group_report/data/robot"
OUT = ROOT / "logs/replay_twin"

MODELS = {
    "ideal": ["sensor_spot=0", "motor_dead_time_ms=0", "motor_lag_ms=0"],
    "realistic": [],
}
A1 = [f"a1_v{v}_kp55_ki300_run{r}" for v in (120, 170) for r in (1, 2, 3)]


def recordings(which):
    """(recording CSV, speed it was recorded and is replayed at)."""
    if which == "dev":
        names = sorted({p.name.split("_replay")[0] for p in (DATA / "replays").glob("path_*_replay?.csv")})
    else:
        names = A1
    return [(DATA / f"{n}.csv", int(re.search(r"_v(\d+)_", n).group(1))) for n in names]


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--set", choices=("dev", "a1"), default="dev")
    p.add_argument("--delays", type=int, nargs="+", default=[10, 20])
    args = p.parse_args()

    recs = recordings(args.set)
    starts = {}
    for rec, _ in recs:
        (x, y, th), before, after = start_pose.fit(rec)
        starts[rec] = [f"start_x_mm={x:.2f}", f"start_y_mm={y:.2f}", f"start_theta_deg={th:.3f}"]
        print(f"{rec.stem}: start ({x:+.1f}, {y:+.1f}) mm, {th:+.2f} deg; centreline rms {before:.1f} -> {after:.1f} mm")
    for model, overrides in MODELS.items():
        for delay in args.delays:
            for start in ("nominal", "fitted"):
                out = OUT / args.set / f"{model}_cmd{delay}_{start}"
                out.mkdir(parents=True, exist_ok=True)
                for rec, speed in recs:
                    cmd = ["processing", "cli", f"--sketch={ROOT / 'DigitalTwin'}", "--run", "batch", "1", "14", "path",
                           f"replay={rec}", f"replay_speed_mm_s={speed}", f"replay_cmd_delay_ms={delay}", *overrides,
                           *(starts[rec] if start == "fitted" else [])]
                    text = subprocess.run(cmd, capture_output=True, text=True, check=True).stdout
                    name = re.search(r"wrote (\S+)", text).group(1)
                    shutil.move(ROOT / "logs" / name, out / rec.name)
                    ended = "end of the path" in text
                    print(f"{out.name} {rec.stem}: {'reached the end' if ended else 'STOPPED EARLY'}")


if __name__ == "__main__":
    main()
