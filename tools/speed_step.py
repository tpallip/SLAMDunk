"""One step of the speed sweep: twin runs at a follower speed, compared with the robot's.

Runs the twin in batch mode with line_speed_mm_s (and any other settings)
overridden for this step only, puts its logs in logs/speed_sweep/<name>/twin/,
then runs compare_runs.py against the robot logs you give it.

    python3 tools/speed_step.py 150                       # twin only, 10 x 60 s
    python3 tools/speed_step.py 150 line_gain_mm_s=70 --robot logs/run_a.csv logs/run_b.csv
    python3 tools/speed_step.py 150 --no-twin --robot ...  # reuse the twin logs already there

Robot side, for the same step: set the same values on the robot with
teleop (`set line_speed_mm_s 150`, ...), then run and log as usual.
The settings used are saved to logs/speed_sweep/<name>/settings.json and the
comparison to compare.txt.
"""
import argparse
import json
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SKETCH = ROOT / "DigitalTwin"
SWEEP = ROOT / "logs" / "speed_sweep"


def parse_args():
    p = argparse.ArgumentParser(description="Twin vs robot at one follower speed.")
    p.add_argument("speed", type=float, help="line_speed_mm_s for this step")
    p.add_argument("overrides", nargs="*", help="other settings for this step, key=value")
    p.add_argument("--robot", nargs="*", default=[], help="robot logger CSVs for this step")
    p.add_argument("--runs", type=int, default=10)
    p.add_argument("--seconds", type=int, default=60)
    p.add_argument("--start", choices=["acw", "cw"], default="acw")
    p.add_argument("--name", help="folder name (default v<speed>, plus the overrides)")
    p.add_argument("--no-twin", action="store_true", help="don't run the twin, use the logs already there")
    return p.parse_args()


def main():
    args = parse_args()
    settings = {"line_speed_mm_s": args.speed}
    for kv in args.overrides:
        key, _, value = kv.partition("=")
        if not value:
            sys.exit(f"expected key=value, got {kv}")
        settings[key] = float(value)
    name = args.name or "_".join([f"v{args.speed:g}"] + [f"{k}{v:g}" for k, v in settings.items()
                                                          if k != "line_speed_mm_s"])
    out = SWEEP / name
    twin_dir = out / "twin"

    if not args.no_twin:
        twin_dir.mkdir(parents=True, exist_ok=True)
        for old in twin_dir.glob("*.csv"):
            old.unlink()
        before = set((ROOT / "logs").glob("twin_*.csv"))
        cmd = ["processing", "cli", f"--sketch={SKETCH}", "--run", "batch", str(args.runs), str(args.seconds)]
        if args.start == "cw":
            cmd.append("cw")
        cmd += [f"{k}={v:g}" for k, v in settings.items()]
        print(" ".join(cmd))
        subprocess.run(cmd, check=True, cwd="/tmp")
        new = sorted(set((ROOT / "logs").glob("twin_*.csv")) - before)
        for f in new:
            shutil.move(str(f), twin_dir / f.name)
        print(f"{len(new)} twin runs in {twin_dir}")
    out.mkdir(parents=True, exist_ok=True)
    (out / "settings.json").write_text(json.dumps({"settings": settings, "start": args.start,
                                                    "robot": [str(r) for r in args.robot]}, indent=2) + "\n")

    twins = sorted(str(f) for f in twin_dir.glob("*.csv"))
    cmd = [sys.executable, str(ROOT / "tools" / "compare_runs.py"), "--start", args.start,
           "--seconds", str(args.seconds), "--plot", str(out / "compare.png")]
    if args.robot:
        cmd += ["--robot", *args.robot]
    if twins:
        cmd += ["--twin", *twins]
    result = subprocess.run(cmd, capture_output=True, text=True)
    text = result.stdout + "".join(l + "\n" for l in result.stderr.splitlines() if "Axes3D" not in l
                                   and "warnings.warn" not in l)
    (out / "compare.txt").write_text(text)
    print(text)
    print(f"saved {out / 'compare.txt'}")


if __name__ == "__main__":
    main()
