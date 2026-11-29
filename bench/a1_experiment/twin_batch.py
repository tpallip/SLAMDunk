"""Twin batches for the A1 experiment: every test, one model, N seeds.

    python3 bench/a1_experiment/twin_batch.py <model> [--seeds 3] [--seconds 40] [key=value ...]

Logs go to <dir>/<model>/<test>/seed<i>.csv (--dir, default
logs/a1_experiment/twin). Extra
key=value pairs are passed to the twin for every test (e.g. sensor_spot=0).
"""
import argparse
import re
import shutil
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
# test: (speed mm/s, gain mm/s, ki mm/s), as in run_sheet.csv
CELLS = {f"v{v}": (v, 55, 300) for v in (120, 130, 140, 150, 160, 170)}
CELLS.update({f"v170_kp{k}": (170, k, 300) for k in (40, 80, 110)})
CELLS.update({f"v170_ki{i}": (170, 55, i) for i in (0, 150, 450)})


def main():
    p = argparse.ArgumentParser()
    p.add_argument("model")
    p.add_argument("overrides", nargs="*")
    p.add_argument("--seeds", type=int, default=3)
    p.add_argument("--seconds", type=int, default=40)
    p.add_argument("--cells", nargs="*", default=list(CELLS))
    p.add_argument("--dir", type=Path, default=ROOT / "logs/a1_experiment/twin", help="where the model folders go")
    args = p.parse_intermixed_args()

    for cell in args.cells:
        speed, gain, ki = CELLS[cell]
        out = args.dir / args.model / cell
        if out.exists():
            shutil.rmtree(out)
        out.mkdir(parents=True)
        cmd = ["processing", "cli", f"--sketch={ROOT / 'DigitalTwin'}", "--run", "batch",
               str(args.seeds), str(args.seconds), "path",
               f"line_speed_mm_s={speed}", f"line_gain_mm_s={gain}", f"line_ki_mm_s={ki}",
               *args.overrides]
        text = subprocess.run(cmd, capture_output=True, text=True, check=True).stdout
        # move each log the twin wrote into the cell's folder, named by seed
        for name in re.findall(r"wrote (\S+)", text):
            seed = re.search(r"_seed(\d+)\.csv", name).group(1)
            shutil.move(ROOT / "logs" / name, out / f"seed{seed}.csv")
        (out / "overrides.txt").write_text(" ".join(cmd[5:]) + "\n")
        print(cell, len(list(out.glob("seed*.csv"))), "runs")


if __name__ == "__main__":
    main()
