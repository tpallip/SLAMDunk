"""Copy the Part C robot replays into the report's data folder.

    python3 bench/replay_twin/collect.py

Reads replay_sheet.csv. Each non-excluded row's
logs/a1_experiment/replays/<out_name>.csv goes to
reports/group_report/data/robot/replays/<out_name>.csv, with a line in
data/MANIFEST.csv.
"""
import csv
import shutil
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent
SRC = ROOT / "logs/a1_experiment/replays"
DST = ROOT / "reports/group_report/data/robot/replays"
MANIFEST = ROOT / "reports/group_report/data/MANIFEST.csv"


def main():
    known = {r["file"] for r in csv.DictReader(open(MANIFEST))}
    added = []
    for row in csv.DictReader(open(HERE / "replay_sheet.csv")):
        if row["excluded"].strip():
            print(f"{row['out_name']}: excluded ({row['reason']})")
            continue
        src = SRC / f"{row['out_name']}.csv"
        if not src.exists():
            print(f"{row['out_name']}: no log yet")
            continue
        shutil.copy2(src, DST / src.name)
        entry = f"robot/replays/{src.name}"
        if entry not in known:
            added.append([entry, str(src.relative_to(ROOT))])
        print(f"{row['out_name']}: copied")
    if added:
        with open(MANIFEST, "a", newline="") as f:
            csv.writer(f).writerows(added)
        print(f"{len(added)} lines added to {MANIFEST.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
