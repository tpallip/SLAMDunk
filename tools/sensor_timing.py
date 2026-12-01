"""How old is the 3pi+'s line sensor data when the StampC3 reads it? (TODO 2.4)

Reads a logs/sensor_timing_<time>.csv saved by the logger after "timing on".
Each row is one control cycle: the StampC3's micros() at the read and the
3pi+'s own timestamp_us for the snapshot it returned.

    python3 tools/sensor_timing.py logs/sensor_timing_20261125_120000.csv [--speed 120]

- repeats: reads that got the same snapshot as the cycle before
- snapshot step: time between the snapshots we got, on the 3pi+'s clock.
  Not the 3pi+'s publish rate if it publishes faster than we read.
- age: read time minus snapshot time. The two clocks have an unknown offset
  (and drift), so a straight line is fitted and the fastest read taken as 0:
  the ages are relative, the spread is real.
"""
import argparse
import csv

import numpy as np


def unwrap_us(a):
    # micros() and timestamp_us are 32-bit and wrap every ~71 min
    d = np.diff(a) % 2**32
    return np.concatenate([[0], np.cumsum(d)]).astype(float) + a[0]


def stats(x, unit, scale=1.0):
    x = np.asarray(x) * scale
    return (f"median {np.median(x):.2f}, p95 {np.percentile(x, 95):.2f}, "
            f"p99 {np.percentile(x, 99):.2f}, max {x.max():.2f} {unit} (n={len(x)})")


def main():
    parser = argparse.ArgumentParser(description="Line sensor data age from a sensor_timing CSV.")
    parser.add_argument("csv")
    parser.add_argument("--speed", type=float, default=120.0, help="mm/s, to turn age into distance (default 120)")
    args = parser.parse_args()

    rows = [r for r in csv.DictReader(open(args.csv)) if r["ok"] == "1"]
    if len(rows) < 10:
        print("too few good rows")
        return
    t_ms = np.array([int(r["t_ms"]) for r in rows])
    read = unwrap_us(np.array([int(r["read_us"]) for r in rows], dtype=np.int64))
    dur = np.array([int(r["read_dur_us"]) for r in rows])
    ts = unwrap_us(np.array([int(r["surface_ts_us"]) for r in rows], dtype=np.int64))

    print(f"{len(rows)} good reads over {(read[-1] - read[0]) / 1e6:.1f} s")
    print("cycle period:   ", stats(np.diff(read), "ms", 1e-3))
    print("read duration:  ", stats(dur, "us"))

    new = np.concatenate([[True], np.diff(ts) != 0])
    print(f"repeats:         {100 * (1 - new.mean()):.1f} % of reads got the previous snapshot")
    print("snapshot step:  ", stats(np.diff(ts[new]), "ms", 1e-3))

    # age = read - snapshot, up to the clock offset and drift
    d = read - ts
    k, c = np.polyfit(read, d, 1)
    age = d - (k * read + c)
    age -= age.min()
    print(f"clock drift:     {k * 1e6:+.0f} ppm (3pi+ vs StampC3)")
    print("age (relative): ", stats(age, "ms", 1e-3))
    print(f"at {args.speed:g} mm/s:      ", stats(age * args.speed, "mm", 1e-6))
    print(f"first/last cycle t_ms {t_ms[0]} .. {t_ms[-1]} (join with the run CSV on t_ms)")


if __name__ == "__main__":
    main()
