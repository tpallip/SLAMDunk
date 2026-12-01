# Sensor levels on the A1 path-course print

29 Nov 2026. Calibration data (section C3 of notes/experimental_procedure.md),
not evaluation data.

## Method

Same measurement and analysis as the current lokum.json levels, which came
from one spin on the A3 print (logs/spread_cmd70_01.csv, 28 Oct,
bench/3.4_spatial_response/spread_cmd70_01_r41/).

- Robot's spin centre placed by hand near the middle of a straight on the A1
  line. Spun with `tools/sensor_spread.py --spin 70 --turns 5 --both`
  (5 turns each way at 70 deg/s, ~0.5 mm between samples).
- Batteries fully charged, room lights on.
- 3 trials at different points along the straight.
- Analysed with
  `tools/sensor_spread.py <log> --line --radius 41.04 41.23 41.5 41.23 41.04`.
  White = 5th percentile, black = 99th percentile of each sensor's readings
  while spinning.
- Pipeline check: re-running this on the A3 log reproduces the lokum.json
  values exactly.

| Trial | Log | Spin centre off line middle |
|---|---|---|
| 1 | logs/run_20261129_180515.csv | 2.7 mm |
| 2 | logs/run_20261129_180720.csv | 6.2 mm |
| 3 | logs/run_20261129_180822.csv | 9.2 mm |

All three: 10 turns, 40 edge crossings per sensor, heading scale
1.0003-1.0008.

## Results

| Sensor | White A3 | White A1 (mean ± sd) | Black A3 | Black A1 (mean ± sd) | Black slope with offset | A1 black at A3's offset | A1 − A3 |
|---|---|---|---|---|---|---|---|
| DN1 | 633 | 615 ± 1 | 1962 | 2169 ± 9 | 2.7 /mm | 2190 | +228 |
| DN2 | 666 | 651 ± 2 | 2629 | 2773 ± 16 | 3.9 /mm | 2800 | +171 |
| DN3 | 470 | 459 ± 0 | 1963 | 2034 ± 21 | 6.4 /mm | 2079 | +116 |
| DN4 | 643 | 627 ± 1 | 2186 | 2265 ± 21 | 6.7 /mm | 2309 | +123 |
| DN5 | 840 | 836 ± 1 | 2942 (cap) | 2942 (cap) | - | - | - |

The A3 spin was ~13 mm off centre. "A1 black at A3's offset" is a straight
line fitted through the 3 trials, extended to 12.3-13.5 mm (a small
extrapolation beyond 9.2 mm).

Spot width and the line width the sensors see:

| Sensor | σ A3 (mm) | σ A1 (mean ± sd) | Line width A3 | Line width A1 |
|---|---|---|---|---|
| DN1 | 2.66 | 2.60 ± 0.03 | 16.0 | 15.7 |
| DN2 | 3.30 | 3.20 ± 0.03 | 14.8 | 14.3 |
| DN3 | 3.30 | 3.44 ± 0.03 | 15.0 | 14.4 |
| DN4 | 3.14 | 3.17 ± 0.06 | 15.3 | 14.8 |
| DN5 | 2.10 | 1.74 ± 0.02 | 15.0 | 15.7 |

## What it shows

- **The A1 line reads darker than the A3 line.** DN1-DN4 black is 116-228
  counts higher, 6-12 times the trial-to-trial sd (9-21). This isn't
  explained by where the robot was placed: going from 2.7 to 9.2 mm off
  centre raises black by only 2.7-6.7 counts per mm.
- **White reads 1.5-3 % lower on every sensor.** This is a uniform shift.
  It could be the paper, or the sensors/room on a different day. This data
  can't separate the two (see below).
- **Effect on the follower with the old levels:**
  - On the A1 line DN1-DN4 normalise to 1.04-1.16 at full black, then are
    clipped to 1. The middle of the line flattens out and the edges move
    out slightly.
  - Steering uses DN2 − DN4. The two gain changes are similar (DN2 0.93,
    DN4 0.94 of the A1 range), so the left/right imbalance is only ~2 %.
  - The darker print is therefore unlikely to explain much of the 120 mm/s
    robot-twin gap. That is a hypothesis to test (H5), not yet a result.
- **The spot widths agree with A3 to within 0.15 mm on DN1-DN4,** so the
  twin's σ values still hold on the A1 print.
  - DN5 measures 0.36 mm narrower. It saturates at 2942 on both prints, so
    its profile is clipped and its σ is less reliable.

## Open

- **Print vs day:** one spin on the A3 print today would separate the effect
  of the print from day-to-day drift in the sensors or room.
- **DN5:** its true black level can't be measured (it saturates at the
  2942 cap).
- **lokum.json:** not changed yet. Proposed A1 levels are the 3-trial means
  in the table above.
