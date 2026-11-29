# Stage-2 twin baseline, all Part B cells

29 Nov 2026. Before the freeze, so a check of the setup, not the
pre-registered prediction.

## Setup

- `python3 bench/a1_experiment/twin_batch.py stage2 sensor_spot=0 motor_dead_time_ms=0`
- Path course (the 6 x A4 design printed on A1), 20 seeds per cell, 40 s.
- Stage 2: point sensors, no dead time. Still has the 70 ms lag, the stall
  below run-min and 15 counts of sensor noise.
- Config: lokum.json as it stands (uncommitted on top of d68e074):
  - A1 sensor levels
  - refit ff lines (left 3.54 / 14.7, right 3.81 / 9.5)
  - `line_ki_mm_s` 300 for every cell
- Scored with `bench/a1_experiment/twin_summary.py stage2`. Per-run
  numbers in `stage2_runs.csv`, logs in logs/a1_experiment/twin/stage2/.

## Results

| Cell | n | True offset rms (mm), mean ± sd [range] | Losses / run | End pad | Time (s) | PWM 100 (%) |
|---|---|---|---|---|---|---|
| v120_kp55 | 20 | 0.71 ± 0.02 [0.7-0.8] | 0 | 20/20 | 7.5 | 0.0 |
| v150_kp55 | 20 | 0.74 ± 0.04 [0.7-0.9] | 0 | 20/20 | 6.1 | 1.4 |
| v170_kp40 | 20 | 1.30 ± 0.24 [0.9-1.8] | 0 | 20/20 | 5.6 | 4.5 |
| v170_kp55 | 20 | 0.81 ± 0.07 [0.7-1.0] | 0 | 20/20 | 5.6 | 8.0 |
| v170_kp80 | 20 | 0.83 ± 0.03 [0.8-0.9] | 0 | 20/20 | 5.5 | 17.4 |
| v170_kp110 | 20 | 0.85 ± 0.04 [0.8-1.0] | 0 | 20/20 | 5.5 | 30.4 |

The true offset is at DN3, from the twin's true pose. The sensor-based
estimate (tools/line_position.py) reads 4.3-4.7 mm in every cell, but with
point sensors (0 or 1) that's the estimator's resolution, not the path.

## What it shows

- **Stage 2 never loses the line,** at any speed or gain. The offset stays
  under 1 mm except at kp 40 (1.3 mm). Seed-to-seed spread is tiny
  (sd ≤ 0.24 mm): the only randomness is sensor noise.
- **Gain makes it slightly worse, not better,** at 170 mm/s: 0.81 → 0.85 mm
  from kp 55 to 110. Only kp 40 stands out. The time at PWM 100 rises from
  8 % to 30 %.
- **Matches the report's stage-2 runs** at v120 and v170 kp 55/80/110
  (within 0.1 mm, same 0 losses).
- **Except v170_kp40:** the report's runs had 5-11 losses and 3.4-4.2 mm.
  Rerunning with ki 200 (what the old 170 runs used) gives 4-12 losses
  and 3.8 mm again. The A1 levels and ff refit change nothing (5 seeds
  each). So the difference is the design's single ki of 300, as intended.
