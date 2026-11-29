# Twin predictions for the A1 experiment

Made 29 Nov 2026 21:38, before any Part B robot run
(bench/a1_experiment/README.md, Part D).

- Code: HEAD d68e074 plus uncommitted.patch (sha256 a79c2b08ddbe),
  the freeze edits: A1 sigma in _surface, motor_lag_ms default 66, A1
  levels, refit ff lines, per-sensor sigma override.
- lokum.json: the copy here, exactly as used.
- 12 tests x 3 seeds x 40 s, path course. <model>/<test>/seed<i>.csv, the
  command in each overrides.txt.
- <model>.csv: per-run scores (bench/a1_experiment/twin_summary.py).
  <model>.txt: per-test summary.

| Model | Overrides |
|---|---|
| ideal | sensor_spot=0 motor_dead_time_ms=0 motor_lag_ms=0 |
| realistic | none (spots, 50 ms dead time, 66 ms lag) |
| spots_only | motor_dead_time_ms=0 motor_lag_ms=0 |
| motors_only | sensor_spot=0 |
| sens_dead46/48/52/57 | motor_dead_time_ms=<n> |
| sens_lag58/64/68/74 | motor_lag_ms=<n> |
| sens_sigma_minus/plus | sigma -/+ 0.15 mm on DN1-DN4, -/+ 0.36 mm on DN5 |

The freeze commit 1a0cb1e contains exactly d68e074 + uncommitted.patch for
config/lokum.json and DigitalTwin/, so the predictions come from 1a0cb1e.
