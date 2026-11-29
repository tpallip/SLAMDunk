# Re-run of the group report's experiments on the A1 path course

Every claim in reports/group_report/main.tex gets new data here, collected
with a design fixed in advance. The old runs were tuning runs. At most they
become "development data" in the report.

There are three rules:
1. **Calibrate first, then freeze.** Model values come from bench tests
   only (Part A). They're fixed before any course run.
2. **Predict first.** Both twins' predictions are saved and committed
   before the robot runs.
3. **One design for all course runs.** 3 runs per test, test order
   shuffled, fixed exclusion rules.

## The idea

Run the robot at rising speed. At each speed, compare it with an **ideal
twin** (point sensors, instant motors). Find the speed where the ideal
twin stops matching. Then compare the same robot runs with the
**realistic twin** (measured spots, dead time and lag). Finally, sweep the
line gain and ki at 170 mm/s to see which twin gets their effects right.

| Twin | Sensors | Motors | Overrides |
|---|---|---|---|
| Ideal | points | no dead time, no lag | `sensor_spot=0 motor_dead_time_ms=0 motor_lag_ms=0` |
| Realistic | A1 spots | 50 ms dead time, 66 ms lag | none (the frozen defaults) |

Both use the same frozen lokum.json (A1 levels, refit ff lines), the stall
below run-min and 15 counts of sensor noise.

## Which claim comes from which experiment

| Report claim | Evidence after the re-run |
|---|---|
| Sensor levels, spot σ (Table 3) | A1: done 29 Nov, 3 spins (bench/3.2_sensor_levels/a1_print/) |
| Motor dead time 40-60 ms, lag 42-110 ms | A2: done 29 Nov, 20 step runs (bench/1.7_step_response/a1_print/) |
| Speed vs PWM, right wheel faster | A2: steady speeds in the same step tests |
| Twin logic = robot logic | tools/twin_replay on the new robot logs |
| At low speed the ideal twin is enough | B1: speed sweep, 120 mm/s and up |
| The ideal twin breaks at speed; the realistic one doesn't | B1 + B2: break speed |
| Higher gain makes the robot worse (ideal twin says better) | B3: gain sweep at 170 |
| Motor at PWM 100 at high gain | B3: % time at PWM 100 per test |
| Integral windup causes the loss at the first direction change | B4: ki sweep at 170, plus the integral at each loss |
| Dead time is needed | A2 measurement + D ablation + wheel-lag analysis |
| Sensor spread is needed | D ablation + share of in-between readings |
| Search takes longer on the robot | search time per loss, every test |
| Twin path error predicts replay error | C: replays of the B1 recordings |
| Offset metric good to ~1 mm | twin true pose on every twin run |

Not redone, cited with their own n:
- wheel geometry, odometry drift, encoder counts (individual report)
- motor start PWM and the speed-loop hold (bench/1.2, bench/2.6)

The group report's claims don't rest on these.

## Fixed for every course run

- **Course:** the A1 print, taped flat in the same place, wiped before each
  session. Room lights on, no sunlight.
- **Start:** placed by hand by the same person, the same way every run:
  axle over the start pad's cross, nose along the arrow. Not measured;
  counts as part of the run-to-run spread.
- **Robot:** fully charged at the start of each session, wheels wiped. Swap
  batteries only between tests, and note it.
- **Follower:** `line_level` 0.3, `line_min_mm_s` 40, `line_start_ramp_ms`
  600, A1 sensor levels.
  - Centre point: `line_gain_mm_s` 55, `line_ki_mm_s` 300.
  - Each test changes one of speed, gain or ki from the centre point,
    nothing else.
  - The old 170 mm/s runs used ki 200, so they don't compare directly.
- **Firmware, twin and config:** frozen at one commit after Part A.

## Part A: bench calibration (before the freeze)

**A1. Sensor levels and spot: done.** 3 spins on the A1 line.
- The levels are in lokum.json.
- At the freeze, also set the twin's `_surface` σ to the A1 means:
  DN1 2.60, DN2 3.20, DN3 3.44, DN4 3.17, DN5 1.74.
- `line_width_mm` stays 15.0 (A1 mean 15.0).

**A2. Motor dead time, lag and steady speed: done.** 20 runs, 10 per
direction (bench/1.7_step_response/a1_print/report.md).
- Twin values: dead time 50 [48-52] ms (unchanged), τ 66 [64-68] ms
  (was 70).
- Left wheel ran 6-15 mm/s above its ff line, outside ±6 mm/s, so both
  ff lines in lokum.json were refit to the A2 fit: left 3.54 per PWM,
  offset 14.7 (was 3.66, 19.2); right 3.81, offset 9.5 (was 3.81, 10.7).

Open-loop PWM steps: `tools/step_test.py`, the same method as
bench/1.7_step_response. For each run:
1. Start the logger: `python3 tools/logger.py --name motors/step-response/a1_<dir>_<n>`.
2. Run `python3 tools/step_test.py run` (dir 1) or
   `python3 tools/step_test.py run --dir -1`.

Then run
`python3 tools/step_test.py report logs/motors/step-response/a1_*.csv`.

What it gives:
- Dead time L and lag τ per wheel and per step type (from rest / up /
  down / to 0), each with median, IQR and bootstrap 95 % CI over steps.
- Steady speed per PWM level, per wheel.

How the results go into the twin:
- **Dead time:** the median L pooled over up and down steps while moving,
  both wheels. This replaces the 50 ms.
- **Lag:** the median τ pooled the same way. This replaces the round 70 ms
  with a measured value.
- **Speed line:** if the steady speed is outside the old fit error (±6 mm/s)
  at any level, refit the twin's feedforward line. Otherwise keep it.
- **Sensitivity:** the CI ends of L and τ are used for the twin sensitivity
  runs (Part D): dead time 48 / 52 ms, τ 64 / 68 ms.
- The twin's model is still one value for both wheels. Per-wheel and
  from-rest differences are reported as a limitation, not added.

**A3. Optional: sensor delay** (`tools/sensor_timing.py`, firmware
`timing on`). Only use it if it's done before the freeze.

## Freeze

1. Put the A1/A2 values in: the A1 σ in lokum.json's `_surface`, and
   `motor_lag_ms` 66 as the twin's default (dead time stays 50).
2. Commit. Freeze commit: 1a0cb1e
3. No reflash. The firmware (StampC3_Template/) is unchanged since
   8dd8f15, and the logger sends lokum.json on every connect, checking
   each value.

## Part B: course tests

12 tests, 3 robot runs each (36 runs). Speed, gain and ki change one at a
time from the centre point (kp 55, ki 300). v170_kp55 is the centre at
170 mm/s and counts in all three sweeps.

| Group | Test | Speed (mm/s) | `line_gain_mm_s` | `line_ki_mm_s` |
|---|---|---|---|---|
| B1 speed | v120, v130, v140, v150, v160, v170 | 120-170 | 55 | 300 |
| B3 gain | v170_kp40, v170_kp80, v170_kp110 | 170 | 40 / 80 / 110 | 300 |
| B4 ki | v170_ki0, v170_ki150, v170_ki450 | 170 | 55 | 0 / 150 / 450 |

B2 needs no robot runs: it's the realistic twin against the B1 runs.

**Optional control, if time allows:** the gain sweep at 120 mm/s (kp 40,
80, 110, 9 runs). It would show that gain barely matters at low speed. Not
in the run sheet.

**Order:** `run_sheet.csv` lists the 12 tests in a shuffled order (seed
20261129). The 3 runs of a test are done back to back. Before them, 2
warm-up runs at the centre point at 120 mm/s (`exp_warmup1`,
`exp_warmup2`), not analysed. About 1-1.5 h with resets.

For each run:
1. Start the logger: `python3 tools/logger.py --name a1_experiment/robot/<log_name>`.
2. In teleop (after the logger has connected, because connecting resends
   lokum.json):
   - `set line_speed_mm_s <speed>`, `set line_gain_mm_s <gain>`,
     `set line_ki_mm_s <ki>`
   - `get` each of them, and check the replies.
   - Don't send `save`.
3. Place the robot the same way as always. Send `start`. Hands off until it
   stops on the end pad, or 30 s pass.
4. Stop the logger. Fill in that row of `run_sheet.csv`:
   - time
   - battery voltage (at the start of each test, if you have a multimeter)
   - outcome: `end_pad`, `lost` or `touched`
   - notes

**Exclusion rules (fixed now):** exclude a run only if
- it was touched or bumped during the run,
- it was clearly misplaced (if you notice before starting, re-place it
  instead of running it), or
- more than 2 % of its log rows are missing.

Excluded runs keep their log and row, with the reason written in. Re-run
them straight after the test under a new id. Never exclude a run for
losing the line. Any code or config change mid-session means starting that
test again, written up as a deviation.

### B1, B2: when does a twin "break"

Fixed now, before any data. At each speed, a twin breaks if either:
- **path:** the robot-to-twin path error is more than twice the robot's
  own run-to-run path error at that speed, or
- **losses:** the robot loses the line in at least 2 of its 3 runs and the
  twin in none of its 3 (or the other way round).

The **break speed** is the first speed where the ideal twin breaks. B2
then asks whether the realistic twin holds at that speed and above.

**Path error:** each run's odometry path, from start pad to end pad, as
the distance to the other path at each point, rms. Robot-to-twin uses all
3 x 3 pairs; robot run-to-run uses the 3 robot pairs.

    python3 bench/a1_experiment/path_vs_twin.py

It only analyses: it reads the robot logs named in run_sheet.csv
(excluded rows skipped) and the saved predictions, and writes
`results/path_vs_twin.csv`. It can be rerun after every test.
`--robot-model realistic` is a dry run with a twin standing in for the
robot.

## Part C: path reproduction replays

- Replay each B1 recording at 120 and 170 mm/s once (3 + 3 = 6 replays),
  with `tools/trajectory_controller.py`, placed the same way.
- Do it straight after the test that made the recording, so the battery is
  about the same.
- Metric: replay rms minus recording rms, paired.

## Part D: twin predictions and analysis

**Before any Part B run**, both twins, every test, 3 seeds, 40 s:

    python3 bench/a1_experiment/twin_batch.py ideal --dir logs/a1_predictions sensor_spot=0 motor_dead_time_ms=0 motor_lag_ms=0
    python3 bench/a1_experiment/twin_batch.py realistic --dir logs/a1_predictions

Done 29 Nov, with the ablation and sensitivity models below. Logs in
logs/a1_predictions/<model>/<test>/ (not in git). The scores and summaries
are committed in `predictions/`; that's the prediction.

Twin-only extras (no robot runs needed):
- **Ablation** at the break speed and 170: spots only
  (`motor_dead_time_ms=0 motor_lag_ms=0`) and motors only
  (`sensor_spot=0`). Shows which part of the realistic twin does the work.
- **Sensitivity** (realistic only):
  - dead time 48 / 52 ms and τ 64 / 68 ms (the A2 CI ends)
  - wider check: dead time 46 / 57 ms and τ 58 / 74 ms (the A2 per-run
    range)
  - σ ± 0.15 mm on DN1-DN4 and ± 0.36 mm on DN5 (the A1 vs A3
    difference). The A1 trial sd (0.02-0.06 mm) is too small to show
    anything, so it isn't used.

**Hypotheses (fixed now):**
- **H1, low speed:** the ideal twin doesn't break at 120 mm/s.
  - The realistic twin predicts 2.35 mm rms at 120 against the ideal
    twin's 0.75, so H1 may well fail. If it does, the result is "the
    ideal twin is never enough", and the break speed is 120.
- **H2, break:** the ideal twin breaks at some speed up to 170 mm/s, and
  the realistic twin doesn't break at that speed.
- **H3, gain:** at 170 mm/s the robot's losses per run rise from kp 40 to
  110 (Poisson regression slope > 0). The realistic twin's slope has the
  same sign; the ideal twin's doesn't.
- **H4, ki:** at 170 mm/s the robot's losses per run follow the
  realistic twin's U shape: lowest around ki 150-300, higher at both 0 and
  450. The ideal twin's steady fall (most losses at ki 0, none from 300)
  doesn't fit.
  - Reworded on 29 Nov after the twin predictions, before any robot run.
    The first wording ("losses rise with ki") didn't match either twin.
- **H5, mechanism:** in every 170 mm/s run that loses the line at the
  first direction change, the integral at the loss has the sign of the
  previous curve.

With 3 runs per test these are tests of direction and size, not of small
differences. The report says so.

**Measured from each run, the same code for robot and twin:**
- **Primary:** rms line offset (`tools/line_position.py`, config/lokum.json)
  and path error (above).
- **Line behaviour:** line losses, where each loss happens (mm along the
  path), and search time per loss.
- **Run outcome:** reached the end pad (yes/no), % time at PWM 100, run
  time.
- **Offset profile:** the per-50 mm profile.
- **Sensor viewpoint:** the share of DN2-DN4 readings between 0.1 and 0.9
  while following. Point sensors give ~0; spots should match the robot.
- **Motor viewpoint:** lag of encoder wheel speed behind PWM while
  following (cross-correlation peak), robot vs each twin.
- **Twin only:** the offset metric against the true pose.

**The results matrix:** one row per test. Columns: robot offset rms,
losses and end pad (mean ± sd over 3); then for each twin its offset rms,
losses, and path error to the robot; and whether it breaks. Figures:
offset rms and losses vs speed (robot and both twins, break speed marked),
and losses vs kp and vs ki at 170 mm/s.

**Statistics:**
- **Per test:** mean ± sd and the range of the 3 runs.
- **Robot vs twin:** the difference of means, and whether the twin's mean
  lies inside the robot's range.
- **Line losses:** Poisson regression on kp and on ki at 170.
- **Logic check:** tools/twin_replay on the new robot logs.

## Timeline

| Day | Work |
|---|---|
| Mon 30 | Freeze; both twins' predictions; path_vs_twin.py; commit predictions |
| Tue 1 | Part B (36 runs, ~1-1.5 h); Part C replays (~15 min) |
| Wed 2 | Analysis, matrix, figures, rewrite Method / Results / Discussion |
| Thu 3 | Check, page count, submit by 1 pm |
