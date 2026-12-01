# Motor step response on the A1 print (A2)

29 Nov 2026. Calibration data for the twin's motor model (Part A2 of
bench/a1_experiment/README.md), not evaluation data.

## Method

- Open-loop PWM steps with `tools/step_test.py run`. The speed loop,
  feedforward and config play no part.
- The robot spun on the spot on a white area of the A1 print. Batteries
  fully charged.
- 20 runs, 10 per direction, alternating: a1_dirP_1, N_1, ... P_10, N_10
  in logs/motors/step-response/. Each run has 3 repeats of steps, coasts
  and a held-back block.
- **Data quality:**
  - Each log has one ~340 ms gap at the start (the config send), before
    the first step. No rows missing after it.
  - a1_dirN_8 is twice the usual length: the logger was left running for
    ~170 s after the sequence. The robot was still, so no extra steps.
  - The first a1_dirN_9 had a 0→60 hold cut off after 0.5 s and a 10 ms
    PWM pulse. That log was deleted and the run redone.
- **Analysis:**
  `tools/step_test.py report logs/motors/step-response/a1_dir*.csv --out bench/1.7_step_response/a1_print`.
  - It fits a dead time L and a first-order lag τ to the encoder counts of
    each step.
  - The CIs below come from a bootstrap of the median over steps (5000
    resamples).
- **Result:** 2040 wheel steps, all fitted. The held-back steps (0→40,
  40→70, 70→40) aren't used in any fit.

## Results

**Twin values** (median over up and down steps while moving, which is the
case during line following):

| | n | Dead time (ms) [95 % CI] | τ (ms) [95 % CI] |
|---|---|---|---|
| Left | 300 | 50 [48-52] | 86 [78-91] |
| Right | 300 | 50 [48-52] | 62 [60-62] |
| **Both wheels** | 600 | **50 [48-52]** | **66 [64-68]** |

**By step type** (both wheels):

| Step | n | Dead time | τ |
|---|---|---|---|
| From rest | 480 | 94 [94-96] | 64 [62-65] |
| Up, moving | 240 | 56 [56-58] | 60 [58-62] |
| Down, moving | 360 | 44 [42-46] | 78 [72-86] |
| To PWM 0 | 480 | 67 [66-70] | 44 [42-46] |

The left wheel's downward τ is the slow one: 112 ms median, against 60 ms
on the right.

**Repeatability while moving** (both wheels), dead time / τ per run:
- +1 runs: 46/70, 48/68, 46/68, 50/58, 48/63, 51/66, 52/61, 55/61, 51/66,
  48/66
- −1 runs: 57/69, 50/72, 52/66, 48/66, 48/66, 48/69, 47/71, 52/65, 49/74,
  49/70

Per run, dead time spans 46-57 ms and τ 58-74 ms. Direction medians are
50 vs 50 ms dead time and 64 vs 68 ms τ.

**Held-back steps** (predicted from the median model, never fitted):
- 6-7 % rms speed error on steps while moving
- 9-11 % from rest

**Steady speed vs PWM** (|speed| at the end of each 2.5 s hold, mm/s):

| PWM | Left measured | Left current ff line | Right measured | Right current ff line |
|---|---|---|---|---|
| 30 | 52.3 ± 3.5 | 39.5 | 76.7 ± 1.8 | 73.5 |
| 50 | 127.4 ± 4.5 | 112.7 | 155.6 ± 1.5 | 149.7 |
| 60 | 162.2 ± 3.7 | 149.3 | 193.9 ± 1.7 | 187.8 |
| 80 | 230.4 ± 6.1 | 222.5 | 269.1 ± 1.3 | 264.0 |
| 100 | 301.8 ± 10.7 | 295.7 | 342.5 ± 1.9 | 340.2 |

New straight-line fits over PWM 30-100:
- Left: 3.541 mm/s per PWM, offset 14.7 PWM (rms residual 6.0 mm/s)
- Right: 3.809 mm/s per PWM, offset 9.5 PWM (rms residual 2.1 mm/s)

Current lokum.json:
- Left: 3.66 per PWM, offset 19.2
- Right: 3.81 per PWM, offset 10.7

## What it shows

- **The dead time is confirmed, the lag is a bit shorter.** The report
  used 50 ms dead time and a "round" 70 ms lag. The new pooled values are
  50 [48-52] ms and 66 [64-68] ms. The dead time matches exactly; 70 ms is
  just outside the τ CI. These are bench measurements, taken before any of
  the new course runs.
  - With the first 6 runs only, the values were 48 [46-52] and 70 [65-72].
    The 14 extra runs moved them by 2 and 4 ms.
- **It agrees with the October floor tests:**
  - Then: from rest 98/98 ms, up 59/56, down 40/50.
  - Now: 94, 56, 44 (both wheels). The paper surface doesn't change the
    timing.
- **What the one-value model leaves out:**
  - The left wheel lags more than the right (τ 86 vs 62 ms), mostly when
    slowing down.
  - The dead time from rest (94 ms) is twice the moving value.
  - The twin uses one value for both wheels, so these differences are a
    known limitation. The 600 ms start ramp means a run starts from rest
    only once.
- **The left wheel runs faster than its feedforward line,** by 6-15 mm/s
  (most at low PWM). That's outside the ±6 mm/s limit set in the plan. The
  right wheel is within 2-6 mm/s.
  - In the twin, the motor's true speed line is the same as the
    controller's feedforward, so the twin's feedforward is perfect.
  - The robot's speed loop has to correct the left wheel's 6-15 mm/s.
- **Refit done:** both ff lines in lokum.json now use the new fit (left
  3.54 / 14.7, right 3.81 / 9.5). That changes the robot's feedforward
  and the twin's motor line together.

## Twin settings from this test

- `motor_dead_time_ms` = 50 (the code default, unchanged).
- `motor_lag_ms` = 66 (was 70).
- Sensitivity runs: dead time 48 and 52, τ 64 and 68 (the CI ends). Also
  the per-run range (dead time 46-57, τ 58-74) and the per-wheel τ (62
  and 86) as a wider check.
