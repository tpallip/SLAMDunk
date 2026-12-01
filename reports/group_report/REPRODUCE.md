# Reproducing the group report with a fresh robot

Every number and figure in `main.tex` comes from the steps below. All paths
are from the repository root. Allow about one day: half for calibration,
1-1.5 h for the 36 course runs, the rest for the twin and the analysis.

Our robot is called `lokum`; its settings are `config/lokum.json`. With a
different robot, copy that file to `config/<your robot id>.json` and replace
the values in steps 2-4 with your own measurements. Never copy our numbers:
the point of the method is that the twin uses values measured on the robot
it predicts.

## 0. What you need

- Pololu 3pi+ with an M5Stack StampC3, firmware from `StampC3_Template/`
  (flash as in the top-level `README.md`, section 1). No firmware changes
  are needed; every setting below is sent by the logger.
- A laptop with Python 3.10+, numpy, scipy, matplotlib, and Processing 4
  with `processing cli` on the path (for the twin).
- The path course printed at 1:1 on A1 paper:
  `bench/path_reproduction/course_a1/course_full.pdf` (made by
  `python3 tools/path_course.py a1 <out_dir>`). Print at 100 % (no "fit to
  page"), check the 18.5 mm line width with a ruler, and tape the sheet
  flat. The twin's map of the same course is `DigitalTwin/surface_path.png`
  (from `path_course.py a4x6`), and the analysis uses its centreline,
  `bench/path_reproduction/course_a4x6/course_centreline.csv`.
- A mm grid (any printed grid) for the geometry calibration.

## 1. Logger and config

    python3 tools/logger.py --name <folder>/<run name>

connects over the robot's WiFi and sends `config/<robot id>.json` on every
connect, checking each value. Each run is saved as a CSV of 10 ms rows:
pose, PWMs, encoder counts, the five raw sensors and `signal` (1 while the
follower runs).

## 2. Wheel geometry (Table 3: geometry, odometry)

Method and analysis: `bench/geometry/geometry.md`.
- 250 mm drives forward and back, and 10 turns on the spot each way, with
  the end pose read off the grid.
- `python3 tools/move_test.py report logs/motors/geometry/...` gives the
  encoder side; the radius and separation follow from the ratio of measured
  to encoder distance and angle.
- Put `left/right_wheel_radius_mm` and `wheel_separation_mm` in the config.

## 3. Sensor levels and spots on the print (Table 3, A1)

Method: `bench/3.2_sensor_levels/a1_print/report.md`.
1. Place the robot's spin centre near the middle of a straight of the A1
   print, 3 times at different points.
2. Each time: `python3 tools/sensor_spread.py --spin 70 --turns 5 --both`.
3. Analyse each log with
   `python3 tools/sensor_spread.py <log> --line --radius 41.04 41.23 41.5 41.23 41.04`.
4. Put the mean white (5th percentile) and black (99th percentile) of each
   sensor in `dn<i>_white/_black`, and the mean spot width in
   `_surface.dn<i>_sigma_mm`. `_surface.line_width_mm` is the width the
   sensors see (15.0 mm for us).

## 4. Motor dead time, lag and speed line (Table 3, A2)

Method: `bench/1.7_step_response/a1_print/report.md`.
1. 20 runs of open-loop PWM steps on a white area of the print, 10 per
   spin direction, alternating:
   `python3 tools/logger.py --name motors/step-response/a1_dirP_<n>` then
   `python3 tools/step_test.py run` (or `--dir -1` for the other direction).
2. `python3 tools/step_test.py report logs/motors/step-response/a1_dir*.csv --out <folder>`
3. Twin values: the median dead time and lag over up and down steps while
   moving, both wheels (ours: 50 ms and 66 ms). They go in the twin's
   defaults, `motor_dead_time_ms` and `motor_lag_ms` in
   `DigitalTwin/MotorsModel.pde`.
4. If a wheel's steady speed is more than 6 mm/s off its feedforward line,
   refit `left/right_ff_offset_pwm` and `left/right_ff_mm_s_per_pwm` to the
   report's steady speeds.

## 5. Freeze, then predict (before any course run)

1. Commit the config and twin. Ours: commit `1a0cb1e`.
2. Run both twins on all 12 tests, 3 seeds, 40 s each:

       python3 bench/a1_experiment/twin_batch.py ideal --dir logs/a1_predictions sensor_spot=0 motor_dead_time_ms=0 motor_lag_ms=0
       python3 bench/a1_experiment/twin_batch.py realistic --dir logs/a1_predictions

3. Score them and commit the scores:
   `python3 bench/a1_experiment/twin_summary.py <model> --dir logs/a1_predictions --out bench/a1_experiment/predictions/<model>.csv`.

## 6. The 36 course runs (Figs 3 and 4)

Protocol: `bench/a1_experiment/README.md`, Part B. In short:
- Fully charged batteries, room lights on, the print wiped.
- Follow `bench/a1_experiment/run_sheet.csv` in its (shuffled) order: 2
  warm-up runs, then 12 tests x 3 runs. Each test changes one of
  `line_speed_mm_s`, `line_gain_mm_s` or `line_ki_mm_s` from the centre
  point (120-170 mm/s, gain 55, ki 300).
- For each run: start the logger
  (`--name a1_experiment/robot/<log_name>`), set the three values in teleop
  and read them back with `get`, place the robot by hand (axle over the
  start cross, nose along the arrow), send `start`, hands off until it
  stops on the end pad or 30 s pass. Fill in the run sheet row.
- Exclusion rules are fixed in advance (touched, misplaced, > 2 % rows
  missing). Never exclude a run for losing the line.

## 7. Analysis and figures

    python3 bench/a1_experiment/path_vs_twin.py      # path error, break check
    python3 bench/a1_experiment/plot_results.py      # all metrics, per_run.csv, check figures
    python3 reports/group_report/make_figures.py     # the report's figures and quoted numbers

`make_figures.py` reads only `reports/group_report/data/`; copy your logs
there under the names in `data/MANIFEST.csv` (it maps each file to its
original log).

## 8. Sensor delay (Discussion)

Found after the robot runs, so it is not a prediction. The twin's
`sensor_delay_ms` makes each sensor read where the robot was that long ago
(default 0, `DigitalTwin/RobotSimulation.pde`; the twin moves in 10 ms
steps, so use multiples of 10):

    python3 bench/a1_experiment/twin_batch.py delay20 --dir logs/a1_delay --seeds 5 sensor_delay_ms=20

To measure the delay on a robot instead of inferring it: commit 9c76a5c
(branch `pranay/twin_speed_sweep`, not merged into this one) adds a
`timing on` teleop command that streams each sensor read's 3pi+ timestamp,
and `tools/sensor_timing.py` to analyse it. It was never run on the robot.

## 9. Path reproduction replays (Table 5)

Protocol and results: `bench/replay_twin/README.md`.
1. Twin predictions first (both twins replay the six 120 and 170 mm/s
   recordings from step 6 with the robot's pure pursuit, commands 10 ms
   late), then commit them. Ours: commit `fbd1328`.

       python3 bench/replay_twin/run_replays.py --set a1
       python3 bench/replay_twin/analyse.py --set a1 --predict

2. Robot: one logger for the session, then each row of
   `bench/replay_twin/replay_sheet.csv` in order, placing the robot as for
   the course runs:

       python3 tools/trajectory_controller.py reports/group_report/data/robot/<recording>.csv --speed <speed> --out logs/a1_experiment/replays/<out_name>.csv

3. `python3 bench/replay_twin/collect.py`, then
   `python3 bench/replay_twin/analyse.py --set a1` for Table 5.

## Older data in the report

The rectangle (Table 4) and Fig. 1's course are from the development runs
of 19-27 Nov, logged the same way and listed in `data/MANIFEST.csv`. They
used the A3-calibrated levels (`config/lokum_a3.json`).
