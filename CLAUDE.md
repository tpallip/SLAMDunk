# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project overview

Teaching platform for Robotics Science and Systems (UoB coursework, team "SLAMdunk"). A Pololu 3Pi+ 32U4 robot is driven by an M5Stack StampC3 (ESP32-C3) that talks to closed robot middleware over I2C. There are three parts:

- `StampC3_Template/`: Arduino firmware for the StampC3 (C++).
- `DigitalTwin/`: Processing (Java) simulator of the same robot and controller, with a live-comparison mode against the real robot over TCP.
- `tests/`: Python TCP logger for collecting sensor trials from the robot, plus its unit tests.

## Commands

Python logger (connect the PC to the robot's Wi-Fi AP first; defaults to `192.168.4.1:80`):

```powershell
python tests\tcp_logger.py [--config config\robot_params.json] [--watch] [--log-dir logs] [--host H] [--port P] [--telemetry-csv path]
```

The full command list and wire protocol are in `tests/README.md`.

Unit tests. They import `tcp_logger` as a top-level module, so run them from inside `tests/`:

```powershell
cd tests; python -m unittest                  # all tests (logger, calibration, experiments, analysis)
cd tests; python -m unittest test_tcp_logger.TcpLoggerTests.test_builds_trial_telemetry_and_control_commands
```

Firmware: open `StampC3_Template/StampC3_Template.ino` in the Arduino IDE with the M5Stack ESP32 board package (board `M5StampC3`) and the Pololu `LSM6` and `LIS3MDL` libraries installed. Serial runs at 115200 baud. The WS2812 LED driver is vendored into `Robot.cpp`, so it needs no separate library. To check that it compiles without the IDE, use the IDE's bundled CLI:

```powershell
& "$env:LOCALAPPDATA\Programs\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe" compile --fqbn m5stack:esp32:m5stack_stamp_c3 StampC3_Template
```

Digital Twin: open `DigitalTwin/DigitalTwin.pde` in Processing; it needs the bundled `processing.net` library. Keys: `g` graphs, `t` track robot, `m` toggles sandbox/live-comparison, `+`/`-` zoom, arrow keys pan.

## Architecture

**Firmware control flow.** `loop()` calls `server.update()` (WiFi AP/TCP connection management) and then `controller.update(robot, server)`. `Controller_c::update` is gated by a `TaskTimer_c` (`update_interval_ms`, 10 ms by default). Each cycle it does the following:
1. refreshes surface sensors, encoders and pose over I2C, and records which reads succeeded in `read_ok_mask`;
2. updates local odometry;
3. handles Serial and TCP commands;
4. polls helper-motion and self-test completion;
5. sends `DATA` telemetry and `LOG` records when those streams are on.

`runLineFollower()` (WAITING → FOLLOWING_LINE ↔ SEARCHING_FOR_LINE → STOPPED) exists but is **not currently called** from `update()`.

**Runtime parameters.** Every tunable value is a field of `RobotParams_t` in `RobotParams.h`. That covers timing intervals, trial sample count, line-follower gains and thresholds, the motor PWM limit, and wheel geometry. A descriptor table in `RobotParams.cpp` drives set, get, listing, range checks and NVS save/load. NVS stores a blob plus a layout hash, so a stale blob is ignored after the struct changes.

`Controller_c::begin()` loads the stored values at boot. `applyParams()` pushes them into the timers, into `odometry` (re-baselining only when the geometry changed), and into the middleware motion-helper geometry.

**Sensor normalisation.** `Controller_c::normaliseSurface()` runs after each successful surface read and fills `surface_norm[5]` with `clamp((raw - white_dnN) / (black_dnN - white_dnN), 0, 1)`. A sensor whose black limit is not above its white limit reads 0.
- `lineDetected()` and the steering error in `runLineFollower()` both use `surface_norm`. That makes `line_threshold` a 0–1 value and `line_follow_gain` a PWM per unit of normalised error.
- `normalise_readings()` in `tcp_logger.py` mirrors the firmware formula for the `watch` view.
- The default limits are per-sensor medians at 0% and 100% blackness from the 30 Nov reference sweep. `tests/calibrate_sensors.py` regenerates them from trial or experiment CSVs, and a test checks that `config/robot_params.json` still matches that sweep.

To add a parameter, update all of these together:
- the struct field and its table row in the firmware;
- `KNOWN_PARAMS` in `tests/tcp_logger.py`;
- `config/robot_params.json`. A unit test checks that this file and `KNOWN_PARAMS` match.

**Hardware layering.**
- `Robot_c` is the only I2C client of the 32U4 middleware (address `0x08`). Its public members are *caches*: a failed transaction leaves them unchanged, and cached PWM is the last value requested, not a measurement. It owns `Wire.begin()`.
- `RobotIMU_c` reads the LSM6DS33 and LIS3MDL directly on the same bus and must be initialised *after* `Robot_c`. It deliberately returns raw counts with no filtering or bias removal.
- `i2c_datatypes.h` holds the packed binary protocol shared with the middleware firmware, which is not in this repo. Do not reorder fields or change their widths.
- `OdometryModel_c` is a student-editable Euler odometry model, separate from the middleware's `getPose()`. Telemetry x/y/theta come from this local model, not from `robot.pose`.

**TCP protocol (firmware ↔ `tcp_logger.py`).** Commands and replies are newline-terminated text; the full spec is in `tests/README.md`. The commands fall into four groups:
- telemetry and trials;
- parameters (`SET`, `GET`, `PARAMS`, `SAVE`, `DEFAULTS`);
- the full-state `LOG` stream, with 26 fields (raw DN1..DN5 plus normalised `dn*_norm`);
- motion (`MOVE`, `ROTATE`, `SELFTEST`, `ODOM_RESET`).

Firmware implementation details:
- `handleTcpCommand` first tries `handleParamCommand` and `handleMotionCommand`.
- New code sends replies with `Controller_c::sendFormatted`, which refuses to send anything over 255 bytes. Avoid `RobotWifiAP_c::printlnf`, which misbehaves on payloads over about 253 bytes.
- `tcp_control_active` means "stop the motors if the client disconnects". MOTOR, helper motions and the self-test set it.

Logger structure:
- `RobotSession` in `tcp_logger.py` owns the socket, the receiver thread and all output files: the trial CSV, the LOG CSV and an always-on session transcript in `logs/`.
- Request/reply commands (`load`, `save-config`) route replies through a queue while `collecting` is set.
- `watch` redraws `format_watch_table()` in place with ANSI codes, using only the standard library.

A separate Serial path accepts `trial_no,percentage` lines and writes one CSV record per line.

When you change the protocol, update these together:
- `Controller.cpp`;
- `tests/tcp_logger.py` (`build_command`, `parse_response`, the `*_COLUMNS` lists);
- `tests/README.md`.

**Digital Twin mirroring.** The `.pde` files reuse the firmware's class names (`Robot_c`, `Controller_c`, `TaskTimer_c`, `OdometryModel_c`) so controller code can move between the two. `Controller.pde` constants must stay aligned with the defaults in `StampC3_Template/RobotParams.h`, except the sensor threshold. The Digital Twin does not read the JSON config, and it does not normalise: it still uses a raw `LINE_THRESHOLD` of 1400 on simulated sensors, whereas the firmware uses a normalised 0.5. `Simulator` steps the model at a fixed 10 ms with catch-up, renders `surface.png` at 1 px/mm, and in live mode connects to `192.168.4.1:80` and parses telemetry in `TCPTelemetry_c`. On connect it sends `START TELEMETRY`, and `TCPTelemetry_c.parse` accepts `DATA,`-prefixed or bare 14-field records. If the `DATA` record layout changes, update this parser too.

**Sensor experiments (course exercises 4–7).**
- `RobotSession.collect_batch(n, pct)` in `tcp_logger.py` runs a firmware `TRIAL` and returns the samples in memory. While a batch is active, samples go to `batch_rows` instead of the trial CSV. It needs no firmware changes.
- `tests/experiments.py` builds a list of `Step`s per protocol (`sweep`, `noise`, `footprint`) and prompts for each one. It keeps the most recent batch in memory so that `r` (redo) never leaves bad rows in the file. It writes long-format CSVs and metadata JSON to `data/experiments/`.
- `tests/reflectance_analysis.py` holds the pure maths functions (fits, golden-section γ, noise statistics, FWHM) and per-exercise report writers. They output `summary.md` and PNG plots to `reports/`, which is gitignored.
- Only the analysis needs numpy and matplotlib (`requirements.txt`); the logger and the experiment runner use only the standard library.
- `sweep` order defaults to `alternate`: up 0→100, then down 100→0, then up again, lifting the robot only at the start of each pass. The reversed passes keep drift from being mistaken for surface response. `--order ascending|shuffled` is also available.
- Each experiment also records the full `LOG` stream for the whole session to `<name>_log.csv` (turn off with `--no-log`). `load_rows()` in the analysis skips `*_log.csv`, so `sweep_*.csv` globs are safe. Its `timestamp_ms` uses the same robot clock as the experiment CSV's `sample_time`.

## Reflectance experiments: method and results

The procedure follows the course page https://semtm0043-42.github.io/reflectance.html (exercises 4–7). The footprint strips are on the course's A3 `printable_materials/testsheet_2.svg`; print it at 100% scale.

**Terms used in the reports:**
- **Fit** conditions are the only ones a model is fitted to. **Held-back** conditions are predicted afterwards by the frozen model, which tests whether it generalises.
- **Residual** = measured − predicted. A random scatter around 0 means the model has the right shape. A consistent pattern, such as a wave, means the model has the wrong shape.
- **MAE** is the mean absolute residual, and **held-back MAE** is the number to compare models by.
- **Baseline** is the white (0%) reading. **Gain m** is µs of reading per % of blackness.
- For non-linearity, readings are normalised: `u = pct/100` and `v = (r − b)/(s − b)`.
- **R²** is not a model-selection criterion. The course says not to choose a fit range by maximising it.

**Data in `data/experiments/` (as of 30 Nov 2026):**
- `sweep_20261130_115331`: the **reference sweep**. It used one sheet with boxes at 0/5/10/15/20/25/30/40/50/60/70/75/80/85/90/95/100%, fit 0/20/40/60/80/100, the rest held back, 3 alternating passes of 100 samples each, plus a log CSV.
- `sweep_20261126_184055`: incomplete (7 batches, old default conditions).
- `sweep_20261126_185020`: an older **two-sheet** run, with fit boxes from one printout and held-back boxes from a different printout. Results from different prints are not comparable.
- `noise_20261130_122043` and `noise_20261130_122343`: two noise runs, not yet analysed.
- **Analyse the reference sweep by its exact file name.** A `sweep_*.csv` glob mixes all three sweeps.

**Findings from the reference sweep:**
- **S-shaped response.** All five sensors show the same residual wave against a straight line: slightly above it at 0–15%, below it at 20–50% (down to −190 µs), and above it at 60–95% (up to +230 µs). The straight line has R² ≈ 0.98, yet the residuals are systematic.
- **The residuals are about 10× the repeatability.** Held-back residuals are about 100–200 µs, while the SD across placements is mostly 1–15 µs. They are model-shape error, not noise.
- **Per-sensor gain** (µs per % blackness): DN1 15.0, DN2 22.4, DN3 16.6, DN4 20.7, DN5 18.5. That is about a 50% spread, against a shared gain of 18.6.
- **Per-sensor gains predict held-back boxes much better** for DN1 to DN4 (held-back MAE 47–107 against 98–192 with the shared gain). DN5 is about equal. This supports per-sensor calibration.
- **Saturation near black.** The 95% box reads as dark as 100% or darker (DN1 1404 against about 1394 µs; DN4 2014 against about 1921 µs), so the usable range ends at about 85–90%.
- **Some printed steps are not distinct.** The 70% and 75% boxes read the same on DN1, DN3 and DN4, and 85% reads higher than 90% on DN4. Printed % is a nominal halftone value, not measured reflectance.
- **Non-linearity, held-back MAE:**
  - linear 0.052–0.075;
  - **quadratic 0.036–0.050, the best for all five sensors**;
  - power law `u^γ` 0.049–0.064, with γ ≈ 0.99–1.20 (shared 1.11). A power curve bends only one way, so it cannot follow an S-shape.
  - On the fit boxes alone, the quadratic looks slightly worse than linear. Only the held-back test reveals that it is better.

**S-shaped models (added 2 Dec 2026)** in `reflectance_analysis.py nonlinearity`:
- **The models:**
  - **cubic** (4 parameters);
  - **logistic**, rescaled so v̂(0) = 0 and v̂(1) = 1, with 2 parameters (u₀, k), fitted per sensor and as one shared curve;
  - **piecewise-linear**, i.e. straight lines between the fit-condition means. It is a lookup table, so its fit MAE is 0 by construction.
- **Output:** the report adds a model × sensor held-back MAE table and a second plot, `nonlinearity_s_models.png`.
- **Held-back MAE on the reference sweep (mean over the five sensors):**

  | Model | Mean held-back MAE |
  |---|---|
  | linear | 0.063 |
  | power | 0.055 |
  | quadratic | 0.041 |
  | **logistic per sensor** | **0.022** (best on DN1–DN4) |
  | cubic | 0.024 |
  | shared logistic (u₀ 0.53, k 5.2) | 0.026 (best on DN5) |
  | piecewise | 0.026 |

- **Per-sensor logistic parameters:** u₀ 0.48–0.57, k 4.95–5.45.
- **Recommended model:** the logistic. It has 2 parameters and the best held-back MAE, and it improves on the linear model by about 3×. A shared logistic loses little, so one curve plus per-sensor white/black would do.
- **What is left is the print, not the model.** After any S-shaped model, every sensor and every model shows the same residual at each box: +0.01 to +0.03 at 10 and 15%, −0.02 to −0.04 at 50%, −0.03 to −0.06 at 75%, and +0.03 to +0.07 at 95%. These residuals are about 5× the placement SD of about 0.005. Errors that are tied to particular boxes and shared by all sensors point to the printed boxes being off their nominal %. No model in nominal u can remove them, so they set the floor of about 0.02 MAE.
- **Data-quality flag.** The 5% box has a large SD across placements on DN2, DN3 and DN4 (68–97 µs), so one placement was probably misplaced. Check it before relying on that point.
- **Periodic dropouts on all sensors.** About every 10th sample (roughly every 100 ms), all five sensors read far too low at the same moment. On white, DN1 drops from about 905 to about 220, which makes its SD 172 µs instead of about 40. This happened in about 24 of 300 white samples and 29 of 300 black samples. The interval matches the ESP32 Wi-Fi beacon (102.4 ms), so the cause is probably on the robot (Wi-Fi activity disturbing the sensor timing or supply), not the surface. Statistics that use the median (calibration, placement values) are robust to it. Means, SDs and noise models are not. Investigate further with the noise runs, and by comparing a run with the LOG stream switched off (`--no-log`).

**Calibration (done 30 Nov 2026).** `white_dn*` and `black_dn*` in `config/robot_params.json` and the `RobotParams.h` defaults are now the **medians** of the 0% and 100% batches in the reference sweep (300 samples each):
- white: DN1 905.0, DN2 771.5, DN3 553.0, DN4 627.0, DN5 922.0;
- black: DN1 2303.0, DN2 2866.0, DN3 2085.0, DN4 2546.5, DN5 2640.0.

To regenerate them, run `python tests\calibrate_sensors.py data\experiments\sweep_20261130_115331.csv`; it reads both trial CSVs and experiment CSVs. The median replaced the mean because the dropouts pulled the means down, for example DN1 white 855 against 905. `test_shipped_calibration_matches_reference_sweep` checks that the config matches this file. On the robot, run `load config\robot_params.json` then `save`, or reflash the firmware.

**Limitations to state in the write-up:**
- the x-axis is nominal printer %;
- there are only 3 placements per box;
- the 5% box has an outlier placement;
- the periodic sensor dropouts affect any mean-based statistic.

**Still to do:**
- pick `--fit-range` for gain by inspecting the plot (for example 20–80) and justify the choice;
- **check whether the S-shape comes from the print or the sensor.** Photograph or scan the sheet under even light, measure each box's grey level, and re-plot the readings against the measured values instead of the nominal %;
- **firmware linearisation** (inverse logistic or a lookup table), only if the sensors will be used to estimate line position rather than just threshold it;
- **confirm the 16.9 mm rolling radius (optional):** a self-driven check avoids any hand-rolling bias. Run `motor 30 30` for a few seconds, then `stop`, tape-measure the distance and compare it with the encoder counts;
- run the footprint experiment.

**Encoder test (2 Dec 2026)** (`encoder_20261202_125408`, 5 round trips of 100 mm rolled by hand; the earlier run `encoder_20261202_125026` is noisier):
- **Measured:** left 3.37 ± 0.035 and right 3.35 ± 0.034 counts per mm, i.e. **about 33.6 counts per 10 mm, or 0.30 mm per count**. Use this to convert counts to hand-rolled distance.
- **Conflict with the measured radius:** the wheel radius was measured as **16.3 mm** and is now in `config/robot_params.json`. With 358.3 counts per revolution that predicts 3.50 counts per mm, about 4% more than measured. Equivalently, the data implies a 17.0 mm radius at 358.3 counts/rev, or about 344 counts/rev at 16.3 mm. Possible causes: the counts-per-revolution spec does not match these motors, the tyres slip while being pushed, or the robot yaws so the side pointer travels a different distance from the wheels.
- **Yaw during the test:** forward and backward legs differ in opposite directions on the two wheels (left 3.39 forward against 3.35 back; right 3.33 against 3.37), which suggests the robot turned slightly on each leg.
- **Config not loaded for the run:** the robot had compiled defaults during the test (radius 16, separation 90). The test results don't depend on the parameters.
- **One-revolution check (tyre marked, rolled exactly one turn):** 360 counts over 106 mm.
  - 360 counts matches the 358.3 counts/rev spec within mark-alignment error, so the spec is correct.
  - 106 mm per turn gives an **effective rolling radius of 16.9 mm** (0.294 mm per count), which agrees with the 100 mm rolls (0.297 mm per count).
  - The remaining conflict is with the measured 16.3 mm radius (102.4 mm circumference). Either that measurement reads small (for example calipers squeezing the tyre), or both rolling tests share a pointer or yaw bias.
  - **Use 0.295 mm per count (≈ 34 counts per 10 mm) to convert counts to hand-rolled distance.** The config now uses the effective 16.9 mm (set 2 Dec 2026).

**Noise findings** (`noise_20261130_122043` at 20/60%, `noise_20261130_122343` at 0/100%; 3 placements × 1000 samples, the third held back). Analyse both files together.
- **Dropouts are intermittent.** All 6 trials at 20/60% are clean. At 0/100% they appear in 2 of 6 trials (0% trial 2, 100% trial 3), but they were in every batch of the sweep. Use the 20/60% results for the noise model; dropouts inflate the 0% σ from about 17 to 41 µs.
- **Size of the noise.** The within-placement SD is 17–22 µs at 20%, 22–27 µs at 60%, about 16–18 µs at 0% and 26–30 µs at 100% (clean trials).
- **Noise grows with the reading, sub-proportionally.** The reading rises about 3× from white to black while the SD rises about 1.6× (≈ √3, a shot-noise-like pattern). Give σ for each operating point.
- **Gaussian is adequate; uniform fails.**
  - The uniform model fails because held-back samples fall outside ±a.
  - The Gaussian has the better log-likelihood (about −4.3 against −5.1 at 20%).
  - ±2σ covers 92–96%; ±1σ covers 68–84%. The real distribution is more peaked than a Gaussian, with longer tails (MAD ≈ 9 µs against the Gaussian 0.674σ ≈ 13 µs).
- **Re-placing the robot matters on prints, not on paper.** The SD of placement medians is 0.6–2 µs at 0%, 8–27 µs at 60% and up to 36 µs at 100%, comparable to the sample noise. Each median comes from 1000 samples, so it is accurate to about 1 µs and these differences are real. A likely cause is halftone texture under the sensor footprint.
- **Samples are close to independent.** Lag-1 r is about −0.1 at 0–20% and up to +0.15 at 100%. With 90–150 distinct levels per trial, quantisation is negligible.

**Footprint analysis notes.**
- FWHM equals the *strip* width on broad strips, so it is not a footprint measure.
- The report estimates the footprint L three ways: the narrowest strip whose peak z ≥ 0.95; width / peak for narrower strips; and the 10–90% edge width / 0.8. All three assume a uniform footprint.
- References use 3 placements each, and W and B are the median of the placement medians, as in the course notebook.
- `--export-course` writes the two CSV files the course Colab notebook expects.
- **Positions are encoder-measured by default** (`--position encoder`, `run_footprint_encoder` in `experiments.py`). The operator rolls the robot by hand with the strip across its path:
  - Enter at the strip centre sets 0 mm;
  - a live read-out (`live_wait`, polling `STATUS`, with non-blocking keys from `_KeyWatcher`) shows the position and the distance to the target;
  - `position_mm` is the measured mean of the encoder readings before and after the batch, and `target_mm` is the requested position;
  - a batch is discarded if the robot moved more than 0.5 mm while sampling.
- **`--zero edge`** (bumper start, `--edge-offset 5`): the operator lines the front bumper up with the strip's near edge, so the sensor is 5 mm before the edge and Enter sets the position to −(w/2 + 5).
  - The scan runs exactly from −(w/2 + margin) to +(w/2 + margin), with margin defaulting to the edge offset.
  - With `--direction both`, the return leg on the same strip keeps the first leg's zero, so the robot is not lifted. Any direction-dependent shift between the legs is therefore backlash.
- mm per count comes from the robot's params: 2π × radius / counts per rev, so 0.2964 mm per count at 16.9 mm.
- Scan range per strip is ±(w/2 + `--margin`), default margin 12 mm. The default widths 3/6/10/15/19/25 mm match the user's own printed strip sheet.
- The report's "profile centre" (the midpoint of the z = 0.5 crossings, or of the half-peak crossings for narrow strips) measures each traverse's registration error. Positions are not re-labelled to remove it, as the course requires.
- The report also gives the profile **area** ∫z dx (equal to the strip width if the strip is as dark as the black reference and the response is linear) and **area / peak**, the footprint's equivalent width. Area / peak does not depend on the strip's contrast, whereas width / peak does.

**Footprint, 3 mm strip only (`footprint_20261202_133810`, DN3, one traverse each way, 1 mm steps):**
- Encoder positioning worked: measured positions are within about 0.2 mm of the targets.
- Peak z is only 0.17–0.18, so the footprint is much wider than 3 mm.
- **Footprint ≈ 7–9 mm**: area / peak is 9.0 mm on both traverses and the width at half peak is 7.1–7.7 mm. Width / peak gives 17 mm, but that is wrong here because the strip's effective contrast (area / width) is only about 0.5.
- The low contrast means a 3 mm line produces half the integrated signal a perfect black line would. Likely causes: the RC reading is not linear in covered area, the thin line prints less dense than the solid black box, or the strip is narrower than nominal. The wider strips will separate these.
- **Direction-dependent offset:** the profile centre is +4.1 mm going forward and +0.5 mm going back. A 3.6 mm difference with direction suggests gearbox backlash between the motor-shaft encoder and the wheel (about 1.8 mm each way), on top of a zero-mark error of about 2.3 mm.
- The black reference placements spread over 128 µs (1778–1906), so the black box is not uniform. White spread is 24 µs.
- DN1 and DN5 did not respond to the strip, and DN5 picked up another dark feature near +14 mm on the backward traverse.

## Data files

`telemetry.csv` (trial output) is tracked in git and is append-only by design. `sensor_test.csv` and `logs/` (session transcripts and LOG CSVs) are gitignored. `config/robot_params.json` is the parameter set to load. Its wheel radius is 16.9 mm, the effective rolling radius from the encoder tests (the tyre measured 16.3; the compiled default is 16.0) and its wheel separation 89.2 mm (from `3pi-plus-32u4-oled-robot-dimensions.pdf`; the compiled default is 90). Don't rewrite existing rows; earlier trials may use an older schema.
