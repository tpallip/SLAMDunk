# TCP logger and controller

The logger connects to the StampC3's Wi-Fi access point and TCP server. It does
four things:

- collects sensor trials;
- records a full-state log;
- changes the robot's parameters at runtime, so you don't have to reflash;
- shows a live telemetry table.

Connect the computer to the robot's access point first, then run this from the
repository root:

```powershell
python tests\tcp_logger.py --config config\robot_params.json --watch
```

Command-line options:

| Option | Default | Purpose |
|---|---|---|
| `--host` / `--port` | `192.168.4.1` / `80` | Robot address |
| `--config file.json` | none | Load parameters as soon as it connects |
| `--watch` | off | Open the live table as soon as it connects |
| `--telemetry-csv` | `telemetry.csv` | Trial CSV, appended to and never overwritten |
| `--log-dir` | `logs` | Session transcripts and LOG CSVs |

## Commands

Type `help` in the logger to list these.

| Command | What it does |
|---|---|
| `start telemetry` / `stop telemetry` | Periodic `DATA` stream, every `telemetry_interval_ms` |
| `status` | Send one `DATA` record now |
| `trial <n>, <pct>` | Collect `trial_sample_count` fresh readings and add them to the trial CSV |
| `motor <l> <r>` | Set motor PWM, within ±`motor_pwm_limit` |
| `stop` | Stop both motors (also cancels a helper motion) |
| `move <mm>` / `rotate <deg>` | Middleware helper motion; prints `MOTION_DONE` when finished |
| `selftest` | 2 s hardware self-test. **The robot spins on the spot.** Prints `SELFTEST_DONE` |
| `odom-reset [x y theta]` | Reset the local odometry pose (mm, mm, rad) |
| `params` | List every parameter on the robot |
| `get <name>` / `set <name> <value>` | Read or change one parameter (changes take effect at once) |
| `load <file.json>` | Send every key in a JSON file and print a summary of which keys were accepted |
| `save-config <file.json>` | Write the robot's current parameters to JSON |
| `save` | Store the current parameters in flash, so they are reloaded at boot |
| `defaults` | Restore the compiled defaults and erase the parameters stored in flash |
| `log start [file.csv]` / `log stop` | Full-state `LOG` stream to a CSV file |
| `watch` | Live table that updates in place. Press `n` to switch DN1–DN5 between raw counts and normalised 0–1 values. Press Enter or Ctrl+C to return to the prompt |
| `quit` | Stop the motors and exit |

Every line sent or received is also written, with a PC timestamp, to
`logs/session_<date>_<time>.txt`.

## Parameters

Parameters are held in RAM on the robot (`StampC3_Template/RobotParams.h`).
The full list is in `config/robot_params.json`. In that file, keys that start
with `_` are treated as comments.

When the robot boots it loads the parameters saved with `save`. If nothing has
been saved, it uses the compiled defaults. Changing a geometry parameter
restarts the odometry count baseline but keeps the current pose.

The geometry values in `config/robot_params.json` come from the Pololu
dimensions drawing:

- wheel diameter 32.0 mm, so the radius is 16.0 mm;
- wheel separation 89.2 mm, which is the 96.0 mm outer width minus the 6.8 mm tyre width.

## Sensor calibration (normalised 0–1 readings)

Each surface sensor has its own pair of limits, `white_dn1..5` and `black_dn1..5`. The robot converts each reading like this:

```
norm = clamp((raw - white) / (black - white), 0, 1)     # 0 = white, 1 = black
```

The robot calculates this on every cycle. The results go into the `LOG` record (`dn1_norm..dn5_norm`) and into the line follower, whose `line_threshold` is now a 0–1 value (default 0.5). Raw readings are still in `DATA`, in `LOG` and in the trial CSV.

The default limits are the **median** raw readings at 0% and 100% blackness from the 30 Nov 2026 reference sweep on the single 17-box sheet, 300 samples per surface. They use a central value rather than the extreme values in `additional_info/Reflectance_Sensor_Calibration_Report.xlsx`, so a typical white reading comes out at 0 and a typical black at 1, and noise beyond the limits is clamped. They use the median rather than the mean because the robot shows periodic dropouts, where every sensor reads far too low about every 100 ms, and these pull a mean down.

To recalibrate, give the script a sweep that includes 0% and 100% boxes, or older trial CSVs:

```powershell
python tests\calibrate_sensors.py data\experiments\sweep_20261130_115331.csv   # prints a table plus JSON for robot_params.json
python tests\calibrate_sensors.py telemetry.csv                                 # older trial format also works
```

Paste the JSON into `config/robot_params.json`, then run `load` and, if you want the values kept after a reboot, `save`.

## Sensor experiments (course exercises 4–7)

These follow https://semtm0043-42.github.io/reflectance.html. They need a one-time install for the analysis:

```powershell
python -m pip install -r requirements.txt     # numpy, matplotlib
```

`tests\experiments.py` walks you through every step, one prompt at a time:

- **Enter** collects a stationary batch, after a settling wait of `--settle`, default 0.5 s.
- **r** throws away the previous batch and redoes it.
- **q** stops. Every batch collected so far is already saved.

After each batch it prints the median and SD of all five sensors, so you can spot a misplaced robot straight away.

Each run writes two files to `data/experiments/`:

- `<protocol>_<time>.csv`, in the course's long format: `test_name, surface_value, trial_num, sample_num, sample_time, sensor_num, sensor_reading`, plus the extra columns `blackness_pct, role, position_mm, rectangle_width_mm, direction`. `surface_value` is the course fill value, 255 × (1 − blackness/100), where 0 is black. The file can be loaded straight into the course Colab notebooks.
- `<same>.meta.json`, with the robot's parameters, the arguments, the shuffle seed and the sensor-index mapping.

Run `tests\reflectance_analysis.py`, then open `reports/<analysis>/summary.md` together with its PNG plots.

### Gain and non-linearity (Ex 4 and 5): `sweep`

Print one sheet with boxes at **0, 5, 10, 15, 20, 25, 30, 40, 50, 60, 70, 75, 80, 85, 90, 95 and 100 % blackness**. Put every box on one printout so they all share the same ink and paper. Each box must be large enough to cover all five sensors.

By default, the fit conditions are 0/20/40/60/80/100 and the other eleven boxes are held back. You can change both lists with `--fit` and `--holdout`.

```powershell
python tests\experiments.py sweep --config config\robot_params.json
python tests\reflectance_analysis.py gain data\experiments\sweep_*.csv --fit-range 20 80
python tests\reflectance_analysis.py nonlinearity data\experiments\sweep_*.csv
```

By default there are 3 passes (`--placements`) of 100 samples each (`--samples`).

**Order (`--order`, default `alternate`).** Pass 1 goes up from 0 to 100 %, pass 2 comes back down from 100 to 0 %, and pass 3 goes up again. At the start of each pass, lift the robot and put it down again. Within a pass, slide it from box to box, which keeps handling time short. The reversed passes stop slow drift (battery, temperature) from looking like part of the surface response; if drift is present, it shows up as a difference between the up passes and the down pass. `--order ascending` goes up on every pass, and `--order shuffled` uses a random order on each pass.

**Full-state log.** Every experiment also records the robot's `LOG` stream for the whole session, including the handling between batches, to `<name>_log.csv` next to the data file. This uses the same 26 fields as `log start` in the logger. `timestamp_ms` uses the same robot clock as `sample_time` in the experiment CSV, so you can line the two files up. At 100 rows/s, a sweep log is roughly 20–30 MB. To skip the log, use `--no-log`; to record less often, set `log_interval_ms` in the config. The analysis skips `_log.csv` files automatically, so `sweep_*.csv` is safe to use.

- **gain:** choose `--fit-range` from the plot, covering the region that looks linear. Don't choose it by chasing R². Held-back conditions are predicted and compared with the measurements.
- **nonlinearity:** compares a straight line `v̂=u`, a quadratic, and a power law `u^γ`, both per sensor and with one shared γ. The comparison is by held-back MAE.

### Measurement noise (Ex 6): `noise`

```powershell
python tests\experiments.py noise --points 20,60
python tests\reflectance_analysis.py noise data\experiments\noise_*.csv
```

This takes 3 placements at each operating point. Each placement is 1000 samples, about 10 s, and the third placement is held back. Keep the robot still and avoid shadows while it samples.

The report gives:
- per-trial statistics, including the number of distinct levels and the lag-1 autocorrelation;
- time series plots, then histograms with Gaussian and uniform models;
- the within-placement and between-placement spread, kept separate.

### Encoder counts per mm: `encoder`

Measures how many encoder counts correspond to a known distance when you roll the robot by hand. Use it to turn encoder counts into mm, for example to check hand positioning during the footprint traverse. It also gives the effective wheel radius.

```powershell
python tests\experiments.py encoder --distance 100 --placements 5
```

Tape a ruler down and put a pointer mark on the robot. Line the pointer up at 0, then follow the prompts: roll forward to 100 mm, let go, Enter; roll back to 0, let go, Enter. Each round trip gives one forward and one backward leg. Afterwards it prints, for each wheel:
- counts per mm, separately for forward, backward and all legs;
- counts per 10 mm, and mm per count;
- the effective wheel radius;
- the sign of the counts in each direction.

The nominal value is 358.3 / (2π × 16 mm) = 3.564 counts per mm, about 35.6 counts per 10 mm. Roll 100 mm rather than 10 mm: a ±0.5 mm ruler-reading error is then 0.5 % instead of 5 %.

### Spatial footprint (Ex 7): `footprint`

Use solid black strips of known width (the default `--widths 3,6,10,15,19,25`) printed on the same sheet as a large black area and a large white area. Measure the printed strip widths with a ruler first. The course's `printable_materials/testsheet_2.svg`, printed at 100 % scale, also works.

```powershell
python tests\experiments.py footprint --config config\robot_params.json --sensor 3 --direction both
python tests\reflectance_analysis.py footprint data\experiments\footprint_*.csv --sensor 3 --export-course
```

**Positions come from the wheel encoders (default `--position encoder`).** Lay each strip across the robot's path and roll the robot forwards and backwards over it.
- At the start of every traverse, put DN3 over the strip centre and press Enter; that encoder reading becomes 0 mm.
- For each target, a live line shows the current position, the distance still to move and DN3's normalised reading. Slide until the position is close to the target, let go, and press Enter.
- The CSV stores the **measured** position (`position_mm`, the mean of the encoder readings just before and after the batch) and the requested one (`target_mm`). Stopping a little off-target is fine.
- A batch during which the robot moved more than 0.5 mm is discarded automatically and collected again.
- The conversion is mm per count = 2π × wheel radius / counts per revolution, using the robot's own parameters. With the config's 16.9 mm radius this is 0.2964 mm per count. Load the config so the robot has it.

**Other details:**
- **Scan range:** each strip is scanned from −(w/2 + `--margin`) to +(w/2 + `--margin`) in `--step` mm steps (default margin 12 mm, step 1 mm). That is 29 targets for a 3 mm strip and 51 for a 25 mm strip. Lower `--margin` if neighbouring strips are closer than that, so each traverse only crosses white beyond the strip. `--from`/`--to` give a fixed range instead.
- **References first.** It takes 3 white and 3 black placements (`--reference-placements`), each at a different spot within a large white area and a large solid black area of the same printout. W and B are the median of the placement medians, as in the course notebook. The report lists every placement, so you can check the reference area is uniform.
- `--direction both` traverses each strip forwards, then backwards. `--repeats N` adds traverses after realignment. `--position manual` uses the older ruler-and-prompt method.
- `--export-course` also writes `reflectance_exercise07_references.csv` and `reflectance_exercise07.csv` in the exact format the course Colab notebook expects.

The report gives:
- the profile z(position) for each strip width, with SD error bars;
- for each traverse: the peak z, the FWHM, the 10–90 % edge width, and the profile centre. The centre's distance from 0 mm is the registration error of that traverse's zero;
- the narrowest strip that reaches the black reference (peak z ≥ 0.95);
- three footprint estimates: that narrowest strip, width / peak for narrower strips, and edge width / 0.8. These assume a uniform footprint;
- a repeatability table comparing the repeated traverses.

FWHM follows the *strip* width on broad strips, so it isn't a footprint measure; the edge width and the narrow-strip peaks are.

## Protocol

Each command is one line, ending with a newline.

- **Original:** `START TELEMETRY`, `STOP TELEMETRY`, `TRIAL,<n>,<pct>`, `STATUS`, `MOTOR,<l>,<r>`, `STOP`
- **Parameters:** `SET,<name>,<value>`, `GET,<name>`, `PARAMS`, `SAVE`, `DEFAULTS`
- **Logging:** `LOG START`, `LOG STOP`
- **Motion:** `MOVE,<mm>`, `ROTATE,<rad>`, `SELFTEST`, `ODOM_RESET[,x,y,theta]`

Responses:

- `DATA,...` has 14 fields: `timestamp_ms, x, y, theta, left_pwm, right_pwm,
  left_count, right_count, DN1..DN5, signal`.
- `LOG,...` has 26 fields: `timestamp_ms, read_ok_mask, DN1..DN5, left_count,
  right_count, left_pwm, right_pwm, odom_x, odom_y, odom_theta, mw_x, mw_y,
  mw_theta, mode, signal, motion_state, cfg_version, dn1_norm..dn5_norm`.
  The DN values are raw counts, and the `dn*_norm` values are calibrated to 0–1.
  - `read_ok_mask` shows which reads succeeded in that cycle: bit0 surface,
    bit1 encoders, bit2 middleware pose. 7 means all three succeeded.
  - `cfg_version` goes up on every parameter change, so each row can be
    matched to the parameters that were in use.
- `TRIAL_STARTED,<n>,<pct>,<count>`, then `TRIAL_SAMPLE,...` rows, then `TRIAL_DONE,<n>,<count>`.
- `PARAM,<name>,<value>`, and after a full listing `PARAMS_END,<version>`.
- `MOTION_DONE,<state>,<elapsed_ms>` and `SELFTEST_DONE,<state>,<masks...>,<deltas...>,<ranges...>`.
- `ACK,...` acknowledges a command. `ERROR,...` reports a problem, for example
  `ERROR,unknown_param,<name>` or `ERROR,out_of_range,<name>`.

Telemetry and logging are off by default. Both stop when the TCP client
disconnects. The firmware also stops the motors on disconnect if a non-zero
MOTOR command, a helper motion or the self-test is still running.

## Tests

The tests import `tcp_logger` directly, so run them from inside `tests/`:

```powershell
cd tests; python -m unittest
```
