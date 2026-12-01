# Path reproduction replays: robot vs twin (Part C)

Part C of `bench/a1_experiment/README.md`: replay the A1 speed-sweep
recordings with pure pursuit on the robot, and compare with the twin
replaying the same recordings.

The twin replays with the same pure pursuit as the robot
(`DigitalTwin/PathReplay.pde`, a port of `tools/trajectory_controller.py`)
and the firmware's `cmd` controller (`DigitalTwin/TwistController.pde`).
Commands reach the twin's controller 10 ms after the telemetry they answer,
the WiFi round trip measured on 13 Oct (median 10 ms, logs/latency_logger_*).

## Design

- **Recordings:** the 6 B1 runs at 120 and 170 mm/s (k_p 55, k_i 300):
  `reports/group_report/data/robot/a1_v{120,170}_kp55_ki300_run{1,2,3}.csv`.
- **Robot:** 2 replays per recording, 12 in all, in the shuffled order of
  `replay_sheet.csv` (seed 20261201). Each at the speed it was recorded at,
  lookahead 50 mm (the default).
  - Deviation from Part C, written before any replay: Part C asked for one
    replay per recording. The development replays differed by up to 3.6 mm
    between two replays of the same recording, so a second replay is needed to
    see that spread.
  - Also a deviation: Part C asked for each replay straight after its
    recording. The recordings were made on 29 Nov, so the replays are a
    later session, with a fully charged battery.
- **Twin:** both twins (ideal: `sensor_spot=0 motor_dead_time_ms=0
  motor_lag_ms=0`; realistic: the frozen 1a0cb1e models), 10 and 20 ms
  command delay, started from the course's start mark ("nominal") and from
  where the recording really started ("fitted", `start_pose.py`: the
  recorded path moved and turned until its DN3 point is closest to the
  course centreline).

## Predictions (made before any robot replay)

`predictions_a1.csv`, written 2026-12-01T21:04Z,
sha256 `3de84abade69a7632ebcbfb334d2d32e4e9c8ec43a3fc556bfe4d0898b58a11f`.

- Main prediction: the realistic twin, 10 ms delay, fitted start.
- Metric: line offset rms over the replay (mm), robot from its sensors
  (`tools/path_error.py`, lokum.json levels), twin from its true pose.
  Also the tracking rms (`off_mm`, odometry distance from the recorded path).
- Compared per recording: the twin against the mean and range of the
  robot's 2 replays; over all 6, the bias and mean |error|.

## Robot session

Same setup as Part B: A1 print taped flat and wiped, room lights on, fully
charged battery, `config/lokum.json` (the logger sends it on connect). No
firmware or config changes during the session.

Start one logger for the whole session (teleop and hub are on by default):

    python3 tools/logger.py --name a1_experiment/replays/session_telemetry

Then for each row of `replay_sheet.csv`, in order:

1. (The logger keeps running between replays.)
2. Place the robot as for the recordings: axle over the start cross, nose
   along the arrow. Hands off.
3. Run the replay:

       python3 tools/trajectory_controller.py reports/group_report/data/robot/<recording>.csv --speed <speed_mm_s> --out logs/a1_experiment/replays/<out_name>.csv

4. It stops itself at the end of the path (or if odometry is 50 mm off the
   path). Fill in the row: time, battery voltage if you have
   a meter, outcome (`end`, `off_path`, `touched`), notes.

**Exclusions (fixed now, as Part B):** only if the robot was touched, clearly
misplaced (re-place it instead, if you notice before starting), or more than
2 % of the rows are missing. Re-run an excluded replay straight away as
`replay3`. Never exclude a replay for a large error.

## After the session

    python3 bench/replay_twin/collect.py          # copies the replays into the report data
    python3 bench/replay_twin/analyse.py --set a1

The development recordings (19-27 Nov, A3 levels) are analysed the same way
with `run_replays.py --set dev` and `analyse.py --set dev`. That comparison
was made after the robot replays, so it isn't a prediction.

## Session and results (1 Dec 2026, 21:28-21:34)

13 replays, all reached the end of the path. One excluded by the rule
fixed above: `a1_v170_kp55_ki300_run1_replay1` lost 2.3 % of its rows (a
145 ms WiFi gap near the end) and was re-run straight away as `replay3`.
The rule was checked on the logger's telemetry: the replay controller's own
log skips 1-5 % of rows by design (it acts on the latest record when two
arrive together), as the development replays did. One logger ran for the
whole session (`logs/a1_experiment/replays/session_telemetry.csv`).

`python3 bench/replay_twin/analyse.py --set a1`, means over the 6 recordings:

| | Line offset rms, sensors (robot) / true pose (twin) | Tracking rms | Placement-free rms (post hoc) |
|---|---|---|---|
| Recordings | 6.76 | - | 5.53 |
| Robot replays | 6.64 (replay - recording, paired: -0.13) | 2.39 | 3.76 |
| Ideal twin, 10 ms, fitted start | 3.74 (bias -2.90) | 2.41 | 2.89 (bias -0.87) |
| Realistic twin, 10 ms, fitted start (main prediction) | 4.73 (bias -1.91) | 2.40 | 4.37 (bias +0.61) |

- The robot's replays were as good as their recordings (-0.13 mm paired).
- Tracking: both twins match the robot (2.3-2.5 vs 2.4 mm).
- Main prediction: the realistic twin was 1.9 mm too optimistic on the
  planned metric, inside the robot's two replays for 1 of 6 recordings. The
  ideal twin was 2.9 mm too optimistic.
- The robot's sensor-based offset (6.64) is 2.9 mm larger than its
  placement-free one (3.76). The placement-free measure is fitted, so it
  removes the robot's hand placement; the twin, started where the recording
  started, has none to remove (its two measures agree to about 0.5 mm). So
  most of the 2.9 mm is likely placement; odometry error and the darker
  course readings may add to it.
- Two replays of the same recording differed by up to 4 mm (sensor metric)
  with the same odometry path, so the difference is something odometry can't
  see, likely placement. (Corrected 1 Dec: a replay's fitted start only
  aligns its odometry shape with the course, so it says nothing about where
  the robot was put down; the start angles quoted here before were not
  placements.)
