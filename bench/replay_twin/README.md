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
