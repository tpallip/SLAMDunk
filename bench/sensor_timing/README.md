# Line sensor timing and the course sensor levels (1 Dec 2026)

Both measured after the A1 course runs, to explain the realistic twin being
steadier than the robot. Neither is a prediction.

## Sensor delay: how old is the reading the follower steers on?

Firmware: commit 9c76a5c (branch `pranay/twin_speed_sweep`), the experiment
firmware plus a `timing on` teleop command (off at boot) that sends, every
cycle, the StampC3's `micros()` at the sensor read, the read's duration and
the 3pi+'s own timestamp of the snapshot it returned. Built with
arduino-cli, FQBN `m5stack:esp32:m5stack_stamp_c3:CDCOnBoot=default`.

Logs here: `still.csv` (20 s on the start pad) and `follow_run1-3.csv`
(three path-course runs at 120 mm/s, k_p 55, k_i 300, `config/lokum.json`;
all reached the end pad). Analysis: `python3 tools/sensor_timing.py <log>`.

| | still | following (3 runs) |
|---|---|---|
| reads getting the previous snapshot | 0 % | 0 % |
| I2C read duration (median) | 0.89 ms | 0.88 ms |
| snapshot age, relative to the freshest | median 3.2, max 5.9 ms | median 3.7-3.9, max 7.6-8.3 ms |

- The 3pi+ refreshes its snapshot on its own clock, about every 5-6 ms; the
  StampC3 reads every 10 ms and gets whichever is newest, so the age is a
  sawtooth.
- The two clocks aren't synchronised, so the absolute age isn't measured.
  Adding the read (0.9 ms) and the 3pi+'s own sensor read (up to ~3 ms on
  black), the reading is about 4-7 ms old on average.
- Encoder timing isn't measured.

## Course sensor levels

While following (speed-test runs only, search spins left out), the 99th
percentile of each sensor is far above the black the bench spins gave:

| | DN1 | DN2 | DN3 | DN4 | DN5 |
|---|---|---|---|---|---|
| bench black (spins, lokum.json) | 2169 | 2773 | 2034 | 2265 | 2942 |
| black while following (p99) | 2287 | 2942 | 2510 | 2942 | 2942 |

2942 is the sensor's cap. So on the course the normalised readings reach 1
before a sensor is fully over the line. The twin's `true_dn<i>_black`
switch gives its sensors these levels while its controller still
normalises with the bench ones, as the robot does.

## Twin with these values (`bench/a1_experiment/sensing_fit.py`)

Error = mean |twin - robot| over the 12 A1 tests; score = offset error /
robot mean + loss error / robot mean.

| Twin | Offset error | Loss error | Twin losses (robot 9.0) | Score |
|---|---|---|---|---|
| frozen realistic | 2.72 mm | 5.7 | 3.3 | 1.00 |
| + 5 ms delay | 2.36 mm | 4.6 | 4.5 | 0.84 |
| + course levels | 1.58 mm | 4.0 | 5.2 | 0.66 |
| + both | 1.22 mm | 4.1 | 6.4 | 0.63 |

The same script fits the delay (0-20 ms, either levels) on the 6 speed
tests by a rule fixed before the runs and checks it on the 6 gain and ki
tests: the chosen 20 ms fails there (score 1.05, 28 and 44 losses at k_p 80
and 110 against 10 and 14). A 15 ms delay scores 0.48, but the timing above
rules out a sensor delay that long, so it stands in for something else.
