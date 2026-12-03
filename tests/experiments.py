#!/usr/bin/env python3
"""Guided multi-trial reflectance-sensor experiments (course exercises 4-7).

Walks the operator through every placement / position, collects a stationary
batch of fresh surface readings for each, and appends them to a long-format
CSV that follows the course column layout (plus a few extra columns):

    test_name,surface_value,trial_num,sample_num,sample_time,sensor_num,
    sensor_reading,blackness_pct,role,position_mm,rectangle_width_mm,direction

Protocols:
    sweep      gain + non-linearity (Ex 4/5): fit and held-back blackness %
    noise      measurement noise (Ex 6): repeated long batches at fixed points
    footprint  spatial footprint (Ex 7): strip traverses in mm steps
    encoder    encoder counts per mm: roll the robot a known ruler distance by hand
    encoder    encoder counts per mm: roll the robot a known ruler distance

Run from the repository root, e.g.:
    python tests\\experiments.py sweep --config config\\robot_params.json
"""

import argparse
import csv
import json
import math
import random
import statistics
import sys
import time
import dataclasses
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from tcp_logger import (  # noqa: E402
    RobotSession,
    _KeyWatcher,
    calibration_from_params,
    connect_to_robot,
    normalise_readings,
)

SENSOR_COUNT = 5
CSV_COLUMNS = [
    "test_name",
    "surface_value",
    "trial_num",
    "sample_num",
    "sample_time",
    "sensor_num",
    "sensor_reading",
    "blackness_pct",
    "role",
    "position_mm",
    "rectangle_width_mm",
    "direction",
    "target_mm",
]
DN_MAPPING_NOTE = ("reading index i is recorded as sensor_num i+1 (DN1..DN5); "
                   "verify physically which index is the left-most sensor")


@dataclass
class Step:
    """One stationary batch to collect."""
    test_name: str
    prompt: str
    blackness_pct: float
    role: str
    trial_num: int
    samples: int
    position_mm: float = None       # measured (encoder) or, in manual mode, the target
    rectangle_width_mm: float = None
    direction: str = ""
    target_mm: float = None         # position the operator was asked to move to


def fill_value(blackness_pct):
    """Course surface_value: RGB fill 0..255, where 0 is black and 255 white."""
    return int(round(255 * (1 - blackness_pct / 100.0)))


def _fmt(value):
    if value is None:
        return ""
    if isinstance(value, float) and value.is_integer():
        return str(int(value))
    return str(value)


def batch_rows(step, batch):
    """Expand one batch [(timestamp_ms, [r0..r4]), ...] into long CSV rows."""
    rows = []
    for sample_num, (timestamp_ms, readings) in enumerate(batch, start=1):
        for index, reading in enumerate(readings):
            rows.append([
                step.test_name,
                fill_value(step.blackness_pct),
                step.trial_num,
                sample_num,
                timestamp_ms,
                index + 1,
                reading,
                _fmt(step.blackness_pct),
                step.role,
                _fmt(step.position_mm),
                _fmt(step.rectangle_width_mm),
                step.direction,
                _fmt(step.target_mm),
            ])
    return rows


# -------------------------------------------------------------- protocols ---

SWEEP_ORDERS = ("alternate", "ascending", "shuffled")


def sweep_steps(fit, holdout, placements, samples, seed, order="alternate"):
    """Every condition once per placement pass.

    order:
      alternate  ascending on odd passes, descending on even passes. Moving box
                 to box along the sheet keeps handling short, and the reversed
                 pass separates drift / order effects from the surface response.
      ascending  every pass 0 -> 100.
      shuffled   random order per pass (reproducible from seed).
    """
    if order not in SWEEP_ORDERS:
        raise ValueError("order must be one of {}".format(", ".join(SWEEP_ORDERS)))
    rng = random.Random(seed)
    steps = []
    for placement in range(1, placements + 1):
        conditions = sorted([(pct, "fit") for pct in fit] + [(pct, "holdout") for pct in holdout])
        if order == "shuffled":
            rng.shuffle(conditions)
        elif order == "alternate" and placement % 2 == 0:
            conditions.reverse()
        direction = {"shuffled": "shuffled order",
                     "ascending": "ascending",
                     "alternate": "descending" if placement % 2 == 0 else "ascending"}[order]
        for index, (pct, role) in enumerate(conditions):
            if index == 0:
                action = ("START OF PASS {}/{} ({}): lift the robot and place it on the "
                          "{:g}% box".format(placement, placements, direction, pct))
            else:
                action = "Pass {}/{}: move the robot to the {:g}% box".format(
                    placement, placements, pct)
            steps.append(Step(
                test_name="surfaceSweep",
                prompt="{} ({}), all five sensors inside the box".format(action, role),
                blackness_pct=pct, role=role, trial_num=placement, samples=samples))
    return steps


def noise_steps(points, placements, samples):
    """Long batches at fixed operating points; the last placement is held back."""
    steps = []
    for pct in points:
        for placement in range(1, placements + 1):
            role = "holdout" if placement == placements else "fit"
            steps.append(Step(
                test_name="noiseTest",
                prompt="{:g}% patch, placement {}/{} ({}): lift, re-place, keep still for "
                       "{:.0f} s".format(pct, placement, placements, role, samples * 0.01),
                blackness_pct=pct, role=role, trial_num=placement, samples=samples))
    return steps


def footprint_positions(start, stop, step):
    count = int(round((stop - start) / step))
    return [round(start + i * step, 6) for i in range(count + 1)]


def footprint_positions_for(width, margin, step, exact=False):
    """Symmetric targets covering the strip plus `margin` mm of white each side.

    By default the ends are rounded out to whole steps from the centre. With
    exact=True the scan starts and ends exactly `margin` beyond the edges
    (e.g. -6.5..+6.5 for a 3 mm strip and 5 mm margin), which is where the
    robot sits when it is zeroed against the strip edge."""
    half = width / 2.0 + margin
    if exact:
        return footprint_positions(-half, half, step)
    count = int(math.ceil(half / step - 1e-9))
    return footprint_positions(-count * step, count * step, step)


def footprint_steps(sensor, widths, positions, samples, reference_samples,
                    directions, repeats, reference_placements=3, encoder=False):
    """White/black reference placements first, then one traverse per strip,
    repeat and direction. Each reference placement is a new trial_num so the
    analysis can check that moving within the patch does not change it.

    positions is a list of targets, or a function width -> list of targets.
    With encoder=True the prompts ask the operator to slide towards each
    target while watching the live encoder read-out (run_footprint_encoder)."""
    steps = []
    for name, pct, surface in (("footprintWhiteReference", 0.0, "plain WHITE paper"),
                               ("footprintBlackReference", 100.0,
                                "a LARGE SOLID BLACK area (same printout)")):
        for placement in range(1, reference_placements + 1):
            where = "" if placement == 1 else ", at a DIFFERENT spot within that area"
            steps.append(Step(
                name,
                "Reference {}/{}: put sensor DN{} over {}{}".format(
                    placement, reference_placements, sensor, surface, where),
                pct, "reference", placement, reference_samples))
    trial = 0
    for width in widths:
        targets = positions(width) if callable(positions) else list(positions)
        for repeat in range(1, repeats + 1):
            for direction in directions:
                trial += 1
                ordered = targets if direction == "increasing" else list(reversed(targets))
                for index, position in enumerate(ordered):
                    if encoder:
                        prompt = ("{:g} mm strip, traverse {} ({}, repeat {}): slide {} until the "
                                  "position reads {:+g} mm, let go".format(
                                      width, trial, direction, repeat,
                                      "FORWARD" if direction == "increasing" else "BACKWARD",
                                      position))
                    else:
                        lead = ("NEW TRAVERSE (realign robot square to the strip). "
                                if index == 0 else "")
                        prompt = ("{}{:g} mm strip, traverse {} ({}, repeat {}): move DN{} to "
                                  "{:+g} mm from the strip centre".format(
                                      lead, width, trial, direction, repeat, sensor, position))
                    steps.append(Step(
                        test_name="footprintTest", prompt=prompt,
                        blackness_pct=0.0, role="fit", trial_num=trial, samples=samples,
                        position_mm=position, rectangle_width_mm=width, direction=direction,
                        target_mm=position))
    return steps


# ------------------------------------------------- encoder-guided footprint ---

def mm_per_count_from_params(params, default_radius_mm=16.9, default_counts=358.3):
    """Distance per encoder count from the robot's own geometry parameters."""
    try:
        radius = (float(params["left_wheel_radius_mm"])
                  + float(params["right_wheel_radius_mm"])) / 2
        counts = float(params["encoder_counts_per_rev"])
    except (KeyError, TypeError, ValueError):
        radius, counts = default_radius_mm, default_counts
    return 2 * math.pi * radius / counts


def encoder_position(left, right, zero, mm_per_count):
    """Signed mm travelled since `zero` (forward positive), averaging both wheels."""
    return ((left - zero[0]) + (right - zero[1])) / 2.0 * mm_per_count


def _status(session):
    data = session.request_status()
    return int(float(data[6])), int(float(data[7])), [float(v) for v in data[8:13]]


def live_wait(session, header, keys, sensor, mm_per_count, zero=None, target=None,
              calibration=None, out=sys.stdout, period=0.1, origin=0.0):
    """Show a live one-line read-out until the operator presses a key.

    The position shown is origin + distance travelled since `zero`.

    Returns (action, left, right, readings), action being "enter", "r" or "q".
    keys.pressed() must return a pending character or None without blocking.
    """
    out.write(header + "\n")
    while True:
        left, right, readings = _status(session)
        parts = []
        if zero is not None:
            position = origin + encoder_position(left, right, zero, mm_per_count)
            parts.append("position {:+7.1f} mm".format(position))
            if target is not None:
                parts.append("target {:+6.1f} (move {:+5.1f})".format(target, target - position))
        if calibration is not None:
            z = normalise_readings(readings, *calibration)[sensor - 1]
            parts.append("DN{} z {:.2f}".format(sensor, z))
        else:
            parts.append("DN{} raw {:.0f}".format(sensor, readings[sensor - 1]))
        out.write("\r    " + " | ".join(parts) + "   [Enter=collect r=redo q=quit]   ")
        out.flush()
        key = keys.pressed()
        action = {"\r": "enter", "\n": "enter", "r": "r", "R": "r",
                  "q": "q", "Q": "q", "\x03": "q"}.get(key)
        if action is not None:
            out.write("\n")
            return action, left, right, readings
        time.sleep(period)


def run_footprint_encoder(session, steps, writer, handle, keys, sensor, mm_per_count,
                          calibration=None, settle_s=0.5, max_move_mm=0.5,
                          out=sys.stdout, period=0.1, zero_mode="centre", edge_offset_mm=5.0):
    """Footprint traverses positioned by the wheel encoders.

    zero_mode "centre": at the start of each traverse the operator puts the
    sensor over the strip centre and presses Enter; that encoder reading
    becomes 0 mm.

    zero_mode "edge": the operator lines the front bumper up with the NEAR
    edge of the strip (the sensor is edge_offset_mm behind the bumper), so
    Enter sets the position to -(width/2 + edge_offset_mm). A traverse that
    directly follows one on the same strip (the return leg of --direction
    both) keeps the previous traverse's zero instead of re-zeroing.

    For every
    target the live read-out shows the current position; after Enter the batch
    is collected and the *measured* encoder position (mean of the readings
    just before and after sampling) is stored as position_mm, with the target
    kept in target_mm. A batch during which the robot moved more than
    max_move_mm is discarded and collected again.
    """
    pending = None
    written = 0
    index = 0
    zeros = {}            # trial -> (left, right, position at the zero in mm)
    widths = {}           # trial -> strip width, to spot the return leg

    def flush():
        nonlocal pending, written
        if pending is not None:
            writer.writerows(batch_rows(*pending))
            handle.flush()
            written += 1
            pending = None

    def redo():
        nonlocal pending, index
        if pending is None:
            out.write("    Nothing to redo.\n")
            return
        pending = None
        index -= 1
        out.write("    Previous batch discarded; go back to its position.\n")

    while index < len(steps):
        step = steps[index]
        traverse = step.test_name == "footprintTest"
        if traverse and step.trial_num not in zeros:
            width = step.rectangle_width_mm
            previous = step.trial_num - 1
            if (zero_mode == "edge" and previous in zeros and widths.get(previous) == width):
                zeros[step.trial_num] = zeros[previous]
                widths[step.trial_num] = width
                out.write("TRAVERSE {} ({:g} mm strip, {}): return leg, keeping the previous "
                          "zero - do not lift the robot.\n".format(
                              step.trial_num, width, step.direction))
                continue
            if zero_mode == "edge":
                start = -(width / 2.0 + edge_offset_mm)
                header = ("NEW TRAVERSE {} ({:g} mm strip, {}): square the robot to the strip "
                          "and line the FRONT BUMPER up with the NEAR edge of the strip "
                          "(DN{} is then {:g} mm before the edge, at {:+g} mm). Enter sets "
                          "that position.".format(step.trial_num, width, step.direction,
                                                  sensor, edge_offset_mm, start))
            else:
                start = 0.0
                header = ("NEW TRAVERSE {} ({:g} mm strip, {}): square the robot to the strip "
                          "and put DN{} over the strip CENTRE (pointer on the centre mark). "
                          "Enter sets 0 mm.".format(step.trial_num, width, step.direction,
                                                    sensor))
            action, left, right, _ = live_wait(
                session, header, keys, sensor, mm_per_count, calibration=calibration,
                out=out, period=period)
            if action == "q":
                break
            if action == "r":
                redo()
                continue
            zeros[step.trial_num] = (left, right, start)
            widths[step.trial_num] = width
            continue

        zero, origin = None, 0.0
        if traverse:
            left_zero, right_zero, origin = zeros[step.trial_num]
            zero = (left_zero, right_zero)
        action, _, _, _ = live_wait(
            session, "[{}/{}] {}".format(index + 1, len(steps), step.prompt), keys, sensor,
            mm_per_count, zero=zero, target=step.target_mm if traverse else None,
            calibration=calibration, out=out, period=period, origin=origin)
        if action == "q":
            break
        if action == "r":
            redo()
            continue

        flush()
        time.sleep(settle_s)
        try:
            left0, right0, _ = _status(session)
            batch = session.collect_batch(step.samples, step.blackness_pct)
            left1, right1, _ = _status(session)
        except (RuntimeError, TimeoutError, OSError) as error:
            out.write("    Collection failed: {} (try again)\n".format(error))
            continue

        if traverse:
            before = origin + encoder_position(left0, right0, zero, mm_per_count)
            after = origin + encoder_position(left1, right1, zero, mm_per_count)
            if abs(after - before) > max_move_mm:
                out.write("    Robot moved {:.1f} mm while sampling - discarded, hold still and "
                          "collect again.\n".format(after - before))
                continue
            measured = round((before + after) / 2, 2)
            step = dataclasses.replace(step, position_mm=measured)
            out.write("    measured {:+.2f} mm (target {:+g}): {}\n".format(
                measured, step.target_mm, describe_batch(batch, sensor)))
        else:
            out.write("    {} samples: {}\n".format(len(batch), describe_batch(batch, sensor)))
        pending = (step, batch)
        index += 1

    flush()
    return written


# ----------------------------------------------------- encoder calibration ---

ENCODER_COLUMNS = ["trial_num", "direction", "distance_mm", "time_start_ms", "time_end_ms",
                   "left_start", "left_end", "right_start", "right_end",
                   "left_counts", "right_counts"]
NOMINAL_COUNTS_PER_REV = 358.3
NOMINAL_WHEEL_RADIUS_MM = 16.0


def _read_encoders(session):
    data = session.request_status()
    return int(data[0]), int(float(data[6])), int(float(data[7]))


def encoder_calibration(session, distance, round_trips, rows, input_fn=input):
    """Guide the operator through rolling the robot a known ruler distance.

    Each round trip is a forward leg (0 -> distance) and a backward leg
    (distance -> 0). Rows are appended to `rows` as each leg completes, so a
    caller can save whatever was collected even after an interruption.
    """
    legs = []
    for trial in range(1, round_trips + 1):
        legs.append((trial, "forward", 0.0, distance))
        legs.append((trial, "backward", distance, 0.0))

    def wait(prompt):
        return input_fn(prompt + "\n    Enter=read encoders, r=redo previous leg, "
                        "q=quit > ").strip().lower()

    if wait("Line the pointer up with 0 mm on the ruler (robot square to the ruler, "
            "hands off)") == "q":
        return rows
    current = _read_encoders(session)
    index = 0
    while index < len(legs):
        trial, direction, start, end = legs[index]
        answer = wait("[{}/{}] Roll the robot {} in a straight line until the pointer is at "
                      "{:g} mm, then let go".format(index + 1, len(legs), direction.upper(), end))
        if answer == "q":
            break
        if answer == "r":
            if not rows:
                print("    Nothing to redo.")
                continue
            rows.pop()
            index -= 1
            redo_start = legs[index][2]
            if wait("Put the pointer back at {:g} mm".format(redo_start)) == "q":
                break
            current = _read_encoders(session)
            continue
        reading = _read_encoders(session)
        left = reading[1] - current[1]
        right = reading[2] - current[2]
        rows.append([trial, direction, end - start, current[0], reading[0],
                     current[1], reading[1], current[2], reading[2], left, right])
        moved = abs(end - start)
        print("    left {:+d}, right {:+d} counts  ->  {:.3f} / {:.3f} counts per mm".format(
            left, right, abs(left) / moved, abs(right) / moved))
        current = reading
        index += 1
    return rows


def summarise_encoder(rows):
    """Counts-per-mm summary lines for the legs collected by encoder_calibration."""
    nominal = NOMINAL_COUNTS_PER_REV / (2 * math.pi * NOMINAL_WHEEL_RADIUS_MM)
    lines = ["", "Encoder counts per mm (|counts| / ruler distance); nominal "
             "{:.3f} from 358.3 counts/rev and a 16.0 mm wheel radius:".format(nominal)]
    for wheel, column in (("left", 9), ("right", 10)):
        for label, wanted in (("forward", {"forward"}), ("backward", {"backward"}),
                              ("all", {"forward", "backward"})):
            values = [abs(r[column]) / abs(r[2]) for r in rows if r[1] in wanted and r[2]]
            if not values:
                continue
            mean = statistics.mean(values)
            sd = statistics.stdev(values) if len(values) > 1 else 0.0
            line = "  {:<5} {:<8} {:.3f} +/- {:.3f} counts/mm (n={})".format(
                wheel, label, mean, sd, len(values))
            if label == "all":
                radius = NOMINAL_COUNTS_PER_REV / (2 * math.pi * mean)
                line += ("  ->  {:.2f} counts per 10 mm, {:.3f} mm per count, effective "
                         "wheel radius {:.2f} mm".format(10 * mean, 1 / mean, radius))
            lines.append(line)
    signs = {(r[1], "L" if r[9] >= 0 else "-L", "R" if r[10] >= 0 else "-R") for r in rows}
    lines.append("  sign of counts per direction: {}".format(sorted(signs)))
    return lines


# ----------------------------------------------------------------- runner ---

def describe_batch(batch, highlight=None):
    parts = []
    for index in range(SENSOR_COUNT):
        values = [readings[index] for _, readings in batch]
        median = statistics.median(values)
        sd = statistics.stdev(values) if len(values) > 1 else 0.0
        mark = "*" if highlight == index + 1 else " "
        parts.append("{}DN{} {:6.0f} sd {:<4.0f}".format(mark, index + 1, median, sd))
    return " ".join(parts)


def run_steps(session, steps, writer, handle, settle_s=0.5, input_fn=input,
              highlight=None):
    """Prompt for and collect each step. Returns the number of batches written.

    The most recent batch is held back until the operator moves on, so 'r'
    can discard and redo it without leaving bad rows in the CSV.
    """
    pending = None
    written = 0
    index = 0

    def flush():
        nonlocal pending, written
        if pending is not None:
            writer.writerows(batch_rows(*pending))
            handle.flush()
            written += 1
            pending = None

    while index < len(steps):
        step = steps[index]
        answer = input_fn("[{}/{}] {}\n    Enter=collect, r=redo previous, q=quit > ".format(
            index + 1, len(steps), step.prompt)).strip().lower()
        if answer == "q":
            break
        if answer == "r":
            if pending is None:
                print("    Nothing to redo.")
                continue
            pending = None
            index -= 1
            print("    Previous batch discarded.")
            continue

        flush()
        time.sleep(settle_s)
        try:
            batch = session.collect_batch(step.samples, step.blackness_pct)
        except (RuntimeError, TimeoutError, OSError) as error:
            print("    Collection failed: {} (try again)".format(error))
            continue
        pending = (step, batch)
        print("    {} samples: {}".format(len(batch), describe_batch(batch, highlight)))
        index += 1

    flush()
    return written


def parse_list(text):
    return [float(item) for item in text.split(",") if item.strip()]


def main():
    parser = argparse.ArgumentParser(description="Guided reflectance-sensor experiments.")
    parser.add_argument("protocol", choices=["sweep", "noise", "footprint", "encoder"])
    parser.add_argument("--distance", type=float, default=100.0,
                        help="encoder: ruler distance rolled per leg, in mm")
    parser.add_argument("--host", default="192.168.4.1")
    parser.add_argument("--port", type=int, default=80)
    parser.add_argument("--config", type=Path, help="parameter JSON to load first")
    parser.add_argument("--out-dir", type=Path, default=Path("data/experiments"))
    parser.add_argument("--log-dir", type=Path, default=Path("logs"))
    parser.add_argument("--settle", type=float, default=0.5,
                        help="seconds to wait after Enter before sampling")
    parser.add_argument("--note", default="", help="free-text note stored in the metadata")
    parser.add_argument("--samples", type=int, help="samples per batch (protocol default)")
    parser.add_argument("--placements", type=int, default=3)
    parser.add_argument("--no-log", action="store_true",
                        help="do not record the full-state LOG stream to <name>_log.csv")
    # sweep
    parser.add_argument("--fit", default="0,20,40,60,80,100", help="fit blackness %% list")
    parser.add_argument("--holdout", default="5,10,15,25,30,50,70,75,85,90,95",
                        help="held-back blackness %% list")
    parser.add_argument("--order", choices=SWEEP_ORDERS, default="alternate",
                        help="sweep order: alternate (up, then down, ...), ascending, shuffled")
    parser.add_argument("--seed", type=int, help="shuffle seed (default: time based)")
    # noise
    parser.add_argument("--points", default="20,60", help="noise operating points (%%)")
    # footprint
    parser.add_argument("--sensor", type=int, default=3, choices=range(1, 6))
    parser.add_argument("--widths", default="3,6,10,15,19,25", help="strip widths in mm")
    parser.add_argument("--position", choices=["encoder", "manual"], default="encoder",
                        help="footprint: measure each position with the wheel encoders (live "
                             "read-out) or type positions from a ruler")
    parser.add_argument("--zero", choices=["centre", "edge"], default="centre",
                        help="footprint (encoder): set each traverse's zero with the sensor "
                             "over the strip centre, or with the front bumper on the strip's "
                             "near edge (see --edge-offset)")
    parser.add_argument("--edge-offset", type=float, default=5.0,
                        help="footprint --zero edge: mm from the front bumper back to the "
                             "sensor; also the default --margin in that mode")
    parser.add_argument("--margin", type=float, default=None,
                        help="footprint: mm of white scanned beyond each strip edge "
                             "(default 12, or --edge-offset with --zero edge; "
                             "used unless --from/--to are given)")
    parser.add_argument("--from", dest="start", type=float, default=None)
    parser.add_argument("--to", dest="stop", type=float, default=None)
    parser.add_argument("--step", type=float, default=1.0)
    parser.add_argument("--reference-samples", type=int, default=200)
    parser.add_argument("--reference-placements", type=int, default=3,
                        help="footprint: placements for each of the white and black references")
    parser.add_argument("--direction", choices=["increasing", "decreasing", "both"],
                        default="increasing")
    parser.add_argument("--repeats", type=int, default=1)
    args = parser.parse_args()

    seed = args.seed if args.seed is not None else int(time.time())
    highlight = None
    steps = []
    if args.protocol == "encoder":
        print("{} round trips of {:g} mm (forward, then back).".format(
            args.placements, args.distance))
    elif args.protocol == "sweep":
        steps = sweep_steps(parse_list(args.fit), parse_list(args.holdout),
                            args.placements, args.samples or 100, seed, args.order)
    elif args.protocol == "noise":
        steps = noise_steps(parse_list(args.points), args.placements, args.samples or 1000)
    else:
        directions = (["increasing", "decreasing"] if args.direction == "both"
                      else [args.direction])
        edge_zero = args.zero == "edge"
        if edge_zero and args.position != "encoder":
            parser.error("--zero edge needs --position encoder")
        if args.margin is None:
            args.margin = args.edge_offset if edge_zero else 12.0
        if args.start is not None and args.stop is not None:
            positions = footprint_positions(args.start, args.stop, args.step)
        else:
            positions = lambda width: footprint_positions_for(width, args.margin, args.step,
                                                              exact=edge_zero)
        steps = footprint_steps(
            args.sensor, parse_list(args.widths), positions,
            args.samples or 50, args.reference_samples, directions, args.repeats,
            args.reference_placements, encoder=args.position == "encoder")
        highlight = args.sensor

    if steps:
        total_s = sum(step.samples for step in steps) * 0.01
        print("{} batches, about {:.0f} s of sampling plus handling time.".format(
            len(steps), total_s))

    try:
        sock = connect_to_robot(args.host, args.port)
    except OSError as error:
        parser.error("could not connect to {}:{}: {}".format(args.host, args.port, error))

    session = RobotSession(sock, Path("telemetry.csv"), args.log_dir)
    session.quiet = True
    session.start()
    args.out_dir.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    csv_path = args.out_dir / "{}_{}.csv".format(args.protocol, stamp)
    meta_path = csv_path.with_suffix(".meta.json")
    log_path = None if args.no_log else args.out_dir / "{}_{}_log.csv".format(
        args.protocol, stamp)

    try:
        if args.config is not None:
            session.load_config(args.config)
        try:
            params = session.fetch_params()
        except (TimeoutError, OSError):
            params = {}
            print("Warning: could not read robot parameters for the metadata.", file=sys.stderr)

        meta = {
            "protocol": args.protocol,
            "created": datetime.now().isoformat(timespec="seconds"),
            "arguments": {k: (str(v) if isinstance(v, Path) else v)
                          for k, v in vars(args).items()},
            "seed": seed,
            "robot_params": params,
            "sensor_mapping": DN_MAPPING_NOTE,
            "sample_period_ms": params.get("update_interval_ms", 10),
            "log_csv": log_path.name if log_path else None,
            "log_note": ("full-state LOG stream for the whole session, including handling "
                         "between batches; LOG timestamp_ms and experiment sample_time "
                         "share the robot's millisecond clock"),
        }
        encoder_positions = args.protocol == "footprint" and args.position == "encoder"
        if encoder_positions:
            mm_per_count = mm_per_count_from_params(params)
            meta["mm_per_count"] = mm_per_count
            if args.zero == "edge":
                zero_note = (
                    "the reading taken with the front bumper on the strip's near edge, "
                    "taken as sensor position -(width/2 + {:g}) mm from the strip centre; "
                    "a return-leg traverse on the same strip keeps the previous zero"
                    .format(args.edge_offset))
            else:
                zero_note = ("the reading taken with the sensor over the strip centre at the "
                             "start of each traverse")
            meta["position_note"] = (
                "position_mm (mm from the strip centre) is measured by the wheel encoders "
                "relative to {} (mean of the encoder readings just before and after the "
                "batch); target_mm is the position the operator was asked for"
                .format(zero_note))
            print("Encoder positions: {:.4f} mm per count (wheel radius from robot params)."
                  .format(mm_per_count))
        meta_path.write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")

        if log_path is not None:
            session.open_log_file(log_path)
            session.send("LOG START\n")
            print("Recording full-state log to {}".format(log_path))

        if args.protocol == "encoder":
            rows = []
            try:
                encoder_calibration(session, args.distance, args.placements, rows)
            finally:
                with csv_path.open("w", newline="", encoding="utf-8") as handle:
                    writer = csv.writer(handle, lineterminator="\n")
                    writer.writerow(ENCODER_COLUMNS)
                    writer.writerows(rows)
                print("Saved {} legs to {}".format(len(rows), csv_path))
                if rows:
                    print("\n".join(summarise_encoder(rows)))
            return

        with csv_path.open("w", newline="", encoding="utf-8") as handle:
            writer = csv.writer(handle, lineterminator="\n")
            writer.writerow(CSV_COLUMNS)
            handle.flush()
            print("Writing {}".format(csv_path))
            if encoder_positions:
                with _KeyWatcher() as keys:
                    written = run_footprint_encoder(
                        session, steps, writer, handle, keys, args.sensor, mm_per_count,
                        calibration_from_params(params), settle_s=args.settle,
                        zero_mode=args.zero, edge_offset_mm=args.edge_offset)
            else:
                written = run_steps(session, steps, writer, handle, args.settle,
                                    highlight=highlight)
        print("Saved {}/{} batches to {}".format(written, len(steps), csv_path))
        if log_path is not None:
            print("Full-state log: {} rows in {}".format(session.log_rows, log_path))
        print("Analyse with: python tests\\reflectance_analysis.py {} {}".format(
            {"sweep": "gain", "noise": "noise", "footprint": "footprint"}[args.protocol],
            csv_path))
    except KeyboardInterrupt:
        print("\nInterrupted; completed batches are already saved in {}".format(csv_path))
    finally:
        if log_path is not None:
            try:
                session.send("LOG STOP\n")
                time.sleep(0.2)  # let in-flight LOG lines land before the file closes
            except OSError:
                pass
        session.close()


if __name__ == "__main__":
    main()
