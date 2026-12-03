import re
import socket
import tempfile
import threading
import unittest
from pathlib import Path

from experiments import (
    CSV_COLUMNS,
    Step,
    batch_rows,
    encoder_calibration,
    fill_value,
    footprint_positions,
    footprint_positions_for,
    footprint_steps,
    noise_steps,
    run_footprint_encoder,
    run_steps,
    summarise_encoder,
    sweep_steps,
)
from tcp_logger import RobotSession


class ProtocolTests(unittest.TestCase):
    def test_fill_value_matches_course_convention(self):
        self.assertEqual(fill_value(0), 255)
        self.assertEqual(fill_value(100), 0)
        self.assertEqual(fill_value(50), 128)

    def test_batch_rows_expand_to_long_format(self):
        step = Step("surfaceSweep", "", 40.0, "fit", 2, 2)
        rows = batch_rows(step, [(100, [1, 2, 3, 4, 5]), (110, [6, 7, 8, 9, 10])])
        self.assertEqual(len(rows), 10)
        self.assertEqual(len(rows[0]), len(CSV_COLUMNS))
        self.assertEqual(rows[0][:9], ["surfaceSweep", 153, 2, 1, 100, 1, 1, "40", "fit"])
        self.assertEqual(rows[-1][3:7], [2, 110, 5, 10])

    def test_sweep_alternate_order_goes_up_then_down(self):
        steps = sweep_steps([0, 50, 100], [25, 75], 3, 30, seed=1)
        by_pass = [[s.blackness_pct for s in steps if s.trial_num == p] for p in (1, 2, 3)]
        self.assertEqual(by_pass[0], [0, 25, 50, 75, 100])
        self.assertEqual(by_pass[1], [100, 75, 50, 25, 0])
        self.assertEqual(by_pass[2], [0, 25, 50, 75, 100])
        self.assertEqual([s.role for s in steps[:5]],
                         ["fit", "holdout", "fit", "holdout", "fit"])
        # Only the first box of each pass asks for a lift-and-place.
        self.assertIn("START OF PASS 2/3 (descending)", steps[5].prompt)
        self.assertIn("move the robot", steps[6].prompt)

    def test_sweep_ascending_order(self):
        steps = sweep_steps([0, 100], [50], 2, 30, seed=1, order="ascending")
        self.assertEqual([s.blackness_pct for s in steps], [0, 50, 100, 0, 50, 100])

    def test_sweep_rejects_unknown_order(self):
        with self.assertRaises(ValueError):
            sweep_steps([0], [], 1, 30, seed=1, order="sideways")

    def test_sweep_shuffled_order_is_reproducible(self):
        a = sweep_steps([0, 50, 100], [25], 3, 30, seed=7, order="shuffled")
        b = sweep_steps([0, 50, 100], [25], 3, 30, seed=7, order="shuffled")
        self.assertEqual([s.blackness_pct for s in a], [s.blackness_pct for s in b])
        self.assertEqual(len(a), 12)
        for placement in (1, 2, 3):
            conditions = sorted(s.blackness_pct for s in a if s.trial_num == placement)
            self.assertEqual(conditions, [0, 25, 50, 100])
        self.assertEqual({s.role for s in a if s.blackness_pct == 25}, {"holdout"})

    def test_noise_last_placement_is_held_back(self):
        steps = noise_steps([20, 60], 3, 1000)
        self.assertEqual([s.role for s in steps], ["fit", "fit", "holdout"] * 2)

    def test_footprint_ranges_scale_with_strip_width(self):
        narrow = footprint_positions_for(3, 12, 1)
        wide = footprint_positions_for(25, 12, 1)
        self.assertEqual((narrow[0], narrow[-1], len(narrow)), (-14, 14, 29))
        self.assertEqual((wide[0], wide[-1], len(wide)), (-25, 25, 51))
        steps = footprint_steps(3, [3, 25], lambda w: footprint_positions_for(w, 12, 1),
                                50, 200, ["increasing", "decreasing"], 1, encoder=True)
        backward = [s for s in steps if s.trial_num == 2 and s.test_name == "footprintTest"]
        self.assertEqual(backward[0].target_mm, 14)
        self.assertIn("slide BACKWARD until the position reads +14 mm", backward[0].prompt)
        self.assertEqual(len([s for s in steps if s.rectangle_width_mm == 25]), 2 * 51)

    def test_footprint_steps(self):
        positions = footprint_positions(-2, 2, 1)
        self.assertEqual(positions, [-2, -1, 0, 1, 2])
        steps = footprint_steps(3, [10, 3], positions, 50, 200, ["increasing", "decreasing"], 1)
        refs = [s for s in steps if s.role == "reference"]
        self.assertEqual([(s.test_name[9:14], s.trial_num) for s in refs],
                         [("White", 1), ("White", 2), ("White", 3),
                          ("Black", 1), ("Black", 2), ("Black", 3)])
        self.assertIn("DIFFERENT spot", refs[1].prompt)
        traverse = [s for s in steps if s.test_name == "footprintTest" and s.trial_num == 2]
        self.assertEqual([s.position_mm for s in traverse], [2, 1, 0, -1, -2])
        self.assertEqual(len(steps), 6 + 2 * 2 * 5)


class ScriptedKeys:
    """Stands in for _KeyWatcher: each poll returns the next scripted key, or
    runs a scripted action (e.g. moving the fake robot) and returns None."""

    def __init__(self, script):
        self.script = list(script)

    def pressed(self):
        if not self.script:
            return "q"
        item = self.script.pop(0)
        if callable(item):
            item()
            return None
        return item


class FakeRobot:
    """Answers SET and TRIAL like the firmware, over a real socket pair."""

    def __init__(self):
        self.encoders = (0, 0)
        self.server, self.client = socket.socketpair()
        self.thread = threading.Thread(target=self._serve, daemon=True)
        self.thread.start()

    def _serve(self):
        buffer = b""
        while True:
            try:
                data = self.server.recv(1024)
            except OSError:
                return
            if not data:
                return
            buffer += data
            while b"\n" in buffer:
                line, buffer = buffer.split(b"\n", 1)
                self._handle(line.decode())

    def _send(self, text):
        self.server.sendall((text + "\n").encode())

    def _handle(self, line):
        if line.startswith("SET,"):
            _, name, value = line.split(",")
            self.count = int(float(value))
            self._send("ACK,SET,{},{}".format(name, value))
        elif line.startswith("TRIAL,"):
            _, trial, pct = line.split(",")
            self._send("TRIAL_STARTED,{},{},{}".format(trial, pct, self.count))
            for i in range(self.count):
                self._send("TRIAL_SAMPLE,{},{},{},{},{},{},{},{}".format(
                    1000 + 10 * i, trial, pct, 100 + i, 200, 300, 400, 500))
            self._send("TRIAL_DONE,{},{}".format(trial, self.count))
        elif line == "STATUS":
            drift = getattr(self, "drift", 0)
            self.encoders = (self.encoders[0] + drift, self.encoders[1] + drift)
            left, right = self.encoders
            self._send("DATA,{},0.00,0.00,0.00000,0,0,{},{},900,770,550,630,920,0".format(
                getattr(self, "clock", 0), left, right))
        elif line == "STOP":
            self._send("ACK,STOP")


class CollectBatchTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        tmp = Path(self.tmp.name)
        self.robot = FakeRobot()
        self.session = RobotSession(self.robot.client, tmp / "trial.csv", tmp / "logs")
        self.session.quiet = True
        self.session.start()

    def tearDown(self):
        self.session.close()
        self.robot.server.close()
        self.tmp.cleanup()

    def test_collect_batch_returns_samples_without_touching_trial_csv(self):
        batch = self.session.collect_batch(5, 40)
        self.assertEqual(len(batch), 5)
        self.assertEqual(batch[0], (1000, [100, 200, 300, 400, 500]))
        self.assertEqual(batch[-1][1][0], 104)
        self.assertEqual(self.session.params["trial_sample_count"], 5)
        self.session.trial_file.flush()
        self.assertEqual(self.session.telemetry_csv_path.read_text(), "")

    def _operator(self, answers, counts_per_mm=(3.56, 3.60)):
        """Fake operator: moves the fake robot to the mm named in each prompt."""
        answers = iter(answers)

        def respond(prompt):
            match = re.search(r"(?:pointer is at|pointer back at|up with) (\d+) mm", prompt)
            if match:
                mm = float(match.group(1))
                self.robot.encoders = (round(mm * counts_per_mm[0]),
                                       round(-mm * counts_per_mm[1]))
            return next(answers)
        return respond

    def test_encoder_calibration_measures_counts_per_mm(self):
        rows = encoder_calibration(self.session, 100.0, 2, [],
                                   input_fn=self._operator([""] * 5))
        self.assertEqual([r[1] for r in rows], ["forward", "backward"] * 2)
        self.assertEqual([r[9] for r in rows], [356, -356, 356, -356])
        self.assertEqual([r[10] for r in rows], [-360, 360, -360, 360])
        summary = "\n".join(summarise_encoder(rows))
        self.assertIn("left  all      3.560 +/- 0.000 counts/mm (n=4)", summary)
        self.assertIn("35.60 counts per 10 mm", summary)
        self.assertIn("effective wheel radius 16.02 mm", summary)

    def test_encoder_redo_discards_previous_leg(self):
        # start, forward, redo -> back at 0, forward again, backward, then quit
        rows = encoder_calibration(self.session, 100.0, 1, [],
                                   input_fn=self._operator(["", "", "r", "", "", ""]))
        self.assertEqual([r[1] for r in rows], ["forward", "backward"])
        self.assertEqual(rows[0][9], 356)

    def test_footprint_encoder_records_measured_positions(self):
        import csv
        import io
        mm_per_count = 0.25   # 4 counts per mm keeps the arithmetic exact
        robot = self.robot

        def move(mm, drift=0):
            def action():
                robot.drift = drift
                robot.encoders = (round(mm / mm_per_count), round(mm / mm_per_count))
            return action

        steps = footprint_steps(3, [4], [-1, 0, 1], 5, 5, ["increasing"], 1,
                                reference_placements=1, encoder=True)
        keys = ScriptedKeys(["\r", "\r",                    # white, black references
                             move(0), "\r",                 # zero at strip centre
                             move(-1), "\r",                # target -1
                             move(0.5), "\r",               # target 0, operator stops at +0.5
                             move(1, drift=8), "\r",        # robot creeps: discarded
                             move(1), "\r"])                # held still: kept
        handle, out = io.StringIO(), io.StringIO()
        writer = csv.writer(handle, lineterminator="\n")
        written = run_footprint_encoder(self.session, steps, writer, handle, keys, 3,
                                        mm_per_count, settle_s=0, out=out, period=0)
        self.assertEqual(written, 5)
        self.assertIn("moved 2.0 mm while sampling", out.getvalue())
        rows = [r for r in csv.reader(io.StringIO(handle.getvalue())) if r[0] == "footprintTest"]
        position = CSV_COLUMNS.index("position_mm")
        target = CSV_COLUMNS.index("target_mm")
        self.assertEqual(sorted({(r[target], r[position]) for r in rows}),
                         [("-1", "-1"), ("0", "0.5"), ("1", "1")])

    def test_footprint_edge_zero_and_return_leg(self):
        import csv
        import io
        mm_per_count = 0.25
        robot = self.robot

        def at(mm_travelled):
            def action():
                robot.drift = 0
                n = round(mm_travelled / mm_per_count)
                robot.encoders = (n, n)
            return action

        # 4 mm strip, 5 mm bumper offset: scan -7..+7 in 7 mm steps.
        positions = footprint_positions_for(4, 5, 7, exact=True)
        self.assertEqual(positions, [-7, 0, 7])
        steps = footprint_steps(3, [4], positions, 5, 5, ["increasing", "decreasing"], 1,
                                reference_placements=1, encoder=True)
        keys = ScriptedKeys(["\r", "\r",                 # references
                             at(0), "\r",                # bumper on near edge -> -7 mm
                             at(0), "\r",                # target -7 (no move)
                             at(7), "\r",                # target 0
                             at(14), "\r",               # target +7
                             at(14), "\r",               # return leg: no re-zero prompt
                             at(7), "\r",
                             at(0), "\r"])
        handle, out = io.StringIO(), io.StringIO()
        writer = csv.writer(handle, lineterminator="\n")
        written = run_footprint_encoder(self.session, steps, writer, handle, keys, 3,
                                        mm_per_count, settle_s=0, out=out, period=0,
                                        zero_mode="edge", edge_offset_mm=5)
        self.assertEqual(written, 8)
        self.assertIn("FRONT BUMPER", out.getvalue())
        self.assertIn("return leg, keeping the previous zero", out.getvalue())
        rows = [r for r in csv.reader(io.StringIO(handle.getvalue())) if r[0] == "footprintTest"]
        position = CSV_COLUMNS.index("position_mm")
        trial = CSV_COLUMNS.index("trial_num")
        def visited(t):
            return list(dict.fromkeys(r[position] for r in rows if r[trial] == t))
        self.assertEqual(visited("1"), ["-7", "0", "7"])
        self.assertEqual(visited("2"), ["7", "0", "-7"])

    def test_run_steps_with_redo_writes_only_kept_batches(self):
        import csv
        import io
        steps = [Step("t", "a", 0.0, "fit", 1, 3), Step("t", "b", 100.0, "fit", 1, 3)]
        answers = iter(["", "r", "", "", ""])   # collect a, redo a, collect a, collect b
        handle = io.StringIO()
        writer = csv.writer(handle, lineterminator="\n")
        written = run_steps(self.session, steps, writer, handle, settle_s=0,
                            input_fn=lambda prompt: next(answers))
        self.assertEqual(written, 2)
        self.assertEqual(len(handle.getvalue().splitlines()), 2 * 3 * 5)


if __name__ == "__main__":
    unittest.main()
