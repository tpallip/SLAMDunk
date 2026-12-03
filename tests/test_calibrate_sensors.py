import json
import unittest
from pathlib import Path

from calibrate_sensors import compute_limits, experiment_to_trial_rows, read_rows

REPO_ROOT = Path(__file__).resolve().parent.parent
REFERENCE_SWEEP = REPO_ROOT / "data" / "experiments" / "sweep_20261130_115331.csv"
HEADER = ["timestamp", "trial_no", "percentage",
          "reading0", "reading1", "reading2", "reading3", "reading4"]


class ComputeLimitsTests(unittest.TestCase):
    def test_central_value_of_white_and_black_samples(self):
        rows = [
            HEADER,
            ["1", "1", "0", "100", "200", "300", "400", "500"],
            ["2", "1", "0", "110", "210", "310", "410", "510"],
            ["3", "1", "50", "9999", "9999", "9999", "9999", "9999"],  # ignored
            HEADER,                                                     # repeated header
            ["4", "2", "100", "1000", "2000", "3000", "4000", "5000"],
            ["5", "2", "100.0", "1100", "2100", "3100", "4100", "5100"],
            ["bad", "2", "100", "1", "1", "1", "1", "1"],               # malformed
            ["6", "2", "100", "1", "1"],                                # short
        ]
        limits = compute_limits(rows)
        self.assertEqual(limits["white_dn1"], 105.0)
        self.assertEqual(limits["white_dn5"], 505.0)
        self.assertEqual(limits["black_dn1"], 1050.0)
        self.assertEqual(limits["black_dn5"], 5050.0)

    def test_missing_surface_is_an_error(self):
        with self.assertRaises(ValueError):
            compute_limits([["1", "1", "0", "1", "2", "3", "4", "5"]])

    def test_median_ignores_dropout_samples(self):
        rows = [["%d" % i, "1", "0", "900", "700", "500", "600", "900"] for i in range(9)]
        rows.append(["9", "1", "0", "200", "200", "200", "200", "200"])  # simultaneous dropout
        rows += [["%d" % i, "1", "100", "2300", "2800", "2100", "2500", "2600"]
                 for i in range(10, 13)]
        self.assertEqual(compute_limits(rows)["white_dn1"], 900.0)

    def test_reads_experiment_csv_format(self):
        dict_rows = []
        for pct, base in (("0", 900), ("100", 2300)):
            for sample in (1, 2, 3):
                for sensor in range(1, 6):
                    dict_rows.append({"test_name": "surfaceSweep", "trial_num": "1",
                                      "sample_num": str(sample), "sample_time": str(sample * 10),
                                      "blackness_pct": pct, "sensor_num": str(sensor),
                                      "sensor_reading": str(base + sensor + sample)})
        limits = compute_limits(experiment_to_trial_rows(dict_rows))
        self.assertEqual(limits["white_dn1"], 903.0)   # median of 902, 903, 904
        self.assertEqual(limits["black_dn5"], 2307.0)

    def test_shipped_calibration_matches_reference_sweep(self):
        limits = compute_limits(read_rows(REFERENCE_SWEEP))
        config = json.loads((REPO_ROOT / "config" / "robot_params.json").read_text(encoding="utf-8"))
        for key, value in limits.items():
            with self.subTest(key=key):
                self.assertAlmostEqual(config[key], value, delta=0.1)


if __name__ == "__main__":
    unittest.main()
