"""Regression checks for motor separation, irregular time, gaps and in-place updates."""
import csv
import fcntl
import importlib.util
from pathlib import Path
import tempfile
import unittest

import numpy as np

spec = importlib.util.spec_from_file_location("feedback_acceleration", Path(__file__).parents[1] / "tools/feedback_acceleration.py")
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class AccelerationTest(unittest.TestCase):
    def test_irregular_samples_gaps_duplicates_and_motor_separation(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "feedback.csv"
            rows = []
            # The second segment has a velocity discontinuity. Fits must not cross it.
            for segment, origin in enumerate([1000000, 2000000]):
                for sample in range(140):
                    timestamp = origin + sample * 1000 + (sample % 3) * 30
                    t = (timestamp - origin) * 1e-6
                    for index, acceleration in [(15, 0.4), (18, -0.7)]:
                        row = {"monotonic_us": str(timestamp), "index": str(index), "trajectory_id": "1",
                               "velocity_rad_s": str(segment * 2 + acceleration * t), "torque_nm": "0.5",
                               "position_rad": str(0.5 * acceleration * t*t), "valid": "1"}
                        rows.append(row)
                        if sample % 10 == 0:
                            rows.append(dict(row))
            with path.open("w", newline="") as output:
                writer = csv.DictWriter(output, fieldnames=list(rows[0]))
                writer.writeheader(); writer.writerows(rows)
            result = module.process(path)
            self.assertEqual(result["rows"], len(rows))
            with path.open() as input_file:
                actual = list(csv.DictReader(input_file))
            for old, new in zip(rows, actual):
                for key in old:
                    self.assertEqual(old[key], new[key])
                expected = 0.4 if old["index"] == "15" else -0.7
                self.assertAlmostEqual(float(new["acceleration_rad_s2"]), expected, places=7)
            before = path.read_bytes()
            module.process(path)
            self.assertEqual(before, path.read_bytes())
            self.assertEqual(next(iter(actual[0])), "monotonic_us")

    def test_position_second_derivative(self):
        times = np.arange(120) * 1000 + 1000000
        t = (times - times[0]) * 1e-6
        q = 0.2 + 0.4*t + 0.5*1.3*t*t
        acceleration = module.differentiate(times, q, 101, 3, 20, 2)
        np.testing.assert_allclose(acceleration, 1.3, atol=1e-9)

    def test_active_recording_and_invalid_csv_are_preserved(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "feedback.csv"
            path.write_text("monotonic_us,velocity_rad_s,torque_nm\n1000,0,0\n")
            before = path.read_bytes()
            with path.open() as recording:
                fcntl.flock(recording, fcntl.LOCK_EX | fcntl.LOCK_NB)
                with self.assertRaisesRegex(ValueError, "still being recorded"):
                    module.process(path)
            with self.assertRaisesRegex(ValueError, "enough valid samples"):
                module.process(path)
            self.assertEqual(before, path.read_bytes())
            self.assertEqual(list(path.parent.glob("*.tmp")), [])

    def test_short_segments_empty_and_trajectory_boundaries(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "feedback.csv"
            with path.open("w", newline="") as output:
                writer = csv.writer(output)
                writer.writerow(["monotonic_us", "index", "trajectory_id", "velocity_rad_s", "valid"])
                for sample in range(80):
                    # Adjacent trajectories have different slope and velocity offset.
                    trajectory = 1 if sample < 40 else 2
                    slope = 0.3 if trajectory == 1 else -0.9
                    writer.writerow([1000000+sample*1000, 18, trajectory, trajectory+slope*sample*0.001, 1])
                writer.writerow([2000000, 18, 3, 0, 1])
                writer.writerow([2001000, 18, 3, 0, 0])
            result = module.process(path)
            with path.open() as source:
                rows = list(csv.DictReader(source))
            for row in rows[:80]:
                expected = 0.3 if row["trajectory_id"] == "1" else -0.9
                self.assertAlmostEqual(float(row["acceleration_rad_s2"]), expected, places=7)
            self.assertEqual(result["empty"], 2)


if __name__ == "__main__":
    unittest.main()
