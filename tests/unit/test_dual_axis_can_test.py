"""双轴 CAN 离线包络与中止规则测试；全程不打开真实 CAN 适配器。"""

import math
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools/bench"))
from dual_axis_can_test import targets, validate_centers, validate_feedback


class DualAxisSafetyTests(unittest.TestCase):
    def test_center_requires_full_excursion_margin(self):
        validate_centers({"roll": 0.0, "pitch": 4.411})
        for centers in (
            {"roll": 81.0, "pitch": 0.0},
            {"roll": 0.0, "pitch": -8.0},
            {"roll": 0.0, "pitch": math.nan},
            {"roll": 0.0},
        ):
            with self.assertRaises(ValueError):
                validate_centers(centers)

    def test_all_paths_fit_known_small_envelope(self):
        for case, duration in [
            ("hold", 3),
            ("small", 24),
            ("same", 48),
            ("opposite", 24),
            ("sine01", 23),
            ("sine02", 13),
        ]:
            for i in range(duration * 20):
                _, v = targets(case, i / 20)
                self.assertLessEqual(max(abs(x) for x in v.values()), 5.0)
                self.assertAlmostEqual(v["roll"], -v["pitch"] if case == "opposite" else v["pitch"])
            self.assertIsNone(targets(case, duration))

    def test_sine_reference_speed_below_test_limit(self):
        for case in ("sine01", "sine02"):
            prev = 0.0
            for i in range(1, 200):
                value = targets(case, i * 0.05)[1]["roll"]
                self.assertLess(abs(value - prev) / 0.05, 15.0)
                prev = value

    def test_stop_on_fault_mode_nan_current_speed_position_or_reference(self):
        good = dict(position=0.0, speed=0.0, iq=0.0, mode=3.0, fault=0.0, accepted=0.0)
        validate_feedback("pitch", good, 0.0, 3)
        for key, value in [
            ("mode", 2.0),
            ("fault", 1.0),
            ("iq", 4.0),
            ("iq", -4.0),
            ("speed", math.radians(46)),
            ("position", math.radians(-16)),
            ("position", math.nan),
            ("accepted", 1 / 360),
        ]:
            with self.subTest(key=key, value=value):
                with self.assertRaises(RuntimeError):
                    validate_feedback("pitch", dict(good, **{key: value}), 0.0, 3)

    def test_negative_time_rejected(self):
        for value in (-1.0, math.nan, math.inf):
            with self.assertRaises(ValueError):
                targets("same", value)


if __name__ == "__main__":
    unittest.main()
