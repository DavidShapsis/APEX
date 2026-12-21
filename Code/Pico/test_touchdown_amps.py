"""Tests for touchdown_amps_from_log.py. Run: python test_touchdown_amps.py"""
import os
import random
import tempfile
import unittest

import touchdown_amps_from_log as T


def make_log(peaks_by_burst, base=0.4, noise=0.05, seed=1, idle=3):
    """Text like the Pico prints: idle lines (swing=0) between swings of 4 lines
    whose joint currents rise to the given per-joint peak in the middle."""
    rng = random.Random(seed)
    lines = ["MicroPython v1.24 on Pico", ">>> %Run -c $EDITOR_CONTENT"]
    for peaks in peaks_by_burst:
        for _ in range(idle):
            lines.append("I swing=0 roll=0.10 pitch=0.20 knee=0.30")
        for k in range(4):
            f = (0.5, 1.0, 1.0, 0.6)[k]
            v = {j: base + f * (peaks[j] - base) + rng.gauss(0, noise) for j in T.JOINTS}
            lines.append("I swing=1 roll=%.2f pitch=%.2f knee=%.2f" % (v["roll"], v["pitch"], v["knee"]))
    lines.append("garbage line")
    return "\n".join(lines)


AIR = {"roll": 0.9, "pitch": 1.4, "knee": 2.2}
PRESSED = {"roll": 1.0, "pitch": 3.6, "knee": 5.4}


class TestParse(unittest.TestCase):
    def test_ignores_everything_but_log_lines(self):
        rows = T.parse(make_log([AIR] * 2))
        self.assertEqual(len(T.swing_samples(rows)), 8)
        self.assertEqual(len(rows), 8 + 6)

    def test_bursts_group_consecutive_swing_lines(self):
        rows = T.parse(make_log([AIR] * 5))
        b = T.bursts(rows)
        self.assertEqual(len(b), 5)
        self.assertAlmostEqual(b[0]["knee"], 2.2, delta=0.3)


class TestPropose(unittest.TestCase):
    def test_separable_joints_get_a_threshold_between_the_two(self):
        air = T.parse(make_log([AIR] * 8, seed=1))
        pressed = T.parse(make_log([PRESSED] * 8, seed=2))
        th, rep = T.propose(air, pressed)
        self.assertGreater(th["knee"], 2.4)
        self.assertLess(th["knee"], 5.0)
        self.assertGreater(th["pitch"], 1.5)
        self.assertLess(th["pitch"], 3.4)

    def test_joint_that_does_not_change_stays_off(self):
        air = T.parse(make_log([AIR] * 8, seed=1))
        pressed = T.parse(make_log([PRESSED] * 8, seed=2))
        th, rep = T.propose(air, pressed)
        self.assertIsNone(th["roll"])           # 0.9 A free vs 1.0 A pressed
        self.assertIn("did not raise", rep["roll"]["reason"])

    def test_threshold_near_stall_is_refused(self):
        big = {"roll": 8.5, "pitch": 8.8, "knee": 9.0}
        air = T.parse(make_log([{"roll": 5.5, "pitch": 5.5, "knee": 5.5}] * 8))
        pressed = T.parse(make_log([big] * 8, seed=3))
        th, rep = T.propose(air, pressed)
        self.assertIsNone(th["knee"])
        self.assertIn("stall", rep["knee"]["reason"])

    def test_too_little_data_is_an_error_not_a_guess(self):
        few = T.parse(make_log([AIR]))
        good = T.parse(make_log([PRESSED] * 8))
        with self.assertRaises(ValueError):
            T.propose(few, good)
        with self.assertRaises(ValueError):
            T.propose(T.parse(make_log([AIR] * 8)), T.parse(make_log([PRESSED] * 2)))
        with self.assertRaises(ValueError):
            T.propose(T.parse("nothing useful here"), good)

    def test_one_stray_spike_in_the_air_does_not_set_the_threshold(self):
        text = make_log([AIR] * 60, seed=4) + "\nI swing=1 roll=0.90 pitch=1.40 knee=9.00"
        pressed = T.parse(make_log([PRESSED] * 8, seed=2))
        th, rep = T.propose(T.parse(text), pressed)
        self.assertLess(rep["knee"]["air_p99"], 3.0)      # the single 9 A sample is ignored
        self.assertIsNotNone(th["knee"])


class TestFormat(unittest.TestCase):
    def test_line_is_valid_python(self):
        line = T.format_line({"roll": None, "pitch": 2.5, "knee": 3.75})
        ns = {}
        exec(line, ns)
        self.assertEqual(ns["TOUCHDOWN_AMPS"], {"roll": None, "pitch": 2.5, "knee": 3.75})

    def test_command_line(self):
        with tempfile.TemporaryDirectory() as d:
            a, p = os.path.join(d, "air.txt"), os.path.join(d, "pressed.txt")
            open(a, "w").write(make_log([AIR] * 8, seed=1))
            open(p, "w").write(make_log([PRESSED] * 8, seed=2))
            self.assertEqual(T.main([a, p]), 0)
            self.assertEqual(T.main([a, os.path.join(d, "missing.txt")]), 1)


if __name__ == "__main__":
    unittest.main()
