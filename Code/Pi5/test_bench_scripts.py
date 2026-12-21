"""Tests for the bench scripts that need no hardware to test:
bench_imu_signs.py (the decision logic and the whole walk-through on a scripted
IMU) and bench_turn_check.py (the expected-motion sheet).   python test_bench_scripts.py
"""
import math
import unittest

import bench_imu_signs as B
import bench_turn_check as T
from inverse_kinematics.ik_and_gait import (
    InverseKinematics, LEG_FL, LEG_FR, LEG_RR, LEG_RL, LEG_ORDER, HIP_POSITIONS)


class TestJudge(unittest.TestCase):
    def test_correct_roll_and_pitch(self):
        self.assertEqual(B.judge((0, 0), (18, 1), "roll")[0], "OK")
        self.assertEqual(B.judge((0, 0), (1, 22), "pitch")[0], "OK")

    def test_inverted_axes_say_flip(self):
        v, text = B.judge((0, 0), (-18, 0), "roll")
        self.assertEqual(v, "FLIP")
        self.assertIn("FLIP THIS SIGN", text)
        self.assertEqual(B.judge((0, 0), (0, -20), "pitch")[0], "FLIP")

    def test_axes_swapped_when_the_wrong_one_moves(self):
        self.assertEqual(B.judge((0, 0), (1, 20), "roll")[0], "SWAPPED")
        self.assertEqual(B.judge((0, 0), (20, 1), "pitch")[0], "SWAPPED")

    def test_small_tilt_and_mixed_tilt(self):
        self.assertEqual(B.judge((0, 0), (3, 1), "roll")[0], "SMALL")
        self.assertEqual(B.judge((0, 0), (15, 12), "roll")[0], "MIXED")

    def test_baseline_offset_and_wraparound(self):
        self.assertEqual(B.judge((5, -3), (23, -2), "roll")[0], "OK")        # board not level at rest
        self.assertEqual(B.judge((178, 0), (-164, 0), "roll")[0], "OK")      # crosses +-180: +18 deg


class ScriptedIMU:
    """IMU whose reading is a function of the virtual clock."""
    def __init__(self, clock, mount, plan):
        self.clock, self.mount, self.plan = clock, mount, plan

    def _true(self):
        t = self.clock.t
        cur = (0.0, 0.0)
        for ts, v in self.plan:
            if t >= ts:
                cur = v
        return cur

    def update(self):
        pass

    def get_roll(self):
        return self.mount[0] * self._true()[0]

    def get_pitch(self):
        return self.mount[1] * self._true()[1]


class VClock:
    def __init__(self):
        self.t = 0.0

    def now(self):
        return self.t

    def sleep(self, s):
        self.t += s


def run_script(mount, plan):
    c = VClock()
    imu = ScriptedIMU(c, mount, plan)
    lines = []
    res = B.run(imu, ask=lambda p: "", say=lines.append, sleep=c.sleep, clock=c.now)
    return res, "\n".join(lines)


PLAN = [(0.0, (0, 0)), (10.0, (20, 0.5)), (16.0, (0, 0)), (22.0, (0.5, 22)), (30.0, (0, 0))]


class TestWalkthrough(unittest.TestCase):
    def test_correct_mounting_passes(self):
        res, text = run_script((1, 1), PLAN)
        self.assertEqual(res, {"roll": "OK", "pitch": "OK"})
        self.assertIn("both signs OK", text)

    def test_inverted_pitch_found(self):
        res, text = run_script((1, -1), PLAN)
        self.assertEqual(res, {"roll": "OK", "pitch": "FLIP"})
        self.assertIn("FLIP THIS SIGN", text)

    def test_both_inverted(self):
        res, _ = run_script((-1, -1), PLAN)
        self.assertEqual(res, {"roll": "FLIP", "pitch": "FLIP"})

    def test_never_tilted_is_not_a_pass(self):
        res, text = run_script((1, 1), [(0.0, (0, 0))])
        self.assertEqual(res, {"roll": "SMALL", "pitch": "SMALL"})
        self.assertIn("not finished", text)


class TestTurnSheet(unittest.TestCase):
    def test_stand_pose_forward_kinematics_round_trip(self):
        ik = InverseKinematics()
        x, y, z = ik.calculate_fk(*T.stand_pose(ik))
        self.assertAlmostEqual(x, 0.0, delta=0.05)
        self.assertAlmostEqual(y, 0.0, delta=0.05)
        self.assertAlmostEqual(z, T.STAND_HEIGHT, delta=0.05)

    def test_left_and_right_roll_jogs_mirror(self):
        for left, right in ((LEG_FL, LEG_FR), (LEG_RL, LEG_RR)):
            l = T.jog_expectation(left, "roll")
            r = T.jog_expectation(right, "roll")
            self.assertAlmostEqual(l[0], -r[0], places=6)
            self.assertAlmostEqual(l[2], r[2], places=6)
            self.assertGreater(r[0], 3.0)                      # right foot goes outboard (right)

    def test_front_and_rear_pitch_jogs_oppose(self):
        f = T.jog_expectation(LEG_FL, "pitch")
        r = T.jog_expectation(LEG_RL, "pitch")
        self.assertAlmostEqual(f[1], -r[1], places=6)
        self.assertGreater(abs(f[1]), 3.0)

    def test_knee_jog_extends_every_leg(self):
        for leg in LEG_ORDER:
            self.assertGreater(T.jog_expectation(leg, "knee")[2], 1.0)

    def test_clockwise_spin_slides_planted_feet_along_the_tangent(self):
        for leg in LEG_ORDER:
            (dx, dy), (tx, ty) = T.spin_expectation(leg, clockwise=True)
            n = math.hypot(dx, dy)
            self.assertGreater(n, 3.0, LEG_ORDER)
            cos = (dx * tx + dy * ty) / n
            self.assertGreater(cos, 0.97, f"leg {leg}: slide is not along the turn's tangent")

    def test_counter_clockwise_is_the_opposite(self):
        for leg in LEG_ORDER:
            cw, _ = T.spin_expectation(leg, clockwise=True)
            ccw, _ = T.spin_expectation(leg, clockwise=False)
            self.assertAlmostEqual(cw[0], -ccw[0], delta=0.2)
            self.assertAlmostEqual(cw[1], -ccw[1], delta=0.2)

    def test_sheet_lists_every_leg_and_joint(self):
        text = T.sheet()
        for name in ("FRONT-LEFT", "FRONT-RIGHT", "REAR-RIGHT", "REAR-LEFT"):
            self.assertIn(name, text)
        self.assertEqual(text.count("JOG roll"), 4)
        self.assertEqual(text.count("clockwise spin"), 4)


if __name__ == "__main__":
    unittest.main()
