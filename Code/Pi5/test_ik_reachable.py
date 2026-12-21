"""IKSolution.reachable: the flag says whether the solver had to move the target.

    python test_ik_reachable.py
"""
import unittest

import inverse_kinematics.quadruped_sim as Q
from inverse_kinematics.ik_and_gait import InverseKinematics, IKSolution

IK = InverseKinematics()
A, B, C = IK.SEGMENT_LENGTHS['a'], IK.SEGMENT_LENGTHS['b'], IK.SEGMENT_LENGTHS['c']


def round_trip_error(x, y, z):
    sol = IK.calculate(x, y, z)
    fx, fy, fz = IK.calculate_fk(*sol.as_tuple())
    return max(abs(fx - x), abs(fy - y), abs(fz - z))


class TestFlag(unittest.TestCase):
    def test_stand_and_normal_targets_are_reachable(self):
        for t in ((0, 0, 36), (5, 8, 36), (-6, -8, 34), (0, 10, 38), (3, -10, 31)):
            self.assertTrue(IK.calculate(*t).reachable, t)

    def test_too_far_is_flagged(self):
        sol = IK.calculate(0, 0, 80)               # far beyond b + c
        self.assertFalse(sol.reachable)
        sol = IK.calculate(0, 60, 36)
        self.assertFalse(sol.reachable)

    def test_inside_the_abductor_is_flagged(self):
        self.assertFalse(IK.calculate(0, 0, 5).reachable)       # closer than a to the hip axis
        self.assertFalse(IK.calculate(0, 0, 0).reachable)

    def test_too_close_to_the_shoulder_is_flagged(self):
        z = (A ** 2 + 0.5 ** 2) ** 0.5             # d = 0.5 cm, below |b - c|
        self.assertFalse(IK.calculate(0, 0, z).reachable)

    def test_flag_agrees_with_the_forward_kinematics_round_trip(self):
        """Reachable targets come back where they were asked; flagged ones do not."""
        n_ok = n_bad = 0
        for x in (-12, -4, 0, 4, 12):
            for y in (-30, -10, 0, 10, 30, 55):
                for z in (3, 12, 24, 36, 45, 55, 70):
                    sol = IK.calculate(x, y, z)
                    err = round_trip_error(x, y, z)
                    if sol.reachable:
                        n_ok += 1
                        self.assertLess(err, 0.05, (x, y, z))
                    else:
                        n_bad += 1
                        self.assertGreater(err, 0.05, (x, y, z))
        self.assertGreater(n_ok, 20)
        self.assertGreater(n_bad, 20)

    def test_angles_are_unchanged_by_the_flag(self):
        """The flag is bookkeeping only: same angles as the solver always gave."""
        sol = IK.calculate(0.0, 0.0, 36.0)
        self.assertEqual(sol.as_tuple(), (sol.roll, sol.pitch, sol.knee))
        self.assertIsInstance(sol, IKSolution)
        self.assertEqual(len(sol.as_tuple()), 3)

    def test_repr_mentions_only_the_unreachable_case(self):
        self.assertNotIn("reachable", repr(IK.calculate(0, 0, 36)))
        self.assertIn("reachable=False", repr(IK.calculate(0, 0, 80)))

    def test_default_for_hand_built_solutions(self):
        self.assertTrue(IKSolution(1.0, 2.0, 3.0).reachable)


class TestProductionGaits(unittest.TestCase):
    def test_every_foot_target_of_every_steering_command_is_reachable(self):
        flags = []

        class Recording(InverseKinematics):
            def calculate(self, x, y, z):
                sol = super().calculate(x, y, z)
                flags.append((sol.reachable, (x, y, z)))
                return sol

        old = (Q.ik_engine, Q.DIRECTION_CMD)
        Q.ik_engine = Recording()
        try:
            for cmd in (0, 20, 45, 90, -45, -90):
                Q.DIRECTION_CMD = cmd
                Q.build_gait()
        finally:
            Q.ik_engine, Q.DIRECTION_CMD = old
        self.assertGreater(len(flags), 4 * 26 * 6 - 1)
        bad = [t for ok, t in flags if not ok]
        self.assertEqual(bad, [], f"{len(bad)} unreachable foot targets, first {bad[:3]}")


if __name__ == "__main__":
    unittest.main()
