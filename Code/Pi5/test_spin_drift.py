"""Does a spin in place really drift? Measured on the kinematic simulator.

    python test_spin_drift.py

ENGINEERING_NOTES used to say a spin in place "drifts 3 to 8 cm over a 53 degree
spin" because only three feet are planted. Measured here, it does not drift:

  * every planted foot stays on the same ground point for its whole stance
    (slip about 0.01 cm), so the body motion the simulator reports is rigid;
  * the body's position averaged over each gait cycle stays put while the body
    turns through 160+ degrees (about 0.03 cm over four cycles);
  * the 3 to 8 cm figure is the body's SWAY (the lean toward the supporting
    tripod, up to about 4.9 cm), seen at a fixed point of the cycle: the sway
    turns with the body, so the body wanders +-4.9 cm around a fixed centre
    every step. Straight walking has the same sway.

What this does not cover: foot slip on real ground, compliance, and the
one-off lean of about 4.9 cm when the walk starts from the unswayed stand pose.
Only the real robot can show those.
"""
import math
import unittest

import inverse_kinematics.quadruped_sim as Q


def simulate(cmd, cycles=14):
    old = (Q.DIRECTION_CMD, Q.CYCLES_TO_SIM)
    Q.DIRECTION_CMD, Q.CYCLES_TO_SIM = cmd, cycles
    try:
        return Q.simulate()
    finally:
        Q.DIRECTION_CMD, Q.CYCLES_TO_SIM = old


def cycle_mean(frames, n, c):
    fs = frames[c * n:(c + 1) * n]
    return (sum(f['body'][0] for f in fs) / n, sum(f['body'][1] for f in fs) / n)


class TestSpinInPlace(unittest.TestCase):
    def check(self, cmd):
        frames, n = simulate(cmd)
        turned = abs(math.degrees(frames[-1]['yaw']))
        self.assertGreater(turned, 150.0)
        # 1. rigid: no planted foot slides on the ground
        worst = 0.0
        for leg in Q.LEG_ORDER:
            run = []
            for f in frames:
                L = f['legs'][leg]
                if not L['swing']:
                    run.append(L['foot_w'][:2])
                else:
                    if len(run) > 5:
                        xs, ys = [p[0] for p in run], [p[1] for p in run]
                        worst = max(worst, math.hypot(max(xs) - min(xs), max(ys) - min(ys)))
                    run = []
        self.assertLess(worst, 0.2, f"planted foot slipped {worst:.2f} cm")
        # 2. the cycle-averaged body position does not travel
        first = cycle_mean(frames, n, 1)
        for c in range(2, len(frames) // n):
            m = cycle_mean(frames, n, c)
            self.assertLess(math.hypot(m[0] - first[0], m[1] - first[1]), 0.3,
                            f"cycle {c}: body centre moved")

    def test_spin_right(self):
        self.check(90)

    def test_spin_left(self):
        self.check(-90)

    def test_sway_is_what_looks_like_drift(self):
        """Sampled at one fixed point of every cycle, the body appears to wander
        several cm: that is the sway rotating with the body, not travel."""
        frames, n = simulate(90, cycles=8)
        boundary = [frames[c * n]['body'] for c in range(8)]
        wander = max(math.hypot(*b) for b in boundary)
        self.assertGreater(wander, 3.0)
        self.assertLess(wander, 10.0)


if __name__ == '__main__':
    unittest.main()
