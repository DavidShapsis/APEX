"""Tests for compass_cal.py on synthetic compass data (no hardware).

    python test_compass_cal.py

A simulated board is turned in a magnetic field with a known hard-iron offset
and soft-iron squash, then the calibration has to take the heading error back
to a few degrees. The same data checks the refusals (too little data, not
turned, no tilt) and the --auto-mount axis finder for every way a board can
stand on its edge. Numpy is needed for the fitting tests, as on the Pi.
"""
import itertools
import json
import math
import os
import random
import tempfile
import unittest

import compass_cal as C

try:
    import numpy as np
except ImportError:                       # pragma: no cover
    np = None

H = 2000.0          # horizontal field, counts
DOWN = 3500.0       # vertical field, counts (northern NJ dips steeply)


def body_field(yaw_deg, pitch_deg=0.0, roll_deg=0.0):
    """Earth's field in the robot frame (x forward, y right, z down) when the
    robot faces yaw_deg clockwise from magnetic north, optionally tilted."""
    yaw = math.radians(yaw_deg)
    n = (H, 0.0, DOWN)                                   # north, east, down
    # world -> body: rotate by yaw about down, then pitch, then roll
    x1 = n[0] * math.cos(yaw) + 0.0 * math.sin(yaw)
    y1 = -n[0] * math.sin(yaw)
    z1 = n[2]
    p = math.radians(pitch_deg)
    x2 = x1 * math.cos(p) - z1 * math.sin(p)
    z2 = x1 * math.sin(p) + z1 * math.cos(p)
    r = math.radians(roll_deg)
    y3 = y1 * math.cos(r) + z2 * math.sin(r)
    z3 = -y1 * math.sin(r) + z2 * math.cos(r)
    return (x2, y3, z3)


def chip_reading(body, axes, offset=(0, 0, 0), squash=(1, 1, 1), noise=0.0, rng=None):
    """What the chip reports for a body-frame vector. `axes` is the same mapping
    compass_cal uses: body[row] = sign * raw[index]."""
    ax = C.parse_axes(axes)
    raw = [0.0] * 3
    for row, (idx, sign) in enumerate(ax):
        raw[idx] = sign * body[row]
    out = []
    for i in range(3):
        v = raw[i] * squash[i] + offset[i]
        if rng and noise:
            v += rng.gauss(0, noise)
        out.append(v)
    return tuple(out)


def spin(axes, n=500, tilt=0.0, **kw):
    rng = random.Random(3)
    out = []
    for k in range(n):
        yaw = 360.0 * k / n
        p = tilt * math.sin(math.radians(yaw * 2.0))
        r = tilt * math.cos(math.radians(yaw * 3.0))
        out.append(chip_reading(body_field(yaw, p, r), axes, rng=rng, **kw))
    return out


def heading_error(cal, axes, trials=72, **kw):
    """Worst heading error in degrees of cal over a flat full turn."""
    sgn = -1.0 if cal.frame == "frd" else 1.0
    worst = 0.0
    for k in range(trials):
        yaw = 360.0 * k / trials
        x, y, _ = cal.apply(*chip_reading(body_field(yaw), axes, **kw))
        h = math.degrees(math.atan2(sgn * y, x)) % 360.0
        # The old atan2(y, x) formula treats the sensor's y as pointing LEFT, so
        # on a body-frame (y right) simulation it reads minus the true heading.
        # Whether the real chip does that is what --live checks; here only the
        # fit is under test, and the ripple of that sign is the same either way.
        want = yaw if cal.frame == "frd" else -yaw
        worst = max(worst, abs((h - want + 180.0) % 360.0 - 180.0))
    return worst


class TestAxes(unittest.TestCase):
    def test_identity_and_rotation(self):
        self.assertEqual(C.parse_axes("x,y,z"), ((0, 1), (1, 1), (2, 1)))
        self.assertEqual(C.parse_axes("y,-x,z"), ((1, 1), (0, -1), (2, 1)))

    def test_mirror_refused(self):
        with self.assertRaises(ValueError):
            C.parse_axes("x,y,-z")
        with self.assertRaises(ValueError):
            C.parse_axes("y,x,z")

    def test_bad_input_refused(self):
        for bad in ("x,y", "x,x,z", "a,y,z", "x,y,z,x"):
            with self.assertRaises(ValueError, msg=bad):
                C.parse_axes(bad)

    def test_exactly_24_rotations(self):
        ok = 0
        for perm in itertools.permutations("xyz"):
            for signs in itertools.product(("", "-"), repeat=3):
                try:
                    C.parse_axes([s + p for s, p in zip(signs, perm)])
                    ok += 1
                except ValueError:
                    pass
        self.assertEqual(ok, 24)


class TestCalibrationObject(unittest.TestCase):
    def test_identity_does_nothing(self):
        self.assertEqual(C.Calibration().apply(1, 2, 3), (1.0, 2.0, 3.0))

    def test_offset_then_matrix(self):
        cal = C.Calibration(offset=(10, 20, 30), matrix=((2, 0, 0), (0, 1, 0), (0, 0, 1)))
        self.assertEqual(cal.apply(15, 25, 35), (10.0, 5.0, 5.0))

    def test_dict_and_file_round_trip(self):
        cal = C.Calibration(offset=(1, 2, 3), axes=["-z", "x", "-y"], frame="frd")
        back = C.Calibration.from_dict(json.loads(json.dumps(cal.to_dict())))
        self.assertEqual(back.axes, cal.axes)
        self.assertEqual(back.frame, "frd")
        self.assertEqual(back.apply(5, 6, 7), cal.apply(5, 6, 7))
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "cal.json")
            cal.save(p)
            self.assertEqual(C.load_calibration(p).offset, cal.offset)

    def test_missing_and_damaged_files_give_none(self):
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "cal.json")
            self.assertIsNone(C.load_calibration(p))
            with open(p, "w") as f:
                f.write("{not json")
            self.assertIsNone(C.load_calibration(p))
            with open(p, "w") as f:
                json.dump({"offset": [0, 0, 0], "matrix": [[0, 0, 0]] * 3}, f)
            self.assertIsNone(C.load_calibration(p))        # singular matrix

    def test_insane_values_refused(self):
        with self.assertRaises(ValueError):
            C.Calibration(offset=(float("nan"), 0, 0))
        with self.assertRaises(ValueError):
            C.Calibration(offset=(99999, 0, 0))
        with self.assertRaises(ValueError):
            C.Calibration(matrix=((5, 0, 0), (0, 1, 0), (0, 0, 1)))
        with self.assertRaises(ValueError):
            C.Calibration(frame="nope")


@unittest.skipIf(np is None, "numpy not installed")
class TestFit2d(unittest.TestCase):
    OFF = (450.0, -320.0, 0.0)
    SQ = (1.0, 0.72, 1.0)

    def test_hard_and_soft_iron_removed(self):
        data = spin("x,y,z", offset=self.OFF, squash=self.SQ, noise=8.0)
        before = heading_error(C.Calibration(), "x,y,z", offset=self.OFF, squash=self.SQ)
        cal, rep = C.calibrate(data)
        after = heading_error(cal, "x,y,z", offset=self.OFF, squash=self.SQ)
        self.assertGreater(before, 20.0)
        self.assertLess(after, 3.0)
        self.assertLess(rep["ripple_after"], 0.03)
        self.assertAlmostEqual(cal.offset[0], self.OFF[0], delta=25)
        self.assertAlmostEqual(cal.offset[1], self.OFF[1], delta=25)
        self.assertEqual(cal.offset[2], 0.0)

    def test_clean_sensor_stays_clean(self):
        cal, _ = C.calibrate(spin("x,y,z", noise=5.0))
        self.assertLess(heading_error(cal, "x,y,z"), 1.5)

    def test_rotated_mounting(self):
        axes = "y,-x,z"
        data = spin(axes, offset=self.OFF, squash=self.SQ, noise=8.0)
        cal, _ = C.calibrate(data, axes=axes)
        self.assertLess(heading_error(cal, axes, offset=self.OFF, squash=self.SQ), 3.0)

    def test_too_few_samples(self):
        with self.assertRaises(ValueError):
            C.calibrate(spin("x,y,z", n=100))

    def test_robot_not_turned(self):
        still = [chip_reading(body_field(10.0), "x,y,z")] * 400
        with self.assertRaises(ValueError):
            C.calibrate(still)

    def test_half_circle_refused(self):
        half = spin("x,y,z", n=1000)[:500]
        with self.assertRaises(ValueError):
            C.calibrate(half)


@unittest.skipIf(np is None, "numpy not installed")
class TestFit3d(unittest.TestCase):
    def test_z_offset_found_when_tilted(self):
        off = (200.0, -150.0, 600.0)
        data = spin("x,y,z", n=900, tilt=35.0, offset=off, noise=6.0)
        cal, rep = C.calibrate(data, mode="3d")
        self.assertAlmostEqual(cal.offset[2], off[2], delta=60)
        self.assertLess(rep["ripple_after"], 0.05)

    def test_flat_turn_refused_in_3d(self):
        with self.assertRaises(ValueError):
            C.calibrate(spin("x,y,z", tilt=0.0), mode="3d")


@unittest.skipIf(np is None, "numpy not installed")
class TestTurnDirection(unittest.TestCase):
    def test_clockwise_positive_counter_negative(self):
        data = spin("x,y,z")
        cal = C.Calibration(frame="frd")
        self.assertAlmostEqual(C.turn_direction(data, cal), 360.0, delta=10)
        self.assertAlmostEqual(C.turn_direction(data[::-1], cal), -360.0, delta=10)

    def test_wrong_axes_do_not_give_a_turn(self):
        data = spin("x,y,z")
        cal = C.Calibration(axes="y,z,x", frame="frd")       # vertical axis in the plane
        self.assertLess(abs(C.turn_direction(data, cal)), 100.0)


def _all_edge_mountings():
    """Every rotation mapping with the chip's z axis NOT the vertical one."""
    out = []
    for perm in itertools.permutations("xyz"):
        for signs in itertools.product(("", "-"), repeat=3):
            axes = [s + p for s, p in zip(signs, perm)]
            try:
                C.parse_axes(axes)
            except ValueError:
                continue
            if axes[2].lstrip("-") != "z":                   # down is not the chip z axis
                out.append(axes)
    return out


@unittest.skipIf(np is None, "numpy not installed")
class TestFindMount(unittest.TestCase):
    OFF = (300.0, -200.0, 150.0)
    SQ = (1.0, 0.9, 1.0)

    def _run(self, axes, spin_data=None):
        rng = random.Random(11)
        north = [chip_reading(body_field(0.0), axes, offset=self.OFF, squash=self.SQ,
                              noise=6.0, rng=rng) for _ in range(60)]
        data = spin_data or spin(axes, offset=self.OFF, squash=self.SQ, noise=6.0)
        return C.find_mount(data, north)

    def test_sixteen_edge_mountings(self):
        mountings = _all_edge_mountings()
        self.assertEqual(len(mountings), 16)
        for axes in mountings:
            with self.subTest(axes=axes):
                found, rep = self._run(axes)
                self.assertEqual(found, axes)
                cal, _ = C.calibrate(spin(axes, offset=self.OFF, squash=self.SQ, noise=6.0),
                                     axes=found, frame="frd")
                self.assertLess(heading_error(cal, axes, offset=self.OFF, squash=self.SQ), 3.0)

    def test_flat_board_refused(self):
        with self.assertRaises(ValueError) as cm:
            self._run("x,y,z")
        self.assertIn("flat", str(cm.exception))

    def test_nose_not_at_north_refused(self):
        axes = "-z,x,-y"
        rng = random.Random(2)
        north = [chip_reading(body_field(40.0), axes, offset=self.OFF, squash=self.SQ,
                              noise=6.0, rng=rng) for _ in range(60)]
        data = spin(axes, offset=self.OFF, squash=self.SQ, noise=6.0)
        with self.assertRaises(ValueError):
            C.find_mount(data, north)

    def test_too_few_samples_refused(self):
        axes = "-z,x,-y"
        with self.assertRaises(ValueError):
            C.find_mount(spin(axes, n=100), [chip_reading(body_field(0), axes)] * 30)


if __name__ == "__main__":
    unittest.main()
