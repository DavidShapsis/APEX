"""Tests for the IMU driver wrapper, compass tilt compensation and the web server's
input checks. No hardware: the chip libraries are replaced by stand-ins.

    python test_sensors.py
"""
import math
import sys
import time
import types
import unittest
from unittest.mock import MagicMock

for _m in ('busio', 'adafruit_bno08x', 'adafruit_bno08x.i2c', 'adafruit_blinka',
           'adafruit_blinka.microcontroller',
           'adafruit_blinka.microcontroller.generic_linux',
           'adafruit_blinka.microcontroller.generic_linux.i2c', 'smbus2', 'serial'):
    sys.modules.setdefault(_m, MagicMock())

import compass_cal                                      # noqa: E402
import imu                                              # noqa: E402
import navigation                                       # noqa: E402
from test_compass_cal import body_field                 # noqa: E402


class FakeBNO:
    """Like the Adafruit driver: a new report is a new tuple, and with no report
    the last one is handed back again."""

    def __init__(self):
        self.q = self.quat(0.0)
        self.restarts = 0
        self.accel_ok = True

    @staticmethod
    def quat(pitch_deg):
        h = math.radians(pitch_deg) / 2
        return (0.0, math.sin(h), 0.0, math.cos(h))

    @property
    def quaternion(self):
        return self.q

    @property
    def linear_acceleration(self):
        if not self.accel_ok:
            raise RuntimeError("report not enabled")
        return (0.0, 0.0, 0.0)

    def enable_feature(self, _):
        self.restarts += 1


class ImuTests(unittest.TestCase):
    def setUp(self):
        self.t = 100.0
        self.real_time = imu.time
        imu.time = types.SimpleNamespace(monotonic=lambda: self.t)
        self.imu = imu.IMU(None, None, bus_id=0)
        self.bno = self.imu.bno = FakeBNO()

    def tearDown(self):
        imu.time = self.real_time
        imu.PITCH_SIGN = 1.0

    def run_for(self, seconds, reports):
        out = []
        for k in range(round(seconds / 0.02)):
            self.t += 0.02
            if reports and k % 3 == 0:
                self.bno.q = self.bno.quat(5.0)
            out.append(self.imu.update())
        return out

    def test_still_robot_is_not_a_silent_chip(self):
        out = self.run_for(2.0, reports=True)       # same numbers every time
        self.assertNotIn(None, out)
        self.assertAlmostEqual(out[-1]["pitch"], 5.0, places=3)

    def test_silent_chip_fails_and_is_asked_again(self):
        self.run_for(1.0, reports=True)
        n = self.bno.restarts
        out = self.run_for(4.0, reports=False)
        self.assertIsNone(out[-1])
        self.assertEqual(sum(o is not None for o in out) * 0.02 <= imu.SILENT_S + 0.05, True)
        self.assertGreater(self.bno.restarts, n)
        self.assertIsNotNone(self.run_for(0.1, reports=True)[-1], "recovers")

    def test_no_acceleration_reports_is_fine(self):
        self.bno.accel_ok = False
        self.assertIsNotNone(self.run_for(0.1, reports=True)[-1])

    def test_pitch_sign_setting(self):
        imu.PITCH_SIGN = -1.0
        self.assertAlmostEqual(self.run_for(0.5, reports=True)[-1]["pitch"], -5.0, places=3)


class CompassTiltTests(unittest.TestCase):
    def heading(self, frame, yaw, pitch, roll):
        x, y, z = body_field(yaw, pitch, roll)      # x forward, y right, z down
        if frame == "legacy":                       # x forward, y left, z up
            y, z = -y, -z
        r = navigation.CompassReader.__new__(navigation.CompassReader)
        r.declination_deg = 0.0
        r.cal = types.SimpleNamespace(frame=frame, apply=lambda *v: v)
        r._read_xyz = lambda: (x, y, z)
        return r.get_heading(roll_deg=roll, pitch_deg=pitch)

    def test_tilting_does_not_move_the_heading(self):
        """With nose up = + pitch and right side down = + roll, in both frames."""
        for frame in ("legacy", "frd"):
            for yaw in (0, 40, 135, 250):
                for pitch, roll in ((0, 0), (10, 0), (-10, 0), (0, 10), (0, -10), (8, -6)):
                    h = self.heading(frame, yaw, pitch, roll)
                    err = (h - yaw + 180) % 360 - 180
                    self.assertLess(abs(err), 0.01, (frame, yaw, pitch, roll, h))


class CompassCalSaveTests(unittest.TestCase):
    def test_bad_turn_does_not_replace_a_good_file(self):
        import os
        import tempfile
        path = os.path.join(tempfile.mkdtemp(), "cal.json")
        # Turned counter-clockwise, as seen in the plain calibration's frame.
        turn = []
        for k in range(400):
            a = math.radians(-k)
            turn.append((300 * math.cos(a), 300 * math.sin(a), 100.0))
        saved = compass_cal._make_reader, compass_cal._collect
        import builtins
        real_input = builtins.input
        compass_cal._make_reader = lambda: None
        compass_cal._collect = lambda reader, secs: turn
        builtins.input = lambda *_: ""
        try:
            self.assertEqual(compass_cal.main(["--path", path]), 1)
            self.assertFalse(os.path.exists(path))
            self.assertEqual(compass_cal.main(["--path", path, "--force"]), 0)
            self.assertTrue(os.path.exists(path))
        finally:
            compass_cal._make_reader, compass_cal._collect = saved
            builtins.input = real_input


class ServerInputTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        try:
            import rclpy
            import stream_server
        except ImportError as e:
            raise unittest.SkipTest(f"needs ROS 2, Flask and OpenCV: {e}")
        if not rclpy.ok():
            rclpy.init()
        cls.node = stream_server.RobodogStreamer()
        cls.web = cls.node.app.test_client()

    def test_bad_direction_is_refused(self):
        for bad in ("abc", "99999999999", "-181", "1.5", ""):
            self.assertEqual(self.web.post("/set_direction", data={"angle": bad}).status_code, 400, bad)
        self.assertEqual(self.web.post("/set_direction", data={"angle": "-90"}).status_code, 200)

    def test_bad_waypoints_are_refused(self):
        for bad in ([1], "x", {"waypoints": "x"}, {"waypoints": None}, {},
                    {"waypoints": [[1]]}, {"waypoints": [{"lat": 1}]}, {"waypoints": [[91, 0]]}):
            self.assertEqual(self.web.post("/set_waypoints", json=bad).status_code, 400, bad)
        self.assertEqual(self.web.post("/set_waypoints", json={"waypoints": []}).status_code, 200)


if __name__ == "__main__":
    unittest.main()
