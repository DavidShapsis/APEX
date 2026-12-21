"""Tests for hold_still.py.   python test_hold_still.py"""
import unittest

from hold_still import HoldStill, is_hold


def drive(h, t0, t1, direction, stride, walking, standing=True, pending=False, dt=0.1):
    """Feed the governor from t0 to t1; returns the first action and its time."""
    t = t0
    while t < t1:
        a = h.update(t, direction, stride, walking, standing, pending)
        if a:
            return a, t
        t += dt
    return None, None


class TestIsHold(unittest.TestCase):
    def test_cases(self):
        self.assertTrue(is_hold(0, 0.0))
        self.assertTrue(is_hold(4.0, 0.0))
        self.assertFalse(is_hold(0, 1.0))
        self.assertFalse(is_hold(30, 0.0))           # a spin in place is motion
        self.assertFalse(is_hold(0, 0.3))            # slowed, not stopped


class TestSettle(unittest.TestCase):
    def test_settles_after_the_hold_time(self):
        h = HoldStill(hold_after_s=3.0)
        a, t = drive(h, 0.0, 10.0, 0, 0.0, walking=True)
        self.assertEqual(a, "settle")
        self.assertAlmostEqual(t, 3.0, delta=0.15)

    def test_short_pause_keeps_marching(self):
        h = HoldStill(hold_after_s=3.0)
        self.assertIsNone(drive(h, 0.0, 2.5, 0, 0.0, walking=True)[0])
        self.assertIsNone(drive(h, 2.5, 3.0, 0, 1.0, walking=True)[0])      # motion again
        self.assertIsNone(drive(h, 3.0, 5.0, 0, 0.0, walking=True)[0])      # timer restarted
        self.assertEqual(drive(h, 5.0, 8.0, 0, 0.0, walking=True)[0], "settle")

    def test_not_while_go_ramp_or_when_not_walking(self):
        h = HoldStill()
        self.assertIsNone(drive(h, 0, 10, 0, 0.0, walking=True, pending=True)[0])
        self.assertIsNone(drive(h, 0, 10, 0, 0.0, walking=False)[0])

    def test_refused_settle_retries_later(self):
        h = HoldStill(hold_after_s=1.0, retry_s=2.0)
        a, t = drive(h, 0, 5, 0, 0.0, True)
        self.assertEqual(a, "settle")
        h.settled(False, t)
        a2, t2 = drive(h, t, 10, 0, 0.0, True)
        self.assertEqual(a2, "settle")
        self.assertGreaterEqual(t2 - t, 2.0 - 1e-9)


class TestResume(unittest.TestCase):
    def held(self):
        h = HoldStill(hold_after_s=1.0, resume_after_s=0.4)
        a, t = drive(h, 0, 5, 0, 0.0, True)
        h.settled(True, t)
        return h, t

    def test_resumes_when_motion_is_asked_for(self):
        h, t = self.held()
        self.assertIsNone(drive(h, t, t + 3, 0, 0.0, False)[0])             # stays put
        a, t2 = drive(h, t + 3, t + 6, 0, 1.0, False)
        self.assertEqual(a, "resume")
        self.assertAlmostEqual(t2 - (t + 3), 0.4, delta=0.15)
        h.resumed(True, t2)
        self.assertFalse(h.held)

    def test_a_blip_of_motion_does_not_resume(self):
        h, t = self.held()
        self.assertIsNone(drive(h, t, t + 0.2, 0, 1.0, False)[0])
        self.assertIsNone(drive(h, t + 0.2, t + 3, 0, 0.0, False)[0])

    def test_forgets_when_someone_else_takes_over(self):
        for kw in (dict(standing=False), dict(pending=True)):
            h, t = self.held()
            self.assertIsNone(h.update(t + 1, 0, 1.0, False, kw.get("standing", True),
                                       kw.get("pending", False)))
            self.assertFalse(h.held, kw)
        h, t = self.held()                       # the user pressed Go: walking again
        self.assertIsNone(h.update(t + 1, 0, 0.0, True, True, False))
        self.assertFalse(h.held)

    def test_refused_resume_retries(self):
        h, t = self.held()
        a, t2 = drive(h, t, t + 5, 0, 1.0, False)
        self.assertEqual(a, "resume")
        h.resumed(False, t2)
        self.assertTrue(h.held)
        a2, t3 = drive(h, t2, t2 + 10, 0, 1.0, False)
        self.assertEqual(a2, "resume")
        self.assertGreaterEqual(t3 - t2, 2.0 - 1e-9)


if __name__ == "__main__":
    unittest.main()
