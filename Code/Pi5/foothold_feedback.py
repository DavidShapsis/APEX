"""
foothold_feedback.py
--------------------
Where the ground actually was, measured by the feet. Standalone: it does not
import tof_terrain and nothing in it depends on the camera.

The Picos (touchdown_learn.py) report each touchdown event with the joint
angles measured at that moment and the commanded angles to compare them with:

    TD,<leg>,<kind>,<feature>,<roll>,<pitch>,<knee>,<ref roll>,<ref pitch>,<ref knee>
    TDCAL,<leg>,<steps learned>,<loaded knee A>

    kind  E  early contact mid-swing (ground higher than expected)
          P  plant: first tick on the ground ended normally; the measured
             angles show how far short of the commanded pose the foot stopped
          M  miss: the knee never took its usual load (ground lower)

Forward kinematics on both angle sets gives the foot height below the hip
(+ down, the IK's z). The difference is the measurement:

    dz = z_expected - z_measured      (cm, + = ground HIGHER than the gait expected)

Every leg starts at dz = 0, i.e. the ground exactly at the ride height
(STAND_HEIGHT, 36 cm below the hips), and moves from there as plants arrive:

    ground_dz_cm(leg)      robust recent ground offset under that leg
                           (median of the last few plants, outliers rejected)
    plant_height_cm(leg)   where that foot should meet the ground next time,
                           as an IK z: ride height - ground_dz
    bias_cm(leg)           slow per-leg calibration offset (homing error,
                           foot pad wear). Learned only while all four legs
                           agree the ground is flat, so a ramp or a step is
                           not mistaken for a calibration error.
    miss_rate(leg)         share of recent touchdowns that found no ground

Nothing has to be tuned by hand. The defaults are physical limits (how far a
foot can plausibly be off), not thresholds to calibrate.

    python foothold_feedback.py --selftest
"""

import math
import threading
import time
from collections import deque

LEGS = (0, 1, 2, 3)
LEG_NAMES = {0: "Front-Left", 1: "Front-Right", 2: "Rear-Right", 3: "Rear-Left"}


def _default_fk():
    """IK z from joint angles, using the robot's own FK (ik_and_gait). Only
    the geometry is borrowed; no gait or terrain state."""
    try:
        from inverse_kinematics.ik_and_gait import InverseKinematics
    except ImportError:
        from ik_and_gait import InverseKinematics            # run from that folder
    ik = InverseKinematics()
    return lambda r, p, k: ik.calculate_fk(r, p, k)[2]


class FootholdFeedback:
    def __init__(self, ride_height_cm=36.0, fk_z=None, window=5,
                 bias_alpha=0.05, flat_spread_cm=1.0, max_abs_dz_cm=20.0,
                 miss_window=10, logger=None):
        """fk_z: callable (roll, pitch, knee) -> foot z below the hip, cm.
        Defaults to ik_and_gait's calculate_fk."""
        self.ride_height_cm = float(ride_height_cm)
        self.fk_z = fk_z or _default_fk()
        self.window = int(window)
        self.bias_alpha = float(bias_alpha)
        self.flat_spread_cm = float(flat_spread_cm)
        self.max_abs_dz_cm = float(max_abs_dz_cm)
        self.log = logger or (lambda msg: print(f"[FEET] {msg}"))
        self._lock = threading.Lock()
        self._recent = {leg: deque(maxlen=self.window) for leg in LEGS}
        self._touch = {leg: deque(maxlen=int(miss_window)) for leg in LEGS}   # True = found ground
        self._bias = {leg: 0.0 for leg in LEGS}
        self._last = {leg: None for leg in LEGS}       # (time, kind, dz or None)
        self.calibrated = {leg: None for leg in LEGS}  # TDCAL: loaded knee amps
        self.rejected = 0
        self._logged = {}

    # -- input --------------------------------------------------------------

    def handle_line(self, line, now=None):
        """Feed every Pico line. Returns True if it was a TD/TDCAL line
        (consumed), else False so the caller's other handlers see it."""
        if line.startswith("TDCAL,"):
            parts = line.strip().split(",")
            try:
                leg, steps, loaded = int(parts[1]), int(parts[2]), float(parts[3])
            except (IndexError, ValueError):
                return True
            with self._lock:
                self.calibrated[leg] = loaded
            self.log(f"{LEG_NAMES.get(leg, leg)}: touchdown learned from {steps} steps "
                     f"(knee {loaded:.2f} A on landing) -- detection on.")
            return True
        if not line.startswith("TD,"):
            return False
        parts = line.strip().split(",")
        try:
            leg = int(parts[1])
            kind = parts[2]
            meas = [float(v) for v in parts[4:7]]
            ref = [float(v) for v in parts[7:10]]
        except (IndexError, ValueError):
            return True
        self.observe(leg, kind, meas, ref, now)
        return True

    def observe(self, leg, kind, measured_angles, ref_angles, now=None):
        """One touchdown event. Returns dz (cm) or None (miss, or rejected)."""
        if leg not in LEGS:
            return None
        now = time.monotonic() if now is None else now
        if kind == "M":
            with self._lock:
                self._touch[leg].append(False)
                self._last[leg] = (now, "M", None)
            self._log_event(leg, now, "no ground at touchdown (lower than expected)")
            return None
        if kind not in ("E", "P"):
            return None
        try:
            z_meas = self.fk_z(*measured_angles)
            z_ref = self.fk_z(*ref_angles)
        except (ValueError, ZeroDivisionError):
            self.rejected += 1
            return None
        dz = z_ref - z_meas
        if not math.isfinite(dz) or abs(dz) > self.max_abs_dz_cm:
            self.rejected += 1
            return None
        with self._lock:
            self._recent[leg].append(dz - self._bias[leg])
            self._touch[leg].append(True)
            self._last[leg] = (now, kind, dz)
            self._learn_bias()
        if kind == "E":
            self._log_event(leg, now, f"early contact, ground {dz:+.1f} cm vs ride height")
        return dz

    def _log_event(self, leg, now, msg, every_s=1.0):
        last = self._logged.get(leg)
        if last is None or now - last >= every_s:
            self._logged[leg] = now
            self.log(f"{LEG_NAMES.get(leg, leg)}: {msg}")

    def _learn_bias(self):
        """Per-leg offset that persists on flat ground. Each leg's recent
        ground is compared with the four-leg median; only a leg within
        flat_spread_cm of it (or within its own noise) nudges its bias, so a
        leg standing on a step or in a hole teaches nothing."""
        meds = {}
        for leg in LEGS:
            if len(self._recent[leg]) < 3:
                return
            meds[leg] = _median(self._recent[leg])
        center = _median(list(meds.values()))
        for leg in LEGS:
            resid = meds[leg] - center
            if abs(resid) <= max(self.flat_spread_cm, 3.0 * _mad(self._recent[leg])):
                self._bias[leg] += self.bias_alpha * resid
        # Keep the four biases centered on zero: a common offset is the ground
        # height, not a calibration error.
        mean_b = sum(self._bias.values()) / len(LEGS)
        for leg in LEGS:
            self._bias[leg] -= mean_b

    # -- output ---------------------------------------------------------------

    def ground_dz_cm(self, leg):
        """Recent ground height under this leg vs the ride-height ground, cm
        (+ = higher). 0.0 until it has plants (the ride-height assumption)."""
        with self._lock:
            r = self._recent[leg]
            return _median(r) if r else 0.0

    def plant_height_cm(self, leg):
        """Expected IK z (cm below the hip, + down) where this foot meets the
        ground. Starts at the ride height."""
        return self.ride_height_cm - self.ground_dz_cm(leg) - self.bias_cm(leg)

    def bias_cm(self, leg):
        with self._lock:
            return self._bias[leg]

    def miss_rate(self, leg):
        with self._lock:
            t = self._touch[leg]
            return (sum(1 for x in t if not x) / len(t)) if t else 0.0

    def samples(self, leg):
        with self._lock:
            return len(self._recent[leg])

    def has_data(self):
        with self._lock:
            return any(self._recent[leg] or self._touch[leg] for leg in LEGS)

    def summary(self):
        out = []
        for leg in LEGS:
            out.append(f"{LEG_NAMES[leg]}: "
                       f"ground {self.ground_dz_cm(leg):+.1f} cm, "
                       f"bias {self.bias_cm(leg):+.1f}, plant z "
                       f"{self.plant_height_cm(leg):.1f}, miss "
                       f"{100 * self.miss_rate(leg):.0f}% (n={self.samples(leg)})")
        return " | ".join(out)


def _median(values):
    v = sorted(values)
    n = len(v)
    if n == 0:
        return 0.0
    return v[n // 2] if n % 2 else 0.5 * (v[n // 2 - 1] + v[n // 2])


def _mad(values):
    m = _median(values)
    return _median([abs(x - m) for x in values])


# =============================================================================
# Self-test (no hardware)
# =============================================================================

def _selftest():
    import random
    random.seed(1)
    try:
        fk = _default_fk()
        from inverse_kinematics.ik_and_gait import InverseKinematics
    except ImportError:
        from ik_and_gait import InverseKinematics
    ik = InverseKinematics()

    def angles(z):
        s = ik.calculate(0.0, 0.0, z)
        return [s.roll, s.pitch, s.knee]

    fb = FootholdFeedback(ride_height_cm=36.0, logger=lambda m: None)
    ok = True
    ref = angles(36.0)
    true_bias = {0: 0.8, 1: -0.5, 2: 0.0, 3: -0.3}
    # 1. Flat floor with small homing errors: ground ~0, biases learned.
    for _ in range(60):
        for leg in LEGS:
            z = 36.0 - true_bias[leg] + random.gauss(0, 0.2)
            fb.observe(leg, "P", angles(z), ref)
    for leg in LEGS:
        exp_b = true_bias[leg] - sum(true_bias.values()) / 4
        if abs(fb.bias_cm(leg) - exp_b) > 0.3 or abs(fb.ground_dz_cm(leg)) > 0.4:
            ok = False
            print(f"  flat: leg {leg} bias {fb.bias_cm(leg):+.2f} (want {exp_b:+.2f}) "
                  f"ground {fb.ground_dz_cm(leg):+.2f}")
    b_before = dict((leg, fb.bias_cm(leg)) for leg in LEGS)
    # 2. Front-left steps onto a 4 cm block: its ground reads +4, bias unchanged.
    for _ in range(6):
        for leg in LEGS:
            lift = 4.0 if leg == 0 else 0.0
            z = 36.0 - true_bias[leg] - lift + random.gauss(0, 0.2)
            fb.observe(leg, "P", angles(z), ref)
    g0 = fb.ground_dz_cm(0)
    if abs(g0 - 4.0) > 0.6:
        ok = False
    drift = max(abs(fb.bias_cm(leg) - b_before[leg]) for leg in LEGS)
    if drift > 0.3:
        ok = False
    # 3. Misses and garbage.
    for _ in range(5):
        fb.observe(2, "M", None, None)
    bad = fb.observe(1, "P", [0, 0, 0], ref)
    print(f"block under FL: ground {g0:+.2f} cm (want +4.0), plant z "
          f"{fb.plant_height_cm(0):.2f}; bias drift {drift:.2f} cm; "
          f"RR miss rate {fb.miss_rate(2):.0%}; garbage rejected: {bad is None}")
    print(fb.summary())
    print("PASS" if ok and bad is None else "FAIL")
    return 0 if ok and bad is None else 1


if __name__ == "__main__":
    import sys
    if "--selftest" in sys.argv:
        sys.exit(_selftest())
    print(__doc__)
