#!/usr/bin/env python3
"""
apex_sim.py -- visual APEX robot simulator (stand-in for the Pi 5).

Runs on your PC. Standard library only (Pillow optional, for the camera and depth
feeds). It does two things at once:

  1. Serves the same HTTP API as stream_server.py, so the Windows app, the iOS app
     and the web dashboard connect to it like the real robot (127.0.0.1:5000).
  2. Serves a visual simulator at http://127.0.0.1:5000/sim : a 3D view of the
     robot walking, a top-down map, the ToF depth image, per-joint PID and motor
     current, the 12 per-joint reverse flags, and fault injection.

The gait is the REAL gait. It imports Code/Pi5/inverse_kinematics/ik_and_gait.py
(the same module pi5_main.py uses) to build every leg's joint trajectory, then
drives 12 simulated joints through the Pico's PID. Body motion comes from the feet:
the planted feet are pinned to the ground and the body moves the other way, so a
wrong joint-direction flag visibly breaks the walk instead of being decorative.

    python apex_sim.py                 # robot API + visual sim on port 5000
    python apex_sim.py --selftest      # headless check of every subsystem
    python apex_sim.py --speed 5       # run the physics 5x faster than real time

Models are simple on purpose. Trust them for gait geometry, state machines, gating,
flags and protocol. Treat absolute currents, speeds and PID response as indicative.
"""

import argparse
import io
import json
import math
import os
import random
import sys
import threading
import time
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

try:
    from PIL import Image, ImageDraw
except ImportError:                       # feeds are then 503, everything else works
    Image = ImageDraw = None

HERE = os.path.dirname(os.path.abspath(__file__))


def _import_gait():
    """The production gait module. Looked for next to the repo layout first."""
    candidates = [os.environ.get('APEX_IK_DIR', ''),
                  os.path.join(HERE, '..', 'Pi5', 'inverse_kinematics'),
                  os.path.join(HERE, 'inverse_kinematics')]
    for d in candidates:
        if d and os.path.isfile(os.path.join(d, 'ik_and_gait.py')):
            sys.path.insert(0, os.path.abspath(d))
            import ik_and_gait
            return ik_and_gait
    raise SystemExit('apex_sim.py needs Code/Pi5/inverse_kinematics/ik_and_gait.py '
                     '(looked next to this folder). Keep Sim inside the repo\'s Code folder, '
                     'or set APEX_IK_DIR to the folder holding ik_and_gait.py.')


G = _import_gait()
IK = G.InverseKinematics()

LEG_NAMES = ['FL', 'FR', 'RR', 'RL']
JOINTS = ('roll', 'pitch', 'knee')
HEALTH = ('imu', 'gps', 'compass', 'power', 'camera', 'audio', 'tof')
AVOID_NAMES = ('off', 'clear', 'avoiding', 'clearing', 'blocked', 'escape')
TERRAIN_NAMES = ('off', 'clear', 'caution', 'slowed', 'blocked')
SIDE_NAMES = (None, 'left', 'right', 'both')
FOOTHOLDS = ('safe', 'unknown', 'rough', 'slope', 'edge', 'step_up',
             'swing_blocked', 'drop', 'occluded')
COMPASS_POINTS = ('N', 'NE', 'E', 'SE', 'S', 'SW', 'W', 'NW')

# ---- constants (match the firmware and the app where they exist) ---------------
KP, KI, DEADBAND_DEG = 0.8, 0.02, 1.0               # Pico motor_control.py (kd = 0)
STALL_A = 9.2                                       # goBILDA 5203 at 12 V
FREE_DPS = (360.0, 360.0, 180.0)                    # roll, pitch, knee output shaft
MOTOR_TAU = 0.025
DT = 0.002                                          # physics and PID step
STEP_TICK_S = 0.09                                  # one gait step (STEP_TICK_MS on the Picos)
PACK_LOW_V, PACK_CUTOFF_V = 10.5, 9.9
PICO_FW = 20261224                                  # as pi5_main.EXPECTED_PICO_FW
HOME_POSE = tuple(G.HOME_POSE)                      # (90, 0, 180) mechanical zero
ORIGIN_LAT, ORIGIN_LON = 41.0, -74.1                # Saddle River area
M_PER_DEG_LAT = 111320.0

# Gait settings, as pi5_main.py / quadruped_sim.py
STRIDE_CM, STAND_HEIGHT, SWING_HEIGHT, STANCE_PUSH = 10.0, 36.0, 5.0, 0.0
BODY_SHIFT_CM, TURN_BODY_SHIFT_CM = 2.0, 4.0
MAX_YAW_PER_CYCLE, YAW_FULL_SPIN_DEG = 10.0, 90.0
GROUND_Z = STAND_HEIGHT - 1.0                       # a foot below this height is planted

FAULTS = {
    'gps_loss': 'GPS fix lost',
    'gps_noise': 'GPS multipath (large position error, high HDOP)',
    'imu_fail': 'IMU stops reporting',
    'compass_fail': 'Compass stops reporting',
    'compass_distortion': 'Compass near steel (under-tracks rotation, like the real robot)',
    'power_fail': 'INA226 power monitor offline',
    'camera_fail': 'Camera offline',
    'tof_fail': 'ToF camera offline',
    'audio_fail': 'Audio offline',
    'battery_low': 'Pack at low-battery level',
    'battery_critical': 'Pack below cutoff',
    'knee_stall_FL': 'Front-left knee jammed', 'knee_stall_FR': 'Front-right knee jammed',
    'knee_stall_RR': 'Rear-right knee jammed', 'knee_stall_RL': 'Rear-left knee jammed',
    'link_loss_FL': 'FL Pico UART silent', 'link_loss_FR': 'FR Pico UART silent',
    'link_loss_RR': 'RR Pico UART silent', 'link_loss_RL': 'RL Pico UART silent',
    'pi_hot': 'Pi 5 overheating and throttling',
    'encoder_errors': 'Encoder glitches on FL pitch',
}


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


def wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


# =============================================================================
# Real gait, from ik_and_gait.py (mirrors quadruped_sim.build_gait)
# =============================================================================

class GaitSource:
    """Builds and caches the per-leg joint trajectories for a (stride, yaw) pair."""

    def __init__(self):
        self.n = G.GAIT_STEPS
        self.swing_steps = G.SWING_STEPS
        self.offsets = G.phase_offsets(self.n, self.swing_steps)
        self.cache = {}

    def build(self, fwd_stride, yaw_deg, swing=SWING_HEIGHT, dz4=None):
        dz4 = tuple(round(v * 2.0) / 2.0 for v in dz4) if dz4 else (0.0, 0.0, 0.0, 0.0)
        key = (round(fwd_stride, 1), round(yaw_deg, 2), round(swing, 1), dz4)
        if key in self.cache:
            return self.cache[key]
        n = self.n
        swing_fraction = self.swing_steps / n
        yaw_rad = math.radians(yaw_deg)
        turn_frac = abs(yaw_deg) / MAX_YAW_PER_CYCLE if MAX_YAW_PER_CYCLE else 0.0
        body_shift = BODY_SHIFT_CM + (TURN_BODY_SHIFT_CM - BODY_SHIFT_CM) * turn_frac
        ref = G.body_twist_xy_path(G.HIP_POSITIONS[G.LEG_FL], G.LEG_SIGN_X[G.LEG_FL],
                                   G.LEG_SIGN_Y[G.LEG_FL], num_steps=n,
                                   swing_fraction=swing_fraction,
                                   center_height_z=STAND_HEIGHT, swing_height=swing)
        swing_idx = [i for i, s in enumerate(ref) if s[3]]
        shift = G.body_shift_profile(swing_idx, self.offsets, n, body_shift)
        dz = {leg: dz4[i] for i, leg in enumerate(G.LEG_ORDER)}
        per_leg = {}
        for leg in G.LEG_ORDER:
            xy = G.body_twist_xy_path(
                G.HIP_POSITIONS[leg], G.LEG_SIGN_X[leg], G.LEG_SIGN_Y[leg], num_steps=n,
                swing_fraction=swing_fraction, fwd_cm=fwd_stride, yaw_rad=yaw_rad,
                center_height_z=STAND_HEIGHT + dz[leg], swing_height=swing,
                stance_push=STANCE_PUSH)
            path = G.apply_body_shift(xy, leg, self.offsets, shift, n)
            per_leg[leg] = G.GaitIK(IK, path).get_gait_ik()
        if len(self.cache) > 80:
            self.cache.clear()
        self.cache[key] = per_leg
        return per_leg


GAIT = GaitSource()


def steering_command(direction_deg, stride_scale):
    """Same policy as pi5_main's main loop: direction -> (fwd stride cm, yaw per cycle)."""
    d = clamp(float(direction_deg), -90.0, 90.0)
    spin = min(1.0, abs(d) / YAW_FULL_SPIN_DEG)
    fwd = STRIDE_CM * stride_scale * (1.0 - spin)
    yaw = (-MAX_YAW_PER_CYCLE * spin * math.copysign(1.0, d)) if d else 0.0
    return fwd, yaw


LEG_FLIP_X = {leg: G.LEG_SIGN_X[leg] < 0 for leg in G.LEG_ORDER}
LEG_FLIP_Y = {leg: G.LEG_SIGN_Y[leg] < 0 for leg in G.LEG_ORDER}


def leg_nodes(roll_deg, pitch_deg, knee_deg):
    """Shoulder, knee, foot in the leg's local frame (as quadruped_sim.leg_nodes)."""
    a, b = IK.SEGMENT_LENGTHS['a'], IK.SEGMENT_LENGTHS['b']
    roll_rad = math.radians(roll_deg + 90.0)
    pitch_rad = math.radians(pitch_deg)
    s = (a * math.sin(roll_rad), 0.0, a * math.cos(roll_rad))
    knee_y = b * math.sin(pitch_rad)
    z_rel = b * math.cos(pitch_rad)
    r = math.sqrt(z_rel ** 2 + a ** 2)
    phi2 = math.acos(clamp(a / r, -1.0, 1.0))
    phi1 = roll_rad - phi2
    k = (r * math.sin(phi1), knee_y, r * math.cos(phi1))
    f = IK.calculate_fk(roll_deg, pitch_deg, knee_deg)
    return s, k, f


def mount_to_body(leg, node):
    px, py, pz = node
    if LEG_FLIP_X[leg]:
        px = -px
    if LEG_FLIP_Y[leg]:
        py = -py
    hx, hy = G.HIP_POSITIONS[leg]
    return (hx + px, hy + py, pz)


def fit_rigid(P, Q):
    """2D rigid fit P ~= R(dtheta) Q + c: body motion between two samples of the
    same planted feet (as quadruped_sim.fit_rigid)."""
    n = len(P)
    pbx = sum(p[0] for p in P) / n
    pby = sum(p[1] for p in P) / n
    qbx = sum(q[0] for q in Q) / n
    qby = sum(q[1] for q in Q) / n
    num = den = 0.0
    for p, q in zip(P, Q):
        ax, ay = q[0] - qbx, q[1] - qby
        bx, by = p[0] - pbx, p[1] - pby
        num += ax * by - ay * bx
        den += ax * bx + ay * by
    dth = math.atan2(num, den)
    c, s = math.cos(dth), math.sin(dth)
    return pbx - (c * qbx - s * qby), pby - (s * qbx + c * qby), dth


def convex_hull(pts):
    pts = sorted(set(pts))
    if len(pts) < 3:
        return pts
    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


def support_margin(pts, point=(0.0, 0.0)):
    """Distance (cm) from `point` to the nearest edge of the support polygon of the
    planted feet; negative when outside it. -99 with fewer than 3 feet down."""
    hull = convex_hull(pts)
    if len(hull) < 3:
        return -99.0
    best = 1e9
    for i in range(len(hull)):
        a, b = hull[i], hull[(i + 1) % len(hull)]
        ex, ey = b[0] - a[0], b[1] - a[1]
        length = math.hypot(ex, ey) or 1e-9
        best = min(best, (ex * (point[1] - a[1]) - ey * (point[0] - a[0])) / length)
    return best


# =============================================================================
# Terrain: height field under the robot, ToF ray marching and the ToF analysis
# =============================================================================

# Foothold codes, indices into FOOTHOLDS
FH_SAFE, FH_UNKNOWN, FH_ROUGH, FH_SLOPE, FH_EDGE, FH_STEP_UP, FH_BLOCKED, FH_DROP, FH_OCCLUDED = range(9)
TERRAIN_PRESETS = {
    'rubble': 'Rough ground: random bumps and dips, up to plus or minus 7 cm, 3.4 m long',
    'curb': 'One 7 cm ledge up, 1.4 m plateau, 7 cm ledge down',
    'stairs': 'Three 5 cm risers up, a 15 cm plateau, three risers down',
    'slope': '8 degree ramp up to a 17 cm plateau, then back down',
}
STEP_MIN_CM = 4.0          # a rise of this much within 20 cm of range is a step
STEP_BLOCK_CM = 14.0       # taller than the swing can clear
ROUGH_MIN_CM = 1.2         # rms of the lane height about its fit
MAX_SWING_CM = 13.0        # NOT what the robot does: pi5_main caps the swing at 6 cm, so
                           # ledges this sim walks over would stop the real robot


def _smooth(x, lo, hi):
    t = clamp((x - lo) / (hi - lo), 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


class Terrain:
    """Rectangular patches of a height grid (cm), each laid out along a compass
    heading. Everywhere outside a patch the ground is flat at height 0. Patches start
    and end at height 0 so the ground is continuous."""

    _counter = [0]                  # versions never repeat, even across a reset

    def __init__(self):
        self.patches = []
        self.version = 0
        self.hmax_m = 0.0
        self.hmin_m = 0.0

    def clear(self):
        self.patches = []
        self._finish()

    def _finish(self):
        Terrain._counter[0] += 1
        self.version = Terrain._counter[0]
        hs = [v for p in self.patches for v in p['h']]
        self.hmax_m = max(hs) / 100.0 if hs else 0.0
        self.hmin_m = min(hs) / 100.0 if hs else 0.0

    def add_patch(self, name, ox, oy, heading_deg, width, length, cell, fn):
        nv, nu = int(round(length / cell)) + 1, int(round(width / cell)) + 1
        grid = [0.0] * (nv * nu)
        for i in range(1, nv - 1):
            v = i * cell
            for j in range(1, nu - 1):
                grid[i * nu + j] = fn(v, j * cell - width / 2.0)
        th = math.radians(heading_deg)
        fx, fy = math.sin(th), math.cos(th)
        cx, cy = ox + fx * length / 2.0, oy + fy * length / 2.0
        self.patches.append({
            'name': name, 'ox': ox, 'oy': oy, 'heading': heading_deg, 'fx': fx, 'fy': fy,
            'rx': fy, 'ry': -fx, 'width': width, 'length': length, 'cell': cell,
            'nv': nv, 'nu': nu, 'h': grid, 'cx': cx, 'cy': cy,
            'rad': math.hypot(width, length) / 2.0})
        self._finish()

    def near(self, x, y, margin=1.0):
        for p in self.patches:
            if math.hypot(x - p['cx'], y - p['cy']) < p['rad'] + margin:
                return True
        return False

    def height_cm(self, x, y):
        total = 0.0
        for p in self.patches:
            dx, dy = x - p['ox'], y - p['oy']
            v = dx * p['fx'] + dy * p['fy']
            if v < 0.0 or v >= p['length']:
                continue
            u = dx * p['rx'] + dy * p['ry'] + p['width'] * 0.5
            if u < 0.0 or u >= p['width']:
                continue
            cell, nu = p['cell'], p['nu']
            gv, gu = v / cell, u / cell
            i, j = int(gv), int(gu)
            if i > p['nv'] - 2:
                i = p['nv'] - 2
            if j > nu - 2:
                j = nu - 2
            fv, fu = gv - i, gu - j
            h, b = p['h'], i * nu + j
            total += (h[b] * (1.0 - fu) + h[b + 1] * fu) * (1.0 - fv) \
                + (h[b + nu] * (1.0 - fu) + h[b + nu + 1] * fu) * fv
        return total

    def build_preset(self, name, ox, oy, heading_deg, seed=1):
        """Replace the terrain with one preset starting at (ox, oy), laid along heading."""
        if name not in TERRAIN_PRESETS:
            return False
        self.patches = []
        rng = random.Random(seed)
        if name == 'curb':
            def fn(v, u):
                return 7.0 if 0.8 <= v < 2.2 else 0.0
            self.add_patch(name, ox, oy, heading_deg, 1.8, 3.0, 0.02, fn)
        elif name == 'stairs':
            bands = [(0.6, 0.95, 5.0), (0.95, 1.3, 10.0), (1.3, 1.65, 15.0), (1.65, 2.5, 15.0),
                     (2.5, 2.85, 10.0), (2.85, 3.2, 5.0)]
            def fn(v, u):
                for a, b, h in bands:
                    if a <= v < b:
                        return h
                return 0.0
            self.add_patch(name, ox, oy, heading_deg, 1.8, 3.8, 0.02, fn)
        elif name == 'slope':
            tan = math.tan(math.radians(8.0))
            def fn(v, u):
                if v < 0.6 or v > 4.0:
                    return 0.0
                if v < 1.8:
                    return (v - 0.6) * tan * 100.0
                if v < 2.8:
                    return 1.2 * tan * 100.0
                return (4.0 - v) * tan * 100.0
            self.add_patch(name, ox, oy, heading_deg, 1.8, 4.6, 0.03, fn)
        else:                                                    # rubble
            width, length, cell = 1.8, 3.4, 0.03
            nv, nu = int(round(length / cell)) + 1, int(round(width / cell)) + 1
            field = [0.0] * (nv * nu)
            for _ in range(90):
                v0, u0 = rng.uniform(0.2, length - 0.2), rng.uniform(-width / 2, width / 2)
                sig, amp = rng.uniform(0.07, 0.16), rng.uniform(2.5, 5.5) * rng.choice((-1.0, 1.0))
                rad = int(3.0 * sig / cell) + 1
                ci, cj = int(v0 / cell), int((u0 + width / 2) / cell)
                for i in range(max(0, ci - rad), min(nv, ci + rad + 1)):
                    dv = i * cell - v0
                    for j in range(max(0, cj - rad), min(nu, cj + rad + 1)):
                        du = j * cell - width / 2 - u0
                        field[i * nu + j] += amp * math.exp(-(dv * dv + du * du) / (2 * sig * sig))
            def fn(v, u):
                i, j = int(round(v / cell)), int(round((u + width / 2) / cell))
                win = _smooth(v, 0.15, 0.45) * _smooth(length - v, 0.15, 0.45) \
                    * _smooth(u + width / 2, 0.0, 0.25) * _smooth(width / 2 - u, 0.0, 0.25)
                return clamp(field[i * nu + j] * win, -7.0, 7.0)
            self.add_patch(name, ox, oy, heading_deg, width, length, cell, fn)
        return True

    def dump(self):
        return {'ver': self.version, 'patches': [{
            'name': p['name'], 'ox': p['ox'], 'oy': p['oy'], 'heading': p['heading'],
            'width': p['width'], 'length': p['length'], 'cell': p['cell'],
            'nv': p['nv'], 'nu': p['nu'], 'h': [round(v, 1) for v in p['h']]}
            for p in self.patches], 'presets': TERRAIN_PRESETS}


def plane_fit(pts):
    """Least squares z = z0 + a x + b y through (x, y, z) points; None if degenerate."""
    n = len(pts)
    if n < 3:
        return None
    sx = sum(p[0] for p in pts); sy = sum(p[1] for p in pts); sz = sum(p[2] for p in pts)
    sxx = sum(p[0] * p[0] for p in pts); syy = sum(p[1] * p[1] for p in pts)
    sxy = sum(p[0] * p[1] for p in pts)
    sxz = sum(p[0] * p[2] for p in pts); syz = sum(p[1] * p[2] for p in pts)
    m = [[n, sx, sy, sz], [sx, sxx, sxy, sxz], [sy, sxy, syy, syz]]
    for col in range(3):
        piv = max(range(col, 3), key=lambda r: abs(m[r][col]))
        if abs(m[piv][col]) < 1e-9:
            return None
        m[col], m[piv] = m[piv], m[col]
        for r in range(3):
            if r != col:
                f = m[r][col] / m[col][col]
                for k in range(col, 4):
                    m[r][k] -= f * m[col][k]
    return tuple(m[i][3] / m[i][i] for i in range(3))


def ray_march(terr, ox, oy, oz, dx, dy, dz, tmax=2.0, step=0.04):
    """Distance along a ray (metres) to the height field, 1e9 if none within tmax."""
    hmax = terr.hmax_m
    if dz >= 0.0 and oz > hmax:
        return 1e9
    prev = oz - terr.height_cm(ox, oy) / 100.0
    t = step
    while t <= tmax:
        z = oz + dz * t
        if dz >= 0.0 and z > hmax:
            return 1e9
        d = z - terr.height_cm(ox + dx * t, oy + dy * t) / 100.0
        if d <= 0.0:
            return (t - step) + step * prev / (prev - d) if prev > d else t
        prev = d
        t += step
    return 1e9


def _median(vals):
    s = sorted(vals)
    n = len(s)
    return s[n // 2] if n % 2 else 0.5 * (s[n // 2 - 1] + s[n // 2])


def _line_fit(xs, ys):
    n = len(xs)
    mx, my = sum(xs) / n, sum(ys) / n
    sxx = sum((x - mx) ** 2 for x in xs)
    b = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sxx if sxx > 1e-9 else 0.0
    a = my - b * mx
    rms = math.sqrt(sum((y - a - b * x) ** 2 for x, y in zip(xs, ys)) / n)
    return a, b, rms


def classify_patch(pts):
    """Foothold code for a set of (forward cm, height cm) ground points."""
    if len(pts) < 4:
        return FH_UNKNOWN
    near = [h for f, h in pts if f < 38.0]
    far = [h for f, h in pts if f >= 46.0]
    if near and far:
        dj = sum(far) / len(far) - sum(near) / len(near)
        if dj >= STEP_BLOCK_CM:
            return FH_BLOCKED
        if dj >= STEP_MIN_CM:
            return FH_STEP_UP
        if dj <= -STEP_MIN_CM:
            return FH_DROP
    a, b, rms = _line_fit([p[0] for p in pts], [p[1] for p in pts])
    if rms > ROUGH_MIN_CM:
        return FH_ROUGH
    if abs(math.degrees(math.atan(b))) > 5.0:
        return FH_SLOPE
    return FH_SAFE


def analyze_terrain(points):
    """What the ToF pipeline reads from one depth frame. `points` are (forward cm,
    lateral cm right, height cm above the ground under the body). Looks at the lane
    in front of the body, 56 cm wide, from 10 to 100 cm out."""
    lane = [(f, h) for f, l, h in points if abs(l) <= 28.0 and 10.0 <= f <= 100.0]
    bins = []
    for k in range(9):
        lo = 10.0 + 10.0 * k
        vals = [h for f, h in lane if lo <= f < lo + 10.0]
        bins.append((lo + 5.0, _median(vals) if len(vals) >= 2 else None))
    valid = [(d, h) for d, h in bins if h is not None]
    out = {'profile': [[d, None if h is None else round(h, 1)] for d, h in bins],
           'slope_deg': 0.0, 'rough_cm': 0.0, 'step': None, 'blocked': False,
           'unknown': len(valid) < 3, 'swing_need': None, 'feet': [FH_SAFE] * 4,
           'lane_n': len(lane)}
    # a step: the largest rise or fall over a 20 cm span of range
    best = None
    for k in range(len(bins) - 2):
        a, b = bins[k][1], bins[k + 2][1]
        if a is None or b is None:
            continue
        jump = b - a
        if abs(jump) >= STEP_MIN_CM and (best is None or abs(jump) > abs(best[1])):
            best = (bins[k][0] + 10.0, jump)
    if best:
        out['step'] = {'dist': best[0], 'delta': round(best[1], 1)}
        if abs(best[1]) >= STEP_BLOCK_CM and best[0] <= 45.0:
            out['blocked'] = True
    if len(valid) >= 3:
        a, b, _ = _line_fit([d for d, h in valid], [h for d, h in valid])
        pf = [f for f, h in lane]
        ph = [h for f, h in lane]
        _, _, rms = _line_fit(pf, ph) if len(lane) >= 6 else (0, 0, 0.0)
        out['slope_deg'] = round(math.degrees(math.atan(b)), 1)
        out['rough_cm'] = round(rms, 2)
    # footholds of the two front feet: the 24 cm wide strip beside each hip
    for leg, sign in ((0, -1.0), (1, 1.0)):
        strip = [(f, h) for f, l, h in points if 22.0 <= f <= 62.0 and 8.0 <= sign * l <= 32.0]
        out['feet'][leg] = classify_patch(strip)
    return out


# =============================================================================
# One joint: Pico PID + BTS7960 + goBILDA motor
# =============================================================================

class Joint:
    def __init__(self, index, home):
        self.index = index
        self.free = FREE_DPS[index]
        self.home = home
        self.angle = home          # what the firmware's encoder reports (standardized), deg
        self.target = home
        self.vel = 0.0             # deg/s
        self.integral = 0.0
        self.duty = 0.0            # -1..1
        self.amps = 0.0
        self.saturated_s = 0.0
        self.jammed = False
        self.blocked = False       # foot is against a ledge (terrain stub)
        self.load = 0.0            # fraction of stall torque

    def step(self, dt, vbat, powered):
        if not powered:
            self.duty = 0.0
            self.vel *= math.exp(-dt / 0.05)
            self.angle += self.vel * dt
            self.amps = 0.0
            self.integral = 0.0
            return
        err = self.target - self.angle
        if abs(err) < DEADBAND_DEG:
            self.duty = 0.0
            self.integral *= 0.98
        else:
            self.integral = clamp(self.integral + err * dt, -1.0 / KI, 1.0 / KI)
            raw = KP * err + KI * self.integral
            ramp = clamp(abs(err) - DEADBAND_DEG, 0.0, 1.0)
            self.duty = clamp(raw * ramp, -1.0, 1.0)
        v_cmd = self.duty * self.free * (vbat / 12.0) * (1.0 - 0.6 * self.load)
        if self.jammed or self.blocked:
            self.vel = 0.0
        else:
            self.vel += (v_cmd - self.vel) * (1.0 - math.exp(-dt / MOTOR_TAU))
            self.angle += self.vel * dt
        speed_frac = abs(self.vel) / self.free
        torque_frac = clamp(self.load + 0.08 * min(1.0, speed_frac * 8)
                            + 0.5 * abs(self.duty) * (1.0 - speed_frac), 0.0, 1.0)
        self.amps = 0.15 + STALL_A * torque_frac
        if (self.jammed or self.blocked) and abs(self.duty) > 0.05:
            self.amps = STALL_A * abs(self.duty)
        # Stall timer: time at full duty without moving. Real motion drains it; a
        # stationary joint that is not pushing (waiting in its deadband) keeps it, so a
        # jammed knee that only pushes during the swing still adds up across steps.
        if abs(self.duty) > 0.95 and abs(self.vel) < 3.0:
            self.saturated_s += dt
        elif abs(self.vel) >= 3.0:
            self.saturated_s = max(0.0, self.saturated_s - dt * 2.0)


# =============================================================================
# Robot
# =============================================================================

class Robot:
    def __init__(self, seed=1):
        self.rng = random.Random(seed)
        self.lock = threading.RLock()
        self.speed_mult = 1.0
        self.reset()

    # ---- state ---------------------------------------------------------------
    def reset(self):
        with self.lock:
            self.t = 0.0
            self.homed = [0, 0, 0, 0]
            self.deactivated = [0, 0, 0, 0]
            self.aborted = [False] * 4
            self.standing = 0
            self.walking = 0
            self.manual_hold = 0
            self.direction = 0
            self.joints = [[Joint(j, HOME_POSE[j]) for j in range(3)] for _ in range(4)]
            # Per-joint reverse flags. rev_flag is what the Pico firmware has;
            # mount_rev is what the hardware physically needs (assumed: all False,
            # as pico_main.py ships). A mismatch drives that joint the wrong way.
            if not hasattr(self, 'rev_flag'):
                self.rev_flag = [[False] * 3 for _ in range(4)]
                self.mount_rev = [[False] * 3 for _ in range(4)]
            self.ramp = 0.0
            self.walk_blend = 0.0
            self.tick = 0
            self.tick_t = 0.0
            self.gait_fwd, self.gait_yaw = STRIDE_CM, 0.0
            self.gait_sent_dir, self.gait_sent_stride, self.gait_sent_t = 0.0, 1.0, -9.0
            self.gait_swing, self.gait_dz = SWING_HEIGHT, (0.0, 0.0, 0.0, 0.0)
            self.gait_sent_swing, self.gait_sent_dz = SWING_HEIGHT, (0.0, 0.0, 0.0, 0.0)
            # terrain: height field, contact solve, and the ToF-driven gait adjustments
            self.terrain = Terrain()
            self.stub = [False] * 4
            self.stub_count = [0] * 4
            self.liftoff = [0.0] * 4
            self.body_z = STAND_HEIGHT
            self.slope_a = self.slope_c = 0.0
            self.tilt_roll = self.tilt_pitch = 0.0
            self.ground_cm = 0.0
            self.climb = 1.0
            self.tv = None
            self.tv_next = 0.0
            self.tv_wall = 0.0
            self.swing_cmd = SWING_HEIGHT
            self.swing_hold_pos = (0.0, 0.0)
            self.level_dz = (0.0, 0.0, 0.0, 0.0)
            self.lvl_roll = self.lvl_pitch = 0.0
            self.fh_hist = []
            self.rear_feet = [FH_SAFE, FH_SAFE]
            self.tof_rng = random.Random(5)
            self.tof_cache = {}
            self.swing = [False] * 4
            self.faults = set()
            self.events = []
            self.enc_errors = [0, 0, 0, 0]
            self.obstacles = [dict(x=0.0, y=1.5, w=0.5, d=0.4, h=0.4)]
            # body in a world ENU frame, metres. yaw is counter-clockwise radians (the
            # gait's convention); heading is compass degrees, clockwise from north.
            self.x = self.y = 0.0
            self.yaw = 0.0
            self.speed = 0.0
            self.yaw_rate = 0.0
            self.roll = self.pitch = 0.0
            self.nodes = {leg: None for leg in G.LEG_ORDER}   # body-frame points, cm
            self.feet_prev = {}
            self.planted = [True] * 4
            self.trail = []
            self.prints = []
            self.next_odo = 0.0
            self.soc = 0.92
            self.vbat = 12.4
            self.vbat_f = 12.4          # filtered, what the Pico's divider reports
            self.pack_amps = 0.0
            self.margin = 9.9
            self.unstable_t = 0.0
            self.unstable = False
            self.waypoints = []
            self.wp_index = 0
            self.nav_mode = 0
            self.nav_paused = 0
            self.wp_dist = None
            self.avoid_available, self.avoid_enabled = 1, 0
            self.avoid_state, self.avoid_steer, self.avoid_stride = 0, 0, 100
            self.avoid_hold_until = 0.0
            self.terrain_available, self.terrain_enabled = 1, 0
            self.terrain_state, self.terrain_stride, self.terrain_side = 0, 100, 0
            self.terrain_legs = [0, 0, 0, 0]
            self.vision_ms = None
            self.gps_warm_until = 8.0
            self.gps_fix, self.gps_sats, self.gps_hdop = 0, 0, None
            self.gps_lat = self.gps_lon = None
            self.compass_deg = 0.0
            self.compass_acc = 0.0
            self.compass_true_prev = 0.0
            self.imu_roll = self.imu_pitch = 0.0
            self.rail_v, self.rail_a = 5.1, 1.4
            self.cpu_temp = 48.0
            self.throttle = 0
            self.client_seen = None
            self.link_age = [50.0] * 4
            self.trace = []
            self.trace_next = 0.0
            self.update_kinematics()

    @property
    def heading(self):
        return (-math.degrees(self.yaw)) % 360.0

    def event(self, kind, leg, joint=None):
        self.events.insert(0, {'time_unix': int(time.time()), 'kind': kind,
                               'leg': LEG_NAMES[leg], 'joint': joint})
        del self.events[12:]

    # ---- operator commands (same gating as pi5_main) ---------------------------
    def home_leg(self, leg):
        with self.lock:
            if self.link_down(leg):
                return False, LEG_NAMES[leg] + ' is not answering.'
            self.homed[leg] = 1
            self.aborted[leg] = False
            for j in self.joints[leg]:
                j.jammed = False
                j.saturated_s = 0.0
                j.integral = 0.0
            return True, None

    def stand(self):
        with self.lock:
            if not all(self.homed):
                return False, 'Home every leg before Stand.'
            if self.critical():
                return False, 'Battery below cutoff.'
            self.standing, self.walking = 1, 0
            return True, None

    def go(self):
        with self.lock:
            if not (all(self.homed) and self.standing):
                return False, 'Home every leg and Stand before Go.'
            if self.critical():
                return False, 'Battery below cutoff.'
            self.walking = 1
            return True, None

    def stop(self):
        with self.lock:
            self.standing, self.walking = 0, 0

    def link_down(self, leg):
        return ('link_loss_' + LEG_NAMES[leg]) in self.faults

    def critical(self):
        return self.vbat_f < PACK_CUTOFF_V

    def set_waypoints(self, pairs):
        with self.lock:
            self.waypoints = [[float(a), float(b)] for a, b in pairs]
            self.wp_index = 0

    def nav_control(self, action):
        with self.lock:
            if action == 'start' and self.waypoints:
                self.nav_mode, self.nav_paused, self.wp_index = 1, 0, 0
            elif action == 'pause':
                self.nav_paused = 1
            elif action == 'stop':
                self.nav_mode, self.nav_paused, self.wp_index = 0, 0, 0

    def set_fault(self, name, on):
        if name not in FAULTS:
            return False
        with self.lock:
            (self.faults.add if on else self.faults.discard)(name)
            if name.startswith('knee_stall_'):
                leg = LEG_NAMES.index(name[-2:])
                self.joints[leg][2].jammed = bool(on)
                if not on:
                    self.joints[leg][2].saturated_s = 0.0
        return True

    def set_flag(self, leg, joint, rev, mount=False):
        with self.lock:
            (self.mount_rev if mount else self.rev_flag)[leg][joint] = bool(rev)

    def joint_sign(self, leg, j):
        """+1 when the firmware flag matches what the hardware needs, -1 when not.
        With a wrong flag the output moves opposite to the command (the PID still
        sees a consistent encoder, because the flag flips encoder and drive together)."""
        return 1.0 if self.rev_flag[leg][j] == self.mount_rev[leg][j] else -1.0

    def phys_angles(self, leg):
        return [HOME_POSE[j] + self.joint_sign(leg, j) * (self.joints[leg][j].angle - HOME_POSE[j])
                for j in range(3)]

    def flags_wrong(self):
        return [[self.rev_flag[l][j] != self.mount_rev[l][j] for j in range(3)] for l in range(4)]

    # ---- gait --------------------------------------------------------------------
    def refresh_gait(self):
        """Rebuild the trajectories when steering or stride changes (as pi5_main)."""
        scale = 0.0 if self.manual_hold else 1.0
        scale *= self.avoid_stride / 100.0 * self.terrain_stride / 100.0
        d = clamp(self.direction + self.avoid_steer, -90, 90)
        swing, dz = self.swing_cmd, self.level_dz
        if (abs(d - self.gait_sent_dir) > 5 or abs(scale - self.gait_sent_stride) > 0.05
                or abs(swing - self.gait_sent_swing) > 0.4 or dz != self.gait_sent_dz) \
                and self.t - self.gait_sent_t > 0.3:
            self.gait_fwd, self.gait_yaw = steering_command(d, scale)
            self.gait_sent_dir, self.gait_sent_stride, self.gait_sent_t = d, scale, self.t
            self.gait_sent_swing, self.gait_sent_dz = swing, dz
            self.gait_swing, self.gait_dz = swing, dz

    def leg_targets(self, leg):
        """Joint targets (standardized) for one leg, and whether it is in swing."""
        n = GAIT.n
        stand = GAIT.build(STRIDE_CM, 0.0)[leg][GAIT.offsets[leg] % n]
        home = HOME_POSE
        base = [home[i] + (stand[i] - home[i]) * self.ramp for i in range(3)]
        if self.walk_blend <= 0.0 or self.ramp < 0.99 or self.aborted[leg]:
            return base, False
        step = GAIT.build(self.gait_fwd, self.gait_yaw, self.gait_swing,
                          self.gait_dz)[leg][(self.tick + GAIT.offsets[leg]) % n]
        w = self.walk_blend
        out = [base[i] + (step[i] - base[i]) * w for i in range(3)]
        return out, bool(step[3]) and w > 0.5

    # ---- terrain contact ----------------------------------------------------------
    def terrain_contact(self, feet, planted):
        """Where the feet meet the height field. With flat ground nearby this is the
        plain rule (a foot at full extension is down). Near a terrain patch the body
        rests on its planted feet: fit the plane z0 + a x + c y through the planted
        feet, which gives the body height and tilt, and then a swinging foot is down
        when it reaches the ground and a foot driven into the ledge is a stub."""
        tr = self.terrain
        self.ground_cm = tr.height_cm(self.x, self.y) if tr.patches else 0.0
        stub = [False] * 4
        sol = None
        if tr.patches and tr.near(self.x, self.y, 1.2) and len(feet) == 4:
            c, s = math.cos(self.yaw), math.sin(self.yaw)
            q, hg = {}, {}
            for leg, f in feet.items():
                wx = self.x + (f[0] * c - f[1] * s) / 100.0
                wy = self.y + (f[0] * s + f[1] * c) / 100.0
                hg[leg] = tr.height_cm(wx, wy)
                q[leg] = hg[leg] + f[2]                      # body height at the foot when it touches
            for l in G.LEG_ORDER:
                if not self.swing[l]:
                    self.liftoff[l] = hg[l]                   # ground height where this foot last stood
            P = [l for l in G.LEG_ORDER if not self.swing[l]] or list(G.LEG_ORDER)
            for _ in range(3):
                sol = plane_fit([(feet[l][0], feet[l][1], q[l]) for l in P])
                if sol is None:
                    break
                z0, a, cc = sol
                clr = {l: z0 + a * feet[l][0] + cc * feet[l][1] - q[l] for l in G.LEG_ORDER}
                # a swinging foot is stubbed when the ground under it has risen, since the
                # foot left the ground, by more than the foot has been lifted
                stub = [bool(self.swing[l]) and hg[l] - self.liftoff[l]
                        > (STAND_HEIGHT + self.gait_dz[l] - feet[l][2]) + 2.0 for l in G.LEG_ORDER]
                newP = [l for l in G.LEG_ORDER if clr[l] <= 1.0 and not stub[l]]
                if len(newP) >= 3 and set(newP) != set(P):
                    P = newP
                    continue
                break
            if sol is not None:
                planted = set(P) if len(P) >= 3 else set()
        if sol is not None:
            z0, a, cc = sol
        else:
            z0, a, cc = STAND_HEIGHT, 0.0, 0.0
        k = 0.4
        self.body_z += (z0 - self.body_z) * k
        self.slope_a += (a - self.slope_a) * k
        self.slope_c += (cc - self.slope_c) * k
        self.tilt_roll = -math.degrees(math.atan(self.slope_a))
        self.tilt_pitch = math.degrees(math.atan(self.slope_c))
        self.climb = 1.0 + 3.0 * abs(math.sin(math.radians(max(abs(self.tilt_roll), abs(self.tilt_pitch)))))
        for leg in G.LEG_ORDER:
            if stub[leg] and not self.stub[leg]:
                self.stub_count[leg] += 1
                self.event('stub', leg)
            self.joints[leg][1].blocked = self.joints[leg][2].blocked = stub[leg]
        self.stub = stub
        return planted

    # ---- kinematics and odometry (feet pinned to the ground) ---------------------
    def update_kinematics(self):
        feet = {}
        for leg in G.LEG_ORDER:
            r, p, k = self.phys_angles(leg)
            try:
                s, kn, f = leg_nodes(r, p, k)
            except (ValueError, ZeroDivisionError):
                self.nodes[leg] = None
                continue
            pts = {'hip': (*G.HIP_POSITIONS[leg], 0.0)}
            for name, node in (('shoulder', s), ('knee', kn), ('foot', f)):
                pts[name] = mount_to_body(leg, node)
            self.nodes[leg] = pts
            feet[leg] = pts['foot']
        planted = {leg for leg, f in feet.items() if f[2] >= GROUND_Z}
        planted = self.terrain_contact(feet, planted)
        self.planted = [leg in planted for leg in G.LEG_ORDER]
        moving = self.walk_blend > 0.05 and self.ramp > 0.99
        self.margin = support_margin([(feet[l][0], feet[l][1]) for l in planted]) if feet else 9.9
        # Accumulates while the body is outside the support polygon, drains slowly while
        # it is inside, so a leg that is never planted keeps tripping it between swings.
        if moving and self.margin < 0.0:
            self.unstable_t = min(2.0, self.unstable_t + 0.02)
        else:
            self.unstable_t = max(0.0, self.unstable_t - 0.01)
        if self.unstable_t > 0.3:
            self.unstable = True
        elif self.unstable_t < 0.1:
            self.unstable = False
        shared = [l for l in planted if l in self.feet_prev]
        if moving and not self.unstable and len(shared) >= 2:
            dx, dy, dth = fit_rigid([self.feet_prev[l] for l in shared], [feet[l] for l in shared])
            dx, dy = dx / 100.0, dy / 100.0                        # cm -> m
            c, s = math.cos(self.yaw), math.sin(self.yaw)
            self.x += dx * c - dy * s
            self.y += dx * s + dy * c
            self.yaw += dth
            dtq = 0.02
            self.speed += (math.hypot(dx, dy) / dtq - self.speed) * 0.2
            self.yaw_rate += (math.degrees(-dth) / dtq - self.yaw_rate) * 0.2
        else:
            self.speed *= 0.9
            self.yaw_rate *= 0.9
        # footprints: remember where a foot touched down
        for leg in G.LEG_ORDER:
            was = leg in self.feet_prev
            if leg in planted and not was and moving:
                fx, fy, _ = feet[leg]
                c, s = math.cos(self.yaw), math.sin(self.yaw)
                self.prints.append((leg, self.x + (fx * c - fy * s) / 100.0,
                                    self.y + (fx * s + fy * c) / 100.0))
        del self.prints[:-80]
        self.feet_prev = {l: feet[l] for l in planted}

    # ---- one physics step --------------------------------------------------------
    def step(self, dt=DT):
        with self.lock:
            self.t += dt
            self.ramp += clamp((1.0 if self.standing else 0.0) - self.ramp, -dt / 3.0, dt / 3.0)
            if self.critical() and self.walking:
                self.walking = 0                      # cutoff: stop walking, hold the stand
            self.walk_blend += clamp((1.0 if self.walking and self.ramp > 0.99 else 0.0)
                                     - self.walk_blend, -dt / 1.0, dt / 1.0)
            if self.walk_blend > 0.0:
                self.tick_t += dt
                while self.tick_t >= STEP_TICK_S:
                    self.tick_t -= STEP_TICK_S
                    self.tick = (self.tick + 1) % GAIT.n
            elif self.tick:
                self.tick, self.tick_t = 0, 0.0
            total_a = 0.0
            targets = [self.leg_targets(leg) for leg in range(4)]
            self.swing = [t[1] for t in targets]
            planted_n = max(1, sum(1 for s in self.swing if not s))
            for leg in range(4):
                tgt, swinging = targets[leg]
                dead = self.deactivated[leg] or self.link_down(leg) or self.aborted[leg] \
                    or not self.homed[leg]
                for j in range(3):
                    jt = self.joints[leg][j]
                    if not dead:
                        jt.target = tgt[j]
                    if j == 2:
                        jt.load = 0.10 if swinging else 0.30 * 3.0 / planted_n
                    elif j == 1:
                        jt.load = 0.06 if swinging else 0.10
                    else:
                        jt.load = 0.04
                    jt.load *= clamp(self.ramp * 2.0, 0.0, 1.0)
                    if j >= 1:
                        jt.load *= self.climb
                    jt.step(dt, self.vbat, not dead)
                    total_a += jt.amps
                    if jt.saturated_s > 0.8 and not self.aborted[leg]:
                        self.event('stall', leg, JOINTS[j])
                        self.aborted[leg] = True
                        self.homed[leg] = 0
                        self.standing = 0
                        self.walking = 0
                        self.event('aborted', leg)
                        jt.saturated_s = 0.0
            self.pack_amps = total_a + self.rail_a * 5.1 / max(self.vbat, 1.0) * 0.9
            self.soc = clamp(self.soc - self.pack_amps * dt / (5.0 * 3600.0), 0.0, 1.0)
            ocv = clamp(3.0 * (3.25 + 0.95 * self.soc ** 0.8), 9.0, 12.6)
            if 'battery_low' in self.faults:
                ocv = min(ocv, 10.3)
            if 'battery_critical' in self.faults:
                ocv = min(ocv, 9.7)
            self.vbat = ocv - self.pack_amps * 0.035
            self.vbat_f += (self.vbat - self.vbat_f) * dt / 1.0
            if self.t >= self.next_odo:
                self.next_odo = self.t + 0.02
                self.update_kinematics()
                self.slow(0.02)

    def slow(self, dt):
        rng, f = self.rng, self.faults
        self.refresh_gait()
        # ---- IMU: lean toward the legs that are down
        sw = self.swing
        roll_t = 1.6 * ((sw[0] + sw[3]) - (sw[1] + sw[2]))      # left legs lift: lean right (+)
        pitch_t = 1.2 * ((sw[2] + sw[3]) - (sw[0] + sw[1]))
        if self.unstable:                                        # tipping toward the missing feet
            down = [not p for p in self.planted]
            roll_t += 12.0 * ((down[0] + down[3]) - (down[1] + down[2])) * -1.0
            pitch_t += 12.0 * ((down[2] + down[3]) - (down[0] + down[1])) * -1.0
        roll_t += self.tilt_roll
        pitch_t += self.tilt_pitch
        self.roll += (roll_t - self.roll) * 0.15
        self.pitch += (pitch_t - self.pitch) * 0.15
        self.imu_roll = round(self.roll + rng.gauss(0, 0.05), 2)
        self.imu_pitch = round(self.pitch - 0.3 + rng.gauss(0, 0.05), 2)
        # ---- GPS
        if 'gps_loss' in f:
            self.gps_fix, self.gps_sats, self.gps_hdop = 0, 0, None
            self.gps_lat = self.gps_lon = None
            self.gps_warm_until = self.t + 8.0
        elif self.t >= self.gps_warm_until:
            err = 6.0 if 'gps_noise' in f else 0.7
            ex, ey = rng.gauss(0, err), rng.gauss(0, err)
            self.gps_fix = 1
            self.gps_sats = int(clamp(round(rng.gauss(4 if 'gps_noise' in f else 10, 1)), 3, 14))
            self.gps_hdop = round(clamp(rng.gauss(4.5 if 'gps_noise' in f else 1.0, 0.2), 0.6, 9), 2)
            self.gps_lat = round(ORIGIN_LAT + (self.y + ey) / M_PER_DEG_LAT, 7)
            self.gps_lon = round(ORIGIN_LON + (self.x + ex) /
                                 (M_PER_DEG_LAT * math.cos(math.radians(ORIGIN_LAT))), 7)
        else:
            self.gps_fix, self.gps_sats, self.gps_hdop = 0, int(self.t), None
        # ---- compass
        noise = rng.gauss(0, 0.6)
        if 'compass_distortion' in f:
            d = wrap180(self.heading - self.compass_true_prev)
            self.compass_acc = (self.compass_acc + d * 0.13) % 360.0
            self.compass_deg = (self.compass_acc + noise) % 360.0
        else:
            self.compass_acc = self.heading
            self.compass_deg = (self.heading + noise) % 360.0
        self.compass_true_prev = self.heading
        # ---- 5 V rail (INA226), Pi
        busy = 1.0 if self.walking else 0.0
        self.rail_a = round(1.3 + 0.9 * busy + (0.5 if self.avoid_enabled else 0)
                            + (0.3 if self.terrain_enabled else 0) + rng.gauss(0, 0.02), 3)
        self.rail_v = round(clamp(5.10 - 0.05 * self.rail_a - (0.6 if self.vbat_f < 9.9 else 0)
                                  + rng.gauss(0, 0.005), 4.0, 5.2), 3)
        heat = 0.8 * busy + 0.3 * (self.avoid_enabled + self.terrain_enabled)
        target_t = 48 + 14 * heat + (28 if 'pi_hot' in f else 0)
        self.cpu_temp += (target_t - self.cpu_temp) * dt / 25.0
        now = 0
        if self.rail_v < 4.75:
            now |= 0x1
        if self.cpu_temp > 80:
            now |= 0x2 | 0x4 | 0x8
        self.throttle = now | (self.throttle & 0xF0000) | (now << 16)
        for leg in range(4):
            self.link_age[leg] = 99999.0 if self.link_down(leg) else clamp(rng.gauss(55, 12), 20, 140)
        if 'encoder_errors' in f and rng.random() < 0.01:
            self.enc_errors[0] += 1
        if self.client_seen is not None and self.walking and not self.nav_mode:
            if time.monotonic() - self.client_seen > 3.0:
                self.walking = 0
        self.perception()
        self.navigate()
        if self.t >= self.trace_next:
            self.trace_next = self.t + 0.04
            self.trace.append(self.sample())
            del self.trace[:-1000]
            if not self.trail or math.hypot(self.x - self.trail[-1][0], self.y - self.trail[-1][1]) > 0.02:
                self.trail.append((round(self.x, 3), round(self.y, 3)))
                del self.trail[:-1500]

    def obstacle_ahead(self, max_m, half_width=0.35):
        best = None
        h = math.radians(self.heading)
        fx, fy = math.sin(h), math.cos(h)
        rx, ry = fy, -fx
        for o in self.obstacles:
            dx, dy = o['x'] - self.x, o['y'] - self.y
            fwd = dx * fx + dy * fy - o['d'] / 2
            lat = dx * rx + dy * ry
            if 0.0 < fwd < max_m and abs(lat) < half_width + o['w'] / 2:
                if best is None or fwd < best[0]:
                    best = (fwd, lat)
        return best

    def terrain_assist(self, tof_up):
        """ToF terrain vision and the gait adjustments it drives: slower stride on rough
        ground, a higher swing before a ledge, and body leveling from the IMU on a slope.
        Runs only with the terrain check on and a terrain patch nearby."""
        tr = self.terrain
        self.lvl_roll += (self.imu_roll - self.lvl_roll) * 0.04
        self.lvl_pitch += (self.imu_pitch + 0.3 - self.lvl_pitch) * 0.04
        if not (self.terrain_enabled and tof_up and tr.patches and tr.near(self.x, self.y, 2.3)):
            self.tv = None
            self.swing_cmd = SWING_HEIGHT
            self.level_dz = (0.0, 0.0, 0.0, 0.0)
            return
        wall = time.perf_counter()
        if self.t >= self.tv_next and (self.speed_mult <= 1.5 or wall - self.tv_wall >= 0.08):
            self.tv_next, self.tv_wall = self.t + 0.25, wall
            _, pts = self.tof_frame(32, 24, noise=True, points=True)
            self.tv = analyze_terrain(pts)
            self.fh_hist.append((self.x, self.y, self.tv['feet'][0], self.tv['feet'][1]))
            del self.fh_hist[:-80]
            rear = [FH_SAFE, FH_SAFE]
            for hx, hy, cl, cr in reversed(self.fh_hist):
                if math.hypot(self.x - hx, self.y - hy) >= 0.8:
                    rear = [cr, cl]                          # RR is the right side, RL the left
                    break
            self.rear_feet = rear
        tv = self.tv
        if tv is None:
            return
        step, slope, rough = tv['step'], tv['slope_deg'], tv['rough_cm']
        state, stride, need = 1, 100, None
        if tv['blocked']:
            state, stride = 4, 0
        elif step and step['dist'] <= 70.0:
            # keep the stride long: a short stride starts every swing right beside the
            # ledge, where no swing height can clear it
            state, stride = 3, 80
            need = clamp(step['delta'] + 5.0, SWING_HEIGHT, MAX_SWING_CM) if step['delta'] > 0 else 7.0
        elif step:
            state, stride = 2, 80
        elif rough > ROUGH_MIN_CM:
            state, stride, need = 2, 75, clamp(5.0 + 1.5 * rough, 6.0, 9.0)
        elif abs(slope) > 10.0:
            state, stride = 3, 60
        elif abs(slope) > 5.0:
            state, stride = 2, 80
        elif tv['unknown']:
            state, stride = 2, 70
        if state > self.terrain_state:
            self.terrain_state = state
        self.terrain_stride = min(self.terrain_stride, stride)
        if not any(self.terrain_legs):
            self.terrain_legs = [tv['feet'][0], tv['feet'][1], self.rear_feet[0], self.rear_feet[1]]
        if need:
            self.swing_cmd, self.swing_hold_pos = need, (self.x, self.y)
        elif math.hypot(self.x - self.swing_hold_pos[0], self.y - self.swing_hold_pos[1]) > 1.05:
            self.swing_cmd = SWING_HEIGHT                 # the rear feet have passed the last ledge
        if 'imu_fail' in self.faults:
            self.level_dz = (0.0, 0.0, 0.0, 0.0)
        else:
            r = math.copysign(max(0.0, abs(self.lvl_roll) - 1.5), self.lvl_roll)
            p = math.copysign(max(0.0, abs(self.lvl_pitch) - 1.5), self.lvl_pitch)
            dz = G.attitude_height_offsets(r, p)
            self.level_dz = tuple(round(dz[l] * 2.0) / 2.0 for l in G.LEG_ORDER)

    def perception(self):
        tof_up = 'tof_fail' not in self.faults
        self.terrain_available = 1 if tof_up else 0
        if self.terrain_enabled and tof_up:
            hit = self.obstacle_ahead(0.9, 0.25)
            legs = [0, 0, 0, 0]
            if hit is None:
                self.terrain_state, self.terrain_stride, self.terrain_side = 1, 100, 0
            else:
                dist, lat = hit
                self.terrain_side = 2 if lat > 0.05 else 1 if lat < -0.05 else 3
                if dist < 0.15:
                    self.terrain_state, self.terrain_stride, legs = 4, 0, [6, 6, 0, 0]
                elif dist < 0.45:
                    self.terrain_state, self.terrain_stride, legs = 3, 50, [5, 5, 0, 0]
                else:
                    self.terrain_state, self.terrain_stride, legs = 2, 70, [1, 1, 0, 0]
            self.terrain_legs = legs
        else:
            self.terrain_state, self.terrain_stride, self.terrain_side = 0, 100, 0
            self.terrain_legs = [0, 0, 0, 0]
            if not tof_up:
                self.terrain_enabled = 0
        self.terrain_assist(tof_up)
        cam_up = 'camera_fail' not in self.faults
        if self.avoid_enabled and cam_up:
            self.vision_ms = round(380 + self.rng.gauss(0, 25))
            hit = self.obstacle_ahead(1.4, 0.35)
            if hit is None:
                if self.avoid_state in (2, 4, 5):
                    self.avoid_state, self.avoid_hold_until = 3, self.t + 2.0
                    self.avoid_steer, self.avoid_stride = 0, 70
                elif self.avoid_state == 3 and self.t >= self.avoid_hold_until:
                    self.avoid_state, self.avoid_steer, self.avoid_stride = 1, 0, 100
                elif self.avoid_state == 0:
                    self.avoid_state, self.avoid_steer, self.avoid_stride = 1, 0, 100
            else:
                dist, lat = hit
                side = -1 if lat > 0 else 1
                if dist < 0.25:
                    self.avoid_state, self.avoid_steer, self.avoid_stride = 4, 0, 0
                else:
                    self.avoid_state, self.avoid_steer, self.avoid_stride = 2, 35 * side, 60
        else:
            self.vision_ms = None
            if not cam_up:
                self.avoid_enabled = 0
            self.avoid_state, self.avoid_steer, self.avoid_stride = 0, 0, 100
        self.avoid_available = 1 if cam_up else 0

    def navigate(self):
        if not self.nav_mode or self.wp_index >= len(self.waypoints):
            self.wp_dist = None
            if self.nav_mode and self.waypoints:
                self.direction = 0
            return
        if self.gps_lat is None:
            self.wp_dist = None
            return
        lat, lon = self.waypoints[self.wp_index]
        dy = (lat - self.gps_lat) * M_PER_DEG_LAT
        dx = (lon - self.gps_lon) * M_PER_DEG_LAT * math.cos(math.radians(ORIGIN_LAT))
        self.wp_dist = round(math.hypot(dx, dy), 1)
        if self.wp_dist < 1.0:
            self.wp_index += 1
            return
        if self.nav_paused or not self.walking:
            return
        bearing = math.degrees(math.atan2(dx, dy)) % 360.0
        self.direction = int(clamp(wrap180(bearing - self.compass_deg) * 1.2, -90, 90))

    # ---- reports ---------------------------------------------------------------
    def health_mask(self):
        down = {'imu': 'imu_fail', 'gps': 'gps_loss', 'compass': 'compass_fail',
                'power': 'power_fail', 'camera': 'camera_fail', 'audio': 'audio_fail',
                'tof': 'tof_fail'}
        return sum(1 << i for i, n in enumerate(HEALTH) if down[n] not in self.faults)

    def currents(self):
        out = []
        for leg in range(4):
            for j in range(3):
                if self.link_down(leg):
                    out += [-1, -1]
                    continue
                ma = int(self.joints[leg][j].amps * 1000)
                out += [ma, 0] if self.joints[leg][j].duty >= 0 else [0, ma]
        return out

    def leg_diag(self):
        out = []
        for leg in range(4):
            if self.link_down(leg):
                out.append({'age_ms': None, 'fw': None, 'pose': None, 'track_err': None,
                            'enc_errors': None})
                continue
            js = self.joints[leg]
            out.append({'age_ms': int(self.link_age[leg]), 'fw': PICO_FW,
                        'pose': [round(j.angle, 1) for j in js],
                        'track_err': [round(j.target - j.angle, 1) for j in js],
                        'enc_errors': self.enc_errors[leg]})
        return out

    def status(self):
        with self.lock:
            g = {'fix': self.gps_fix, 'sats': self.gps_sats, 'lat': self.gps_lat,
                 'lon': self.gps_lon,
                 'heading': None if 'compass_fail' in self.faults else round(self.compass_deg, 1)}
            power_ok = 'power_fail' not in self.faults
            imu_ok = 'imu_fail' not in self.faults
            return {
                'homed': list(self.homed), 'standing': self.standing, 'walking': self.walking,
                'deactivated': list(self.deactivated),
                'avoid_available': self.avoid_available, 'avoid_enabled': self.avoid_enabled,
                'avoid_state': self.avoid_state, 'avoid_steer': self.avoid_steer,
                'avoid_stride': self.avoid_stride,
                'wp_index': self.wp_index, 'wp_total': len(self.waypoints),
                'nav_mode': self.nav_mode, 'nav_paused': self.nav_paused,
                'health': self.health_mask(), 'currents': self.currents(), 'gps': g,
                'power': {'valid': 1 if power_ok else 0,
                          'amps': self.rail_a if power_ok else None,
                          'volts': self.rail_v if power_ok else None},
                'pack_volts': round(self.vbat_f, 2),
                'imu': {'valid': 1 if imu_ok else 0,
                        'roll': self.imu_roll if imu_ok else None,
                        'pitch': self.imu_pitch if imu_ok else None},
                'pico_fw_expected': PICO_FW, 'legs_diag': self.leg_diag(),
                'wp_dist_m': self.wp_dist, 'hdop': self.gps_hdop, 'vision_ms': self.vision_ms,
                'cpu_temp_c': round(self.cpu_temp, 1), 'throttle_flags': self.throttle,
                'manual_hold': self.manual_hold, 'reidentifying': 0,
                'client_age_s': None if self.client_seen is None
                else round(time.monotonic() - self.client_seen, 2),
                'terrain_available': self.terrain_available, 'terrain_enabled': self.terrain_enabled,
                'terrain_state': self.terrain_state, 'terrain_stride': self.terrain_stride,
                'terrain_side': self.terrain_side, 'terrain_legs': list(self.terrain_legs),
                'events': list(self.events),
            }

    def api_state(self):
        s = self.status()
        with self.lock:
            mask = s['health']
            health = {n: bool((mask >> i) & 1) for i, n in enumerate(HEALTH)}
            cur, diag = s['currents'], s['legs_diag']
            ma = lambda v: None if v is None or v < 0 else v
            legs = []
            for i, name in enumerate(LEG_NAMES):
                legs.append({
                    'name': name, 'index': i, 'homed': s['homed'][i] == 1,
                    'deactivated': s['deactivated'][i] == 1,
                    'currents_ma': {jn: {'right': ma(cur[i * 6 + j * 2]),
                                         'left': ma(cur[i * 6 + j * 2 + 1])}
                                    for j, jn in enumerate(JOINTS)},
                    'link_age_ms': diag[i]['age_ms'], 'firmware': diag[i]['fw'],
                    'firmware_ok': (diag[i]['fw'] == PICO_FW) if diag[i]['fw'] is not None else None,
                    'angles_deg': dict(zip(JOINTS, diag[i]['pose'])) if diag[i]['pose'] else None,
                    'tracking_error_deg': dict(zip(JOINTS, diag[i]['track_err']))
                    if diag[i]['track_err'] else None,
                    'encoder_errors': diag[i]['enc_errors'],
                })
            g, p = s['gps'], s['power']
            hd = g['heading']
            amps, volts = p['amps'], p['volts']
            wp_total, wp_index = s['wp_total'], s['wp_index']
            frame_age = 0.2 if 'camera_fail' not in self.faults else None
            fl = s['throttle_flags']
            return {
                'meta': {'schema': 1, 'time_unix': round(time.time(), 3), 'uptime_s': round(self.t, 1)},
                'robot': {'all_homed': all(v == 1 for v in s['homed']),
                          'standing': s['standing'] == 1, 'walking': s['walking'] == 1,
                          'steering_deg': self.direction, 'manual_hold': s['manual_hold'] == 1,
                          'reidentifying': False, 'client_age_s': s['client_age_s']},
                'legs': legs,
                'health': {'ok': all(health.values()),
                           'offline': [n for n, up in health.items() if not up],
                           'subsystems': health, 'mask': mask},
                'gps': {'fix': g['fix'] == 1 and g['lat'] is not None, 'satellites': g['sats'],
                        'lat': g['lat'], 'lon': g['lon'], 'heading_deg': hd,
                        'compass_point': COMPASS_POINTS[int(round(hd / 45)) % 8] if hd is not None else None,
                        'hdop': s['hdop']},
                'imu': {'valid': bool(s['imu']['valid']), 'roll_deg': s['imu']['roll'],
                        'pitch_deg': s['imu']['pitch']},
                'tof': {'valid': health['tof'], 'view_available': health['tof'] and Image is not None,
                        'view_path': '/tof_feed', 'viewers': 0, 'max_viewers': 2},
                'pico_firmware_expected': PICO_FW,
                'power': {'valid': bool(p['valid']), 'rail_5v_amps': amps, 'rail_5v_volts': volts,
                          'rail_5v_watts': round(amps * volts, 3) if amps is not None else None,
                          'pack_volts': s['pack_volts']},
                'navigation': {'autonomous': s['nav_mode'] == 1, 'paused': s['nav_paused'] == 1,
                               'waypoint_index': wp_index, 'waypoint_total': wp_total,
                               'route_complete': wp_total > 0 and wp_index >= wp_total,
                               'distance_to_waypoint_m': s['wp_dist_m'],
                               'waypoints': [{'lat': w[0], 'lon': w[1]} for w in self.waypoints]},
                'avoidance': {'available': s['avoid_available'] == 1, 'enabled': s['avoid_enabled'] == 1,
                              'state': AVOID_NAMES[s['avoid_state']], 'state_code': s['avoid_state'],
                              'steer_deg': s['avoid_steer'], 'stride_pct': s['avoid_stride'],
                              'inference_ms': s['vision_ms']},
                'terrain': {'available': s['terrain_available'] == 1, 'enabled': s['terrain_enabled'] == 1,
                            'state': TERRAIN_NAMES[s['terrain_state']], 'state_code': s['terrain_state'],
                            'stride_pct': s['terrain_stride'],
                            'blocked_side': SIDE_NAMES[s['terrain_side']],
                            'footholds': {LEG_NAMES[i]: FOOTHOLDS[c] for i, c in enumerate(s['terrain_legs'])},
                            'depth_view': {'available': health['tof'] and Image is not None,
                                           'path': '/tof_feed', 'max_fps': 5.0, 'range_cm': 200.0,
                                           'viewers': 0, 'max_viewers': 2}},
                'pi': {'cpu_temp_c': s['cpu_temp_c'], 'throttle_flags': fl,
                       'under_voltage_now': bool(fl & 0x1), 'freq_capped_now': bool(fl & 0x2),
                       'throttled_now': bool(fl & 0x4), 'soft_temp_limit_now': bool(fl & 0x8),
                       'under_voltage_since_boot': bool(fl & 0x10000),
                       'freq_capped_since_boot': bool(fl & 0x20000),
                       'throttled_since_boot': bool(fl & 0x40000),
                       'soft_temp_limit_since_boot': bool(fl & 0x80000)},
                'events': s['events'],
                'camera': {'frame_age_s': frame_age, 'live': frame_age is not None},
            }

    def sample(self):
        hit = self.obstacle_ahead(3.0, 0.2)
        gps_err = None
        if self.gps_lat is not None:
            ey = (self.gps_lat - ORIGIN_LAT) * M_PER_DEG_LAT - self.y
            ex = (self.gps_lon - ORIGIN_LON) * M_PER_DEG_LAT * math.cos(math.radians(ORIGIN_LAT)) - self.x
            gps_err = round(math.hypot(ex, ey), 2)
        return {
            't': round(self.t, 3),
            'sp': [[round(j.target, 2) for j in leg] for leg in self.joints],
            'pos': [[round(j.angle, 2) for j in leg] for leg in self.joints],
            'duty': [[round(j.duty, 3) for j in leg] for leg in self.joints],
            'amps': [[round(j.amps, 3) for j in leg] for leg in self.joints],
            'vbat': round(self.vbat, 3), 'pack_a': round(self.pack_amps, 2),
            'rail_v': self.rail_v, 'rail_a': self.rail_a,
            'roll': self.imu_roll, 'pitch': self.imu_pitch,
            'heading_true': round(self.heading, 1), 'compass': round(self.compass_deg, 1),
            'gps_err_m': gps_err, 'x': round(self.x, 2), 'y': round(self.y, 2),
            'speed': round(self.speed, 3),
            'tof_cm': round(hit[0] * 100, 1) if hit else None,
            'soc': round(self.soc, 4), 'cpu_c': round(self.cpu_temp, 1),
        }

    def viz(self):
        """Everything the visual simulator draws, in one document."""
        with self.lock:
            legs = []
            for leg in G.LEG_ORDER:
                nodes = self.nodes[leg]
                js = self.joints[leg]
                legs.append({
                    'name': LEG_NAMES[leg],
                    'nodes': {k: [round(c, 2) for c in v] for k, v in nodes.items()} if nodes else None,
                    'planted': self.planted[leg], 'swing': self.swing[leg],
                    'aborted': self.aborted[leg], 'homed': self.homed[leg] == 1,
                    'stub': self.stub[leg], 'stubs': self.stub_count[leg],
                    'link_down': self.link_down(leg),
                    'joints': [{
                        'name': JOINTS[j], 'angle': round(js[j].angle, 1),
                        'phys': round(self.phys_angles(leg)[j], 1),
                        'target': round(js[j].target, 1), 'duty': round(js[j].duty, 3),
                        'amps': round(js[j].amps, 2), 'rev': self.rev_flag[leg][j],
                        'mount': self.mount_rev[leg][j],
                        'wrong': self.rev_flag[leg][j] != self.mount_rev[leg][j],
                        'sat_s': round(js[j].saturated_s, 2), 'jammed': js[j].jammed,
                    } for j in range(3)],
                })
            return {
                't': round(self.t, 2), 'x': self.x, 'y': self.y, 'heading': self.heading,
                'speed_cm_s': round(self.speed * 100, 1), 'yaw_rate': round(self.yaw_rate, 1),
                'roll': self.imu_roll, 'pitch': self.imu_pitch,
                'tick': self.tick, 'gait_steps': GAIT.n, 'walk_blend': round(self.walk_blend, 2),
                'ramp': round(self.ramp, 2), 'margin_cm': round(self.margin, 1),
                'unstable': self.unstable, 'standing': self.standing, 'walking': self.walking,
                'direction': self.direction, 'stand_height': STAND_HEIGHT,
                'body_len': G.BODY_LENGTH_CM, 'body_wid': G.BODY_WIDTH_CM,
                'legs': legs, 'trail': self.trail[-400:],
                'prints': [[LEG_NAMES[l], round(x, 3), round(y, 3)] for l, x, y in self.prints],
                'obstacles': self.obstacles,
                'waypoints': self.local_waypoints(), 'wp_index': self.wp_index,
                'vbat': round(self.vbat_f, 2), 'soc': round(self.soc, 3),
                'pack_a': round(self.pack_amps, 1), 'rail_v': self.rail_v, 'rail_a': self.rail_a,
                'gps': {'fix': self.gps_fix, 'sats': self.gps_sats, 'hdop': self.gps_hdop},
                'compass': round(self.compass_deg, 1), 'cpu_c': round(self.cpu_temp, 1),
                'health': {n: bool((self.health_mask() >> i) & 1) for i, n in enumerate(HEALTH)},
                'avoid': {'state': AVOID_NAMES[self.avoid_state], 'steer': self.avoid_steer,
                          'stride': self.avoid_stride, 'enabled': self.avoid_enabled},
                'terrain': {'state': TERRAIN_NAMES[self.terrain_state], 'stride': self.terrain_stride,
                            'enabled': self.terrain_enabled,
                            'footholds': [FOOTHOLDS[c] for c in self.terrain_legs]},
                'faults': sorted(self.faults), 'events': self.events[:6],
                'speed_mult': self.speed_mult, 'nav_mode': self.nav_mode,
                'manual_hold': self.manual_hold,
                'body_z': round(self.body_z, 2), 'slope_a': round(self.slope_a, 4),
                'slope_c': round(self.slope_c, 4), 'tilt_roll': round(self.tilt_roll, 1),
                'tilt_pitch': round(self.tilt_pitch, 1), 'ground_cm': round(self.ground_cm, 1),
                'terrain_ver': self.terrain.version, 'terrain_active': bool(self.terrain.patches),
                'tof_terrain': self.terrain_view(),
            }

    def terrain_view(self):
        """What the ToF terrain check sees and decided, for the page."""
        tv = self.tv
        near = self.terrain.patches and self.terrain.near(self.x, self.y, 2.3)
        out = {'assist': bool(self.terrain_enabled), 'near': bool(near),
               'swing_cm': round(self.swing_cmd, 1), 'level_dz': list(self.level_dz),
               'gait_swing_cm': round(self.gait_swing, 1), 'profile': None, 'truth': None,
               'slope_deg': None, 'rough_cm': None, 'step': None, 'blocked': False,
               'feet': [FOOTHOLDS[c] for c in self.terrain_legs]}
        if near:
            h = math.radians(self.heading)
            fx, fy = math.sin(h), math.cos(h)
            base = self.terrain.height_cm(self.x, self.y)
            out['truth'] = [[10.0 * k + 15.0,
                             round(self.terrain.height_cm(self.x + fx * (0.1 * k + 0.15),
                                                          self.y + fy * (0.1 * k + 0.15)) - base, 1)]
                            for k in range(9)]
        if tv:
            out.update(profile=tv['profile'], slope_deg=tv['slope_deg'], rough_cm=tv['rough_cm'],
                       step=tv['step'], blocked=tv['blocked'])
        return out

    def local_waypoints(self):
        cos_lat = math.cos(math.radians(ORIGIN_LAT))
        return [[(w[1] - ORIGIN_LON) * M_PER_DEG_LAT * cos_lat, (w[0] - ORIGIN_LAT) * M_PER_DEG_LAT]
                for w in self.waypoints]

    # ---- images ----------------------------------------------------------------
    def tof_size(self):
        """Depth image size for the page and the feed: ray marching over a terrain
        patch costs more, so the picture is smaller there."""
        return (48, 36) if self.terrain.patches and self.terrain.near(self.x, self.y, 2.3) else (80, 60)

    def tof_frame(self, w=80, h=60, noise=False, points=False):
        """Depth image, cm: ray-cast over the floor, the terrain height field and the
        boxes. Camera at the body, 20 cm over the ground under it, pitched 30 deg down
        (plus the body's own tilt), 70 x 55 deg field of view. With points=True also
        returns (forward cm, lateral cm, height cm over the ground under the body)."""
        with self.lock:
            hh = math.radians(self.heading)
            boxes = list(self.obstacles)
            bx, by = self.x, self.y
            terr = self.terrain if self.terrain.patches and self.terrain.near(bx, by, 2.3) else None
            tilt = self.tilt_pitch if terr else 0.0
            key = (w, h, round(bx, 2), round(by, 2), round(self.heading, 0), self.terrain.version,
                   len(boxes))
            cached = None if (noise or points or terr is None) else self.tof_cache.get(key)
        if cached and time.monotonic() - cached[0] < 0.15:
            return cached[1]
        cam_h, pitch = 0.20, math.radians(30.0 - tilt)
        gz = terr.height_cm(bx, by) / 100.0 if terr else 0.0
        hfov, vfov = math.radians(70.0), math.radians(55.0)
        fx, fy = math.sin(hh), math.cos(hh)
        rx, ry = fy, -fx
        rows, pts = [], []
        rng = self.tof_rng
        if terr is not None:
            boxes = [dict(o, z0=terr.height_cm(o['x'], o['y']) / 100.0) for o in boxes]
        for r in range(h):
            row = []
            elev = pitch - (r / (h - 1) - 0.5) * vfov
            for c in range(w):
                az = (c / (w - 1) - 0.5) * hfov
                horiz = math.cos(elev)
                dxl, dyl, dzl = math.cos(az) * horiz, math.sin(az) * horiz, -math.sin(elev)
                dx, dy, dz = fx * dxl + rx * dyl, fy * dxl + ry * dyl, dzl
                if terr is None:
                    best = cam_h / -dz if dz < -1e-6 else 1e9
                else:
                    best = ray_march(terr, bx, by, gz + cam_h, dx, dy, dz)
                for o in boxes:
                    t = ray_box(bx, by, gz + cam_h, dx, dy, dz, o)
                    if t is not None and t < best:
                        best = t
                if noise and best < 2.0:
                    best *= 1.0 + rng.gauss(0.0, 0.006)
                row.append(round(best * 100.0) if best < 2.0 else 0)
                if points and best < 2.0:
                    pts.append(((dx * fx + dy * fy) * best * 100.0, (dx * rx + dy * ry) * best * 100.0,
                                (cam_h + dz * best) * 100.0))
            rows.append(row)
        if terr is not None and not (noise or points):
            with self.lock:
                if len(self.tof_cache) > 8:
                    self.tof_cache.clear()
                self.tof_cache[key] = (time.monotonic(), rows)
        return (rows, pts) if points else rows

    def tof_jpeg(self):
        if Image is None:
            return None
        depth = self.tof_frame(*self.tof_size())
        h, w = len(depth), len(depth[0])
        img = Image.new('RGB', (w, h))
        px = img.load()
        for r in range(h):
            for c in range(w):
                px[c, r] = depth_color(depth[r][c])
        img = img.resize((480, 360), Image.NEAREST)
        buf = io.BytesIO()
        img.save(buf, 'JPEG', quality=80)
        return buf.getvalue()

    def camera_jpeg(self):
        if Image is None:
            return None
        W, H = 480, 300
        img = Image.new('RGB', (W, H), (110, 150, 200))
        d = ImageDraw.Draw(img)
        d.rectangle([0, int(H * 0.45), W, H], fill=(96, 112, 70))
        with self.lock:
            hh = math.radians(self.heading)
            fx, fy = math.sin(hh), math.cos(hh)
            rx, ry = fy, -fx
            obs, bx, by = list(self.obstacles), self.x, self.y
            state, on, t = self.avoid_state, self.avoid_enabled, self.t
        for o in obs:
            dx, dy = o['x'] - bx, o['y'] - by
            fwd, lat = dx * fx + dy * fy, dx * rx + dy * ry
            if fwd < 0.15:
                continue
            cx = W / 2 + lat / fwd * W * 0.72
            wpx = o['w'] / fwd * W * 0.72
            top = H * 0.45 + (0.20 - o['h']) / fwd * H * 0.8
            bot = H * 0.45 + 0.20 / fwd * H * 0.8
            d.rectangle([cx - wpx / 2, top, cx + wpx / 2, bot], fill=(150, 70, 50))
        if on:
            for i in range(9):
                x0 = i * W / 9
                d.rectangle([x0, H * 0.5, x0 + W / 9, H * 0.95],
                            outline=(255, 40, 40) if state == 4 else (0, 200, 0), width=2)
            d.text((10, 10), AVOID_NAMES[state].upper(), fill=(255, 255, 0))
        d.text((10, H - 16), 'APEX SIM  t=%.0fs' % t, fill=(255, 255, 255))
        buf = io.BytesIO()
        img.save(buf, 'JPEG', quality=75)
        return buf.getvalue()


def ray_box(ox, oy, oz, dx, dy, dz, o):
    z0 = o.get('z0', 0.0)
    lo = (o['x'] - o['w'] / 2, o['y'] - o['d'] / 2, z0)
    hi = (o['x'] + o['w'] / 2, o['y'] + o['d'] / 2, z0 + o['h'])
    t0, t1 = 0.0, 1e9
    for p, d, a, b in ((ox, dx, lo[0], hi[0]), (oy, dy, lo[1], hi[1]), (oz, dz, lo[2], hi[2])):
        if abs(d) < 1e-9:
            if p < a or p > b:
                return None
            continue
        ta, tb = (a - p) / d, (b - p) / d
        if ta > tb:
            ta, tb = tb, ta
        t0, t1 = max(t0, ta), min(t1, tb)
        if t0 > t1:
            return None
    return t0 if t0 > 0 else None


def depth_color(cm):
    """tof_preview.py scale: red near, orange, green, blue, violet far, black none."""
    if cm <= 0:
        return (0, 0, 0)
    f = clamp(cm / 200.0, 0.0, 1.0)
    stops = [(1.0, 0.0, 0.0), (1.0, 0.6, 0.0), (0.1, 0.8, 0.2), (0.1, 0.4, 1.0), (0.6, 0.2, 0.9)]
    pos = f * (len(stops) - 1)
    i = min(int(pos), len(stops) - 2)
    u = pos - i
    a, b = stops[i], stops[i + 1]
    return tuple(int(255 * (a[k] + (b[k] - a[k]) * u)) for k in range(3))


# =============================================================================
# HTTP
# =============================================================================

UI_FILE = os.path.join(HERE, 'sim_ui.html')


class Handler(BaseHTTPRequestHandler):
    robot = None
    protocol_version = 'HTTP/1.1'

    def log_message(self, *a):
        pass

    def _send(self, code, body, ctype='application/json'):
        if not isinstance(body, (bytes, bytearray)):
            body = (json.dumps(body) + '\n').encode() if ctype == 'application/json' else str(body).encode()
        self.send_response(code)
        self.send_header('Content-Type', ctype)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(body)

    def _form(self):
        n = int(self.headers.get('Content-Length') or 0)
        raw = self.rfile.read(n) if n else b''
        if 'json' in self.headers.get('Content-Type', ''):
            try:
                return json.loads(raw.decode() or '{}')
            except ValueError:
                return {}
        return {k: v[0] for k, v in urllib.parse.parse_qs(raw.decode()).items()}

    def _heartbeat(self):
        self.robot.client_seen = time.monotonic()

    def _leg(self, form):
        try:
            leg = int(form.get('leg', -1))
        except (TypeError, ValueError):
            leg = -1
        return leg if leg in (0, 1, 2, 3) else None

    def _result(self, ok_err):
        ok, err = ok_err
        return self._send(200 if ok else 409, {'ok': ok, **({'error': err} if err else {})})

    def do_GET(self):
        r = self.robot
        parts = urllib.parse.urlsplit(self.path)
        path, q = parts.path, urllib.parse.parse_qs(parts.query)
        if path == '/status':
            self._heartbeat()
            return self._send(200, r.status())
        if path == '/api/state':
            self._heartbeat()
            return self._send(200, r.api_state())
        if path == '/waypoints':
            return self._send(200, {'waypoints': r.waypoints})
        if path in ('/video_feed', '/tof_feed'):
            return self._stream(path)
        if path in ('/sim', '/sim/'):
            try:
                with open(UI_FILE, 'rb') as f:
                    return self._send(200, f.read(), 'text/html; charset=utf-8')
            except OSError:
                return self._send(500, 'sim_ui.html is missing next to apex_sim.py\n', 'text/plain')
        if path == '/sim/viz':
            return self._send(200, r.viz())
        if path == '/sim/tof':
            w, h = r.tof_size()
            return self._send(200, {'w': w, 'h': h,
                                    'cm': [v for row in r.tof_frame(w, h) for v in row]
                                    if 'tof_fail' not in r.faults else None})
        if path == '/sim/scope':
            n = int((q.get('n') or ['300'])[0])
            with r.lock:
                return self._send(200, {'samples': r.trace[-n:]})
        if path == '/sim/terrain':
            with r.lock:
                return self._send(200, r.terrain.dump())
        if path == '/sim/faults':
            with r.lock:
                return self._send(200, {'all': FAULTS, 'active': {k: True for k in r.faults}})
        if path == '/':
            return self._send(200, '<meta charset=utf-8><title>APEX simulator</title>'
                              '<p>APEX simulator. <a href="/sim">Open the visual simulator</a></p>',
                              'text/html; charset=utf-8')
        self._send(404, {'ok': False, 'error': 'not found'})

    def _stream(self, path):
        r = self.robot
        if Image is None:
            return self._send(503, 'Pillow is not installed, no image feed.\n', 'text/plain')
        if path == '/tof_feed' and 'tof_fail' in r.faults:
            return self._send(503, 'ToF camera not running on the Pi.\n', 'text/plain')
        if path == '/video_feed' and 'camera_fail' in r.faults:
            return self._send(503, 'Camera offline.\n', 'text/plain')
        grab = r.tof_jpeg if path == '/tof_feed' else r.camera_jpeg
        period = 0.2 if path == '/tof_feed' else 0.1
        self.send_response(200)
        self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        try:
            while True:
                jpg = grab()
                self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '
                                 + str(len(jpg)).encode() + b'\r\n\r\n' + jpg + b'\r\n')
                self.wfile.flush()
                time.sleep(period)
        except (OSError, ValueError):
            pass
        self.close_connection = True

    def do_POST(self):
        r = self.robot
        path = urllib.parse.urlsplit(self.path).path
        form = self._form()
        if path == '/set_direction':
            self._heartbeat()
            try:
                r.direction = int(clamp(int(float(form.get('angle', 0))), -90, 90))
            except ValueError:
                pass
            return self._send(200, 'OK', 'text/plain')
        if path == '/toggle_nav':
            if not r.nav_mode and not r.waypoints:
                return self._send(409, {'ok': False, 'nav_mode': False,
                                        'error': 'Add at least one waypoint before NAV MODE.'})
            r.nav_control('stop' if r.nav_mode else 'start')
            return self._send(200, {'ok': True, 'nav_mode': bool(r.nav_mode)})
        if path == '/toggle_avoid':
            if not r.avoid_available:
                return self._send(409, {'ok': False, 'avoid_mode': False,
                                        'error': 'Vision model not loaded on the Pi.'})
            r.avoid_enabled = 0 if r.avoid_enabled else 1
            return self._send(200, {'ok': True, 'avoid_mode': bool(r.avoid_enabled)})
        if path == '/toggle_terrain':
            if not r.terrain_available:
                return self._send(409, {'ok': False, 'terrain_mode': False,
                                        'error': 'ToF camera not running on the Pi.'})
            r.terrain_enabled = 0 if r.terrain_enabled else 1
            return self._send(200, {'ok': True, 'terrain_mode': bool(r.terrain_enabled)})
        if path in ('/home_leg', '/deactivate_leg', '/reactivate_leg'):
            leg = self._leg(form)
            if leg is None:
                return self._send(400, {'ok': False, 'error': 'bad leg id'})
            if path == '/home_leg':
                return self._result(r.home_leg(leg))
            r.deactivated[leg] = 1 if path == '/deactivate_leg' else 0
            return self._send(200, {'ok': True})
        if path == '/stand':
            return self._result(r.stand())
        if path == '/go':
            return self._result(r.go())
        if path == '/stop':
            r.stop()
            return self._send(200, {'ok': True})
        if path == '/manual_hold':
            r.manual_hold = 1 if str(form.get('on', '0')) in ('1', 'true') else 0
            return self._send(200, {'ok': True, 'manual_hold': bool(r.manual_hold)})
        if path == '/reidentify':
            return self._send(200, {'ok': True})
        if path == '/set_waypoints':
            clean = []
            for pair in (form.get('waypoints') or []) if isinstance(form, dict) else []:
                try:
                    lat, lon = float(pair[0]), float(pair[1])
                except (TypeError, ValueError, IndexError):
                    return self._send(400, {'ok': False, 'error':
                                            'Every point needs a numeric latitude and longitude.'})
                if not (-90 <= lat <= 90 and -180 <= lon <= 180):
                    return self._send(400, {'ok': False, 'error':
                                            '(%s, %s) is outside valid latitude/longitude range.' % (lat, lon)})
                clean.append([lat, lon])
            r.set_waypoints(clean)
            return self._send(200, {'ok': True, 'count': len(clean)})
        if path == '/nav_control':
            action = form.get('action', '')
            if action not in ('start', 'pause', 'stop'):
                return self._send(400, {'ok': False, 'error': 'action must be start, pause or stop'})
            if action == 'start' and not r.waypoints:
                return self._send(409, {'ok': False, 'error':
                                        'No route loaded. Add a waypoint and Send route first.'})
            r.nav_control(action)
            return self._send(200, {'ok': True, 'action': action})
        # ---- simulator-only
        if path == '/sim/fault':
            ok = r.set_fault(form.get('name', ''), str(form.get('on', '1')) in ('1', 'true'))
            return self._send(200 if ok else 400, {'ok': ok})
        if path == '/sim/reset':
            r.reset()
            return self._send(200, {'ok': True})
        if path == '/sim/flag':
            leg = self._leg(form)
            try:
                joint = int(form.get('joint', -1))
            except ValueError:
                joint = -1
            if leg is None or joint not in (0, 1, 2):
                return self._send(400, {'ok': False, 'error': 'need leg 0-3 and joint 0-2'})
            r.set_flag(leg, joint, str(form.get('rev', '0')) in ('1', 'true'),
                       mount=str(form.get('mount', '0')) in ('1', 'true'))
            return self._send(200, {'ok': True})
        if path == '/sim/battery':
            try:
                with r.lock:
                    r.soc = clamp(float(form.get('soc', 1.0)), 0.0, 1.0)
                    r.vbat_f = r.vbat = 3.0 * (3.25 + 0.95 * r.soc ** 0.8)
            except ValueError:
                pass
            return self._send(200, {'ok': True})
        if path == '/sim/speed':
            try:
                r.speed_mult = clamp(float(form.get('x', 1)), 0.1, 20.0)
            except ValueError:
                pass
            return self._send(200, {'ok': True, 'speed': r.speed_mult})
        if path == '/sim/terrain':
            name = str(form.get('preset', 'clear'))
            with r.lock:
                if name in ('clear', 'flat', ''):
                    r.terrain.clear()
                else:
                    hd = r.heading
                    fx, fy = math.sin(math.radians(hd)), math.cos(math.radians(hd))
                    start = float(form.get('start', 1.0))
                    ok = r.terrain.build_preset(name, r.x + fx * start, r.y + fy * start, hd,
                                                int(float(form.get('seed', 1))))
                    if not ok:
                        return self._send(400, {'ok': False, 'error': 'unknown preset'})
            return self._send(200, {'ok': True, 'ver': r.terrain.version})
        if path == '/sim/obstacle':
            with r.lock:
                if form.get('clear'):
                    r.obstacles = []
                else:
                    try:
                        r.obstacles.append({k: float(form[k]) for k in ('x', 'y', 'w', 'd', 'h')})
                    except (KeyError, ValueError):
                        return self._send(400, {'ok': False, 'error': 'need x, y, w, d, h'})
            return self._send(200, {'ok': True})
        self._send(404, {'ok': False, 'error': 'not found'})


class Server(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def run_physics(robot, stop):
    """Real-time loop: DT-sized steps paced to the wall clock, times speed_mult."""
    last = time.monotonic()
    owed = 0.0
    while not stop.is_set():
        now = time.monotonic()
        owed += min(0.25, now - last) * robot.speed_mult
        last = now
        steps = int(owed / DT)
        if steps:
            owed -= steps * DT
            t0 = time.monotonic()
            for _ in range(steps):
                robot.step(DT)
                if time.monotonic() - t0 > 0.2:        # cannot keep up: drop the backlog
                    owed = 0.0
                    break
        time.sleep(0.005)


def serve(host='0.0.0.0', port=5000, robot=None, extra_ports=(80,)):
    robot = robot or Robot()
    Handler.robot = robot
    stop = threading.Event()
    threading.Thread(target=run_physics, args=(robot, stop), daemon=True).start()
    servers = []
    for p in (port,) + tuple(extra_ports):
        try:
            s = Server((host, p), Handler)
        except OSError as e:
            if p == port:
                raise
            print('[sim] not also serving on port %d: %s' % (p, e))
            continue
        threading.Thread(target=s.serve_forever, daemon=True).start()
        servers.append(s)
        print('[sim] APEX simulator on http://%s:%d' % ('127.0.0.1' if host == '0.0.0.0' else host, p))
    return robot, servers, stop


# =============================================================================
# Self-test: drive every subsystem through the HTTP API
# =============================================================================

def selftest(verbose=True):
    import urllib.request
    robot = Robot(seed=3)
    Handler.robot = robot
    srv = Server(('127.0.0.1', 0), Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    base = 'http://127.0.0.1:%d' % srv.server_address[1]
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    results = []

    def get(path):
        with opener.open(base + path, timeout=10) as r:
            return json.loads(r.read().decode())

    def post(path, form=None, body=None):
        data, hdr = b'', {}
        if form:
            data = urllib.parse.urlencode(form).encode()
            hdr['Content-Type'] = 'application/x-www-form-urlencoded'
        elif body is not None:
            data = json.dumps(body).encode()
            hdr['Content-Type'] = 'application/json'
        req = urllib.request.Request(base + path, data=data, headers=hdr, method='POST')
        try:
            with opener.open(req, timeout=10) as r:
                raw = r.read().decode()
        except urllib.error.HTTPError as e:
            raw = e.read().decode()
        try:
            return json.loads(raw)
        except ValueError:
            return raw

    def run(seconds, poll=True):
        # a connected app polls /status every second; poll=False simulates it going away
        for i in range(int(seconds / DT)):
            if poll and i % 5000 == 0:
                robot.client_seen = time.monotonic()
            robot.step(DT)

    def check(name, cond, detail=''):
        results.append((name, bool(cond), detail))
        if verbose:
            print('  [%s] %s %s' % ('PASS' if cond else 'FAIL', name, detail))

    def bring_up():
        post('/sim/battery', {'soc': 0.95})
        for leg in range(4):
            post('/home_leg', {'leg': leg})
        post('/stand')
        run(4.0)

    # -- gating
    check('stand refused before homing', post('/stand').get('ok') is False)
    check('go refused before stand', post('/go').get('ok') is False)
    for leg in range(4):
        post('/home_leg', {'leg': leg})
    check('all legs homed', all(get('/status')['homed']))
    check('stand accepted', post('/stand').get('ok') is True)
    run(5.0)
    st = get('/status')
    errs = [abs(j.target - j.angle) for leg in robot.joints for j in leg]
    check('PID reaches the real standing pose (max error < 1.5 deg)', max(errs) < 1.5, 'max %.2f deg' % max(errs))
    ref = GAIT.build(STRIDE_CM, 0.0)
    want = [ref[l][GAIT.offsets[l] % GAIT.n][:3] for l in range(4)]
    got = [[j.angle for j in robot.joints[l]] for l in range(4)]
    check('stand pose is the production gait\'s first step',
          all(abs(g - w) < 1.5 for gl, wl in zip(got, want) for g, w in zip(gl, wl)))
    feet_z = [robot.nodes[l]['foot'][2] for l in range(4)]
    check('standing: all four feet at stand height %.0f cm' % STAND_HEIGHT,
          all(abs(z - STAND_HEIGHT) < 1.0 for z in feet_z), str([round(z, 1) for z in feet_z]))
    check('all four feet planted at stand', all(robot.planted))
    check('standing current modest (< 4 A per joint)', max(j.amps for leg in robot.joints for j in leg) < 4.0)
    check('pack voltage plausible', 11.0 < st['pack_volts'] < 12.7, '%.2f V' % st['pack_volts'])
    run(10.0)
    api = get('/api/state')
    check('GPS fix after warm-up', api['gps']['fix'] and api['gps']['satellites'] >= 6,
          '%s sats, hdop %s' % (api['gps']['satellites'], api['gps']['hdop']))
    check('IMU valid', api['imu']['valid'] and abs(api['imu']['roll_deg']) < 5)
    check('INA226 rail valid', api['power']['valid'] and 4.8 < api['power']['rail_5v_volts'] < 5.2)
    check('health all up', api['health']['ok'])
    check('all 24 current channels reporting', all(v >= 0 for v in st['currents']))
    # -- walking with the real gait
    post('/go')
    run(2.0)
    x0, y0 = robot.x, robot.y
    lifted, margins = [], []
    for _ in range(int(20.0 / 0.01)):
        run(0.01)
        lifted.append(sum(1 for s in robot.swing if s))
        margins.append(robot.margin)
    moved = math.hypot(robot.x - x0, robot.y - y0)
    dy = robot.y - y0
    check('walking moves the body forward (north) from foot odometry', dy > 0.5 and abs(robot.x - x0) < 0.4,
          'dy %.2f m, dx %.2f m in 20 s' % (dy, robot.x - x0))
    check('speed is in the real gait\'s range (3 to 9 cm/s)', 3.0 <= moved / 20.0 * 100 <= 9.0,
          '%.1f cm/s' % (moved / 20.0 * 100))
    check('gait lifts one leg at a time', max(lifted) == 1 and sum(1 for c in lifted if c) > 0.5 * len(lifted),
          'max %d, lifted %d%% of the time' % (max(lifted), 100 * sum(1 for c in lifted if c) // len(lifted)))
    peak = max(j.amps for leg in robot.joints for j in leg)
    check('normal gait keeps the body inside the support polygon',
          min(margins) > 0.0 and not robot.unstable, 'min margin %.1f cm' % min(margins))
    check('currents rise while walking', peak > 1.5, 'peak %.1f A' % peak)
    check('PID tracks the gait (RMS error < 4 deg)',
          math.sqrt(sum((j.target - j.angle) ** 2 for leg in robot.joints for j in leg) / 12) < 4.0)
    h0 = robot.heading
    post('/set_direction', {'angle': 60})
    robot.client_seen = time.monotonic()
    run(25.0)
    turned = wrap180(robot.heading - h0)
    check('steering right turns the heading clockwise', turned > 8, '%.0f deg in 25 s' % turned)
    post('/set_direction', {'angle': -60})
    run(50.0)
    check('steering left turns the other way', wrap180(robot.heading - h0) < turned - 8,
          '%.0f deg' % wrap180(robot.heading - h0))
    post('/set_direction', {'angle': 0})
    run(3.0)
    # -- reverse flags
    base_dy = None
    post('/stop')
    run(6.0)
    for leg in range(4):
        post('/home_leg', {'leg': leg})
    post('/stand')
    run(5.0)
    post('/sim/flag', {'leg': 0, 'joint': 1, 'rev': 1})           # firmware reverses FL pitch, hardware does not
    run(5.0)
    wrong = robot.flags_wrong()
    check('wrong reverse flag is detected (FL pitch)', wrong[0][1] and not any(wrong[1]) and not wrong[0][0])
    check('wrong flag moves the leg opposite to the command',
          abs((robot.phys_angles(0)[1] - HOME_POSE[1]) + (robot.joints[0][1].angle - HOME_POSE[1])) < 0.5,
          'phys %.1f vs encoder %.1f' % (robot.phys_angles(0)[1], robot.joints[0][1].angle))
    check('wrong flag leaves the PID stable (encoder and drive flip together)',
          abs(robot.joints[0][1].target - robot.joints[0][1].angle) < 1.5)
    check('wrong flag puts the foot off the ground plane',
          abs(robot.nodes[0]['foot'][2] - STAND_HEIGHT) > 1.0 or abs(robot.nodes[0]['foot'][1]
              - GAIT_REF_FOOT_Y[0]) > 1.0, 'FL foot z %.1f' % robot.nodes[0]['foot'][2])
    post('/go')
    run(2.0)
    xw, yw = robot.x, robot.y
    run(20.0)
    wrong_dy = math.hypot(robot.x - xw, robot.y - yw)
    check('wrong flag makes the robot unstable (foot never touches down)', robot.unstable,
          'margin %.1f cm, planted %s' % (robot.margin, robot.planted))
    check('unstable robot makes no progress', wrong_dy < 0.15, 'moved %.2f m' % wrong_dy)
    check('IMU shows the tip', abs(robot.pitch) > 3 or abs(robot.roll) > 3,
          'roll %.1f pitch %.1f' % (robot.roll, robot.pitch))
    post('/sim/flag', {'leg': 0, 'joint': 1, 'rev': 0})           # fix the flag
    post('/stop')
    run(6.0)
    bring_up()
    post('/go')
    run(2.0)
    xg, yg = robot.x, robot.y
    run(20.0)
    good_dy = math.hypot(robot.x - xg, robot.y - yg)
    check('fixing the flag restores a stable walk', good_dy > 0.5 and not robot.unstable,
          'moved %.2f m, margin %.1f cm' % (good_dy, robot.margin))
    # -- compass distortion fault
    post('/sim/fault', {'name': 'compass_distortion', 'on': 1})
    c0, t0 = robot.compass_deg, robot.heading
    post('/set_direction', {'angle': 90})
    run(40.0)
    dc, dt_ = wrap180(robot.compass_deg - c0), wrap180(robot.heading - t0)
    check('distorted compass under-tracks rotation', abs(dt_) > 8 and abs(dc) < 0.4 * abs(dt_),
          'compass %.0f deg vs true %.0f deg' % (dc, dt_))
    post('/sim/fault', {'name': 'compass_distortion', 'on': 0})
    post('/set_direction', {'angle': 0})
    run(3.0)
    # -- terrain check and avoidance see an obstacle; ToF depth
    hr = math.radians(robot.heading)
    robot.obstacles = [dict(x=robot.x + math.sin(hr) * 0.8, y=robot.y + math.cos(hr) * 0.8,
                            w=0.5, d=0.4, h=0.4)]
    post('/toggle_terrain')
    post('/toggle_avoid')
    run(1.0)
    api = get('/api/state')
    check('terrain check reacts to a box ahead', api['terrain']['state'] in ('caution', 'slowed', 'blocked'),
          api['terrain']['state'])
    check('avoidance reacts to a box ahead', api['avoidance']['state'] in ('avoiding', 'blocked'),
          api['avoidance']['state'])
    depth = robot.tof_frame(40, 30)
    near = min(v for row in depth for v in row if v > 0)
    check('ToF depth frame sees the box and the floor', 0 < near < 120, 'nearest %d cm' % near)
    tof = get('/sim/tof')
    check('/sim/tof serves the depth array', tof['cm'] is not None and len(tof['cm']) == 80 * 60)
    if Image is not None:
        check('ToF and camera JPEGs render',
              robot.tof_jpeg()[:2] == b'\xff\xd8' and robot.camera_jpeg()[:2] == b'\xff\xd8')
    robot.obstacles = []
    post('/toggle_terrain')
    post('/toggle_avoid')
    viz = get('/sim/viz')
    check('/sim/viz has 4 legs with nodes and 3 joints each',
          len(viz['legs']) == 4 and all(l['nodes'] and len(l['joints']) == 3 for l in viz['legs']))
    # -- faults flip health bits
    for fault, bit in (('imu_fail', 'imu'), ('gps_loss', 'gps'), ('power_fail', 'power'),
                       ('tof_fail', 'tof'), ('camera_fail', 'camera'), ('compass_fail', 'compass')):
        post('/sim/fault', {'name': fault, 'on': 1})
        run(0.2)
        check('fault %s drops %s' % (fault, bit), get('/api/state')['health']['subsystems'][bit] is False)
        post('/sim/fault', {'name': fault, 'on': 0})
    run(10.0)
    check('GPS recovers after loss', get('/api/state')['gps']['fix'])
    post('/sim/fault', {'name': 'link_loss_RL', 'on': 1})
    run(0.2)
    check('link loss shows leg silent', get('/api/state')['legs'][3]['link_age_ms'] is None)
    post('/sim/fault', {'name': 'link_loss_RL', 'on': 0})
    # -- stall, then abort
    post('/stop')
    run(6.0)
    for leg in range(4):
        post('/home_leg', {'leg': leg})
    post('/stand')
    run(5.0)
    post('/go')
    run(2.0)
    post('/sim/fault', {'name': 'knee_stall_FR', 'on': 1})
    run(40.0)
    api = get('/api/state')
    kinds = [e['kind'] for e in api['events']]
    check('knee stall raises STALL then ABORTED', 'stall' in kinds and 'aborted' in kinds, str(kinds[:4]))
    check('aborted leg is un-homed and robot stops', not api['legs'][1]['homed'] and not api['robot']['walking'])
    post('/sim/fault', {'name': 'knee_stall_FR', 'on': 0})
    # -- battery cutoff
    post('/sim/reset')
    bring_up()
    post('/go')
    run(2.0)
    post('/sim/fault', {'name': 'battery_critical', 'on': 1})
    run(4.0)
    st = get('/status')
    check('battery below cutoff stops walking, holds stand', st['walking'] == 0 and st['standing'] == 1,
          '%.2f V' % st['pack_volts'])
    # -- navigation: leave a clear 3 m run toward a waypoint
    post('/sim/reset')
    bring_up()
    robot.obstacles = []
    post('/go')
    run(14.0)
    api = get('/api/state')
    lat0, lon0 = api['gps']['lat'], api['gps']['lon']
    post('/set_waypoints', body={'waypoints': [[lat0 + 1.2 / M_PER_DEG_LAT, lon0 + 0.0]]})
    check('route stored', get('/waypoints')['waypoints'] != [])
    robot.client_seen = time.monotonic()
    post('/nav_control', {'action': 'start'})
    for _ in range(40):
        run(2.0)
        robot.client_seen = time.monotonic()
        if get('/api/state')['navigation']['route_complete']:
            break
    api = get('/api/state')
    check('navigation reaches the waypoint', api['navigation']['route_complete'],
          'distance %s m' % api['navigation']['distance_to_waypoint_m'])
    post('/nav_control', {'action': 'stop'})
    # -- terrain: height field, contact, ToF vision and the gait response
    tr = Terrain()
    tr.build_preset('curb', 0.0, 1.0, 0.0)
    check('terrain: curb is 7 cm high on the plateau, flat outside',
          abs(tr.height_cm(0.0, 2.2) - 7.0) < 0.3 and abs(tr.height_cm(0.0, 0.5)) < 0.01
          and abs(tr.height_cm(0.0, 4.5)) < 0.01)
    rub = Terrain()
    rub.build_preset('rubble', 0.0, 0.0, 0.0, 1)
    hs = rub.patches[0]['h']
    rms = math.sqrt(sum(v * v for v in hs) / len(hs))
    check('terrain: rubble is rough (rms 1.5 to 4.5 cm, within plus or minus 7 cm)',
          1.5 < rms < 4.5 and max(hs) <= 7.01 and min(hs) >= -7.01, 'rms %.2f cm' % rms)

    def stage(preset, assist):
        post('/sim/reset')
        bring_up()
        robot.obstacles = []
        post('/sim/terrain', {'preset': preset})
        if assist:
            post('/toggle_terrain')
        post('/go')

    def walk(until_y, max_s, sample=None):
        t_end = robot.t + max_s
        while robot.y < until_y and robot.t < t_end and not any(robot.aborted):
            run(0.5)
            if sample:
                sample()

    stage('curb', False)
    d = get('/sim/terrain')
    check('terrain: placed through the API and served to the page',
          get('/sim/viz')['terrain_active'] and d['patches'] and d['patches'][0]['name'] == 'curb')
    tof = get('/sim/tof')
    check('terrain: ToF depth image renders over terrain',
          tof['cm'] is not None and tof['w'] * tof['h'] == len(tof['cm']) and max(tof['cm']) > 0, '%dx%d' % (tof['w'], tof['h']))
    peak = [0.0]
    walk(2.7, 80.0, lambda: peak.__setitem__(0, max(peak[0], max(j.amps for l in robot.joints for j in l))))
    blind_front = robot.stub_count[0] + robot.stub_count[1]
    check('blind gait stubs on the 7 cm ledge', sum(robot.stub_count) >= 1, 'stubs %d' % sum(robot.stub_count))
    check('a stubbed leg is driven to stall current', peak[0] > 8.5, '%.1f A' % peak[0])
    check('the body climbs onto the ledge', robot.ground_cm > 6.0 and robot.body_z > 40.0,
          'ground %.1f cm, body z %.1f' % (robot.ground_cm, robot.body_z))

    stage('curb', True)
    seen = {'delta': 0.0, 'dist': None, 'swing': 0.0, 'stride': 100, 'fh': set()}

    def sample_curb():
        tv = robot.tv
        if tv and tv['step'] and tv['step']['delta'] > seen['delta']:
            seen['delta'], seen['dist'], seen['y'] = tv['step']['delta'], tv['step']['dist'], robot.y
        seen['swing'] = max(seen['swing'], robot.swing_cmd)
        seen['stride'] = min(seen['stride'], robot.terrain_stride)
        seen['fh'].update(FOOTHOLDS[c] for c in robot.terrain_legs)

    walk(2.7, 90.0, sample_curb)
    check('ToF measures the ledge height (5.5 to 8.5 cm)', 5.5 <= seen['delta'] <= 8.5, '%.1f cm' % seen['delta'])
    true_dist = (1.8 - seen.get('y', 0.0)) * 100.0
    check('ToF locates the ledge (within 25 cm)', seen['dist'] is not None and abs(seen['dist'] - true_dist) < 25.0,
          'read %s cm, true %.0f cm' % (seen['dist'], true_dist))
    check('terrain check slows the stride before the ledge', seen['stride'] < 100, '%d %%' % seen['stride'])
    check('terrain check raises the swing height (9 cm or more)', seen['swing'] >= 9.0, '%.1f cm' % seen['swing'])
    check('footholds reported to the app include step_up', 'step_up' in seen['fh'], str(sorted(seen['fh'])))
    check('assist: front legs stub no more often than blind',
          robot.stub_count[0] + robot.stub_count[1] <= blind_front,
          'assist %d, blind %d' % (robot.stub_count[0] + robot.stub_count[1], blind_front))
    check('assist: no leg aborted on the curb', not any(robot.aborted))

    stage('slope', True)
    seen = {'slope': 0.0, 'pitch': 0.0, 'dz': 0.0}

    def sample_slope():
        tv = robot.tv
        if tv:
            seen['slope'] = max(seen['slope'], tv['slope_deg'])
        seen['pitch'] = max(seen['pitch'], robot.imu_pitch)
        seen['dz'] = max(seen['dz'], max(abs(v) for v in robot.level_dz))

    walk(2.5, 90.0, sample_slope)
    check('ToF reads the 8 degree ramp (5 to 11 degrees)', 5.0 <= seen['slope'] <= 11.0, '%.1f deg' % seen['slope'])
    check('the body pitches up on the ramp (IMU)', seen['pitch'] > 2.0, '%.1f deg' % seen['pitch'])
    check('body leveling engages from the IMU tilt', seen['dz'] >= 0.5, '%.1f cm' % seen['dz'])

    stage('rubble', True)
    seen = {'rough': 0.0, 'stride': 100, 'swing': 0.0}

    def sample_rubble():
        tv = robot.tv
        if tv:
            seen['rough'] = max(seen['rough'], tv['rough_cm'])
        seen['stride'] = min(seen['stride'], robot.terrain_stride)
        seen['swing'] = max(seen['swing'], robot.swing_cmd)

    walk(2.6, 90.0, sample_rubble)
    check('ToF reads rubble as rough', seen['rough'] > ROUGH_MIN_CM, '%.2f cm rms' % seen['rough'])
    check('rough ground: stride slowed and swing raised', seen['stride'] < 100 and seen['swing'] > 5.5,
          'stride %d %%, swing %.1f cm' % (seen['stride'], seen['swing']))
    post('/sim/terrain', {'preset': 'clear'})
    check('terrain can be cleared', not get('/sim/viz')['terrain_active'])
    # -- heartbeat timeout
    post('/sim/reset')
    bring_up()
    post('/go')
    get('/status')
    time.sleep(3.3)
    run(0.1, poll=False)
    check('manual walk settles after 3 s without a poll', get('/status')['walking'] == 0)
    srv.shutdown()
    failed = [r for r in results if not r[1]]
    print('%d/%d checks passed' % (len(results) - len(failed), len(results)))
    return not failed


GAIT_REF_FOOT_Y = {leg: mount_to_body(leg, leg_nodes(*GAIT.build(STRIDE_CM, 0.0)[leg][GAIT.offsets[leg] % GAIT.n][:3])[2])[1]
                   for leg in G.LEG_ORDER}


def main():
    ap = argparse.ArgumentParser(description='APEX robot simulator')
    ap.add_argument('--host', default='0.0.0.0')
    ap.add_argument('--port', type=int, default=5000)
    ap.add_argument('--speed', type=float, default=1.0, help='physics speed multiplier')
    ap.add_argument('--selftest', action='store_true')
    args = ap.parse_args()
    if args.selftest:
        raise SystemExit(0 if selftest() else 1)
    robot, servers, stop = serve(args.host, args.port)
    robot.speed_mult = args.speed
    print('[sim] visual simulator: http://127.0.0.1:%d/sim   Ctrl+C to stop' % args.port)
    try:
        while True:
            time.sleep(1.0)
    except KeyboardInterrupt:
        stop.set()


if __name__ == '__main__':
    main()
