"""
single_leg_test.py
------------------
Single-leg test harness for the APEX robot dog.

- One Pico on one UART port, webcam stream, web UI at http://<pi-ip>:5000
- Gait comes from the SAME code main uses (body_twist_xy_path plus the leg's
  LEG_SIGN_X / LEG_SIGN_Y), for the corner set in TEST_LEG below
- HOME / START / HOLD / RELAX: nothing moves until the leg is homed and started
- JOINT JOG: nudge one joint at a time and check motor and encoder polarity
  before the first START
- Live telemetry panel: joint angles, tracking error, motor current (with peak
  hold), pack voltage, firmware version, Pico fault lines
- Every large move is slew limited: the START and HOLD ramps are capped at
  RAMP_MAX_DEG_S, and slider changes are walked toward their target
- No IMU, GPS, audio, or ROS dependencies

The per-joint `reverse` flags live in Pico/pico_main.py, not here. The jog
buttons are how you check them.
"""

import collections
import math
import signal
import struct
import threading
import time

import cv2
import serial
import link_frame
from flask import Flask, Response, request, jsonify

from inverse_kinematics.ik_and_gait import (
    InverseKinematics, GaitIK, RecoveryPath, HOME_POSE, cartesian_ramp,
    body_twist_xy_path, HIP_POSITIONS, LEG_SIGN_X, LEG_SIGN_Y, LEG_NAMES,
    LEG_FL, LEG_FR, LEG_RR, LEG_RL, GAIT_STEPS, SWING_STEPS)

# ─────────────────────────────────────────────
# CONFIG — edit these to match your hardware
# ─────────────────────────────────────────────
# Which corner of the robot this leg is. Arbitrary placeholder: set it to the
# real corner (LEG_FL, LEG_FR, LEG_RR or LEG_RL) at the bench. It decides the
# mirroring of the gait (LEG_SIGN_X / LEG_SIGN_Y), exactly as in pi5_main.
TEST_LEG     = LEG_RR

PICO_PORT    = '/dev/ttyAMA0'       # UART port for the single test leg
BAUD_RATE    = 115200
CAMERA_INDEX = "/dev/v4l/by-id/usb-Sonix_Technology_Co.__Ltd._USB_Camera_SN0001-video-index0"
FLASK_PORT   = 5000

# Leg geometry (cm) — same as production
IK_SEGMENTS = {'a': 9.65, 'b': 26.84, 'c': 24.37}

# Gait defaults
DEFAULT_HEIGHT_Z   = 36.0
DEFAULT_STRIDE_LEN = 10.0
DEFAULT_HEIGHT1    = 5.0     # swing lift (cm)
# 0, not 2.5: on the full robot three feet are planted at different points in the
# stance phase, so a downward push commands them to different depths and they
# cannot all reach flat ground. Kept consistent here so the rig matches.
DEFAULT_HEIGHT2    = 0.0     # stance push (cm)

# Must match Pico/pico_main.py: STEP_TICK_MS (90) and FW_VERSION.
STEP_TICK_S        = 0.090
EXPECTED_PICO_FW   = 20261224      # link protocol 3 (see link_frame.py)
# The Pico refuses frames longer than this many entries.
PICO_MAX_FRAMES    = 48

# START and HOLD ramps are slowed until no joint is asked to move faster than
# this. 90 deg/s is half of the knee's 180 deg/s free speed. A ramp longer than
# one frame is sent as back-to-back one-shot chunks.
RAMP_MAX_DEG_S      = 90.0
RAMP_CHUNK_MARGIN_S = 0.15
# A POS report older than this is not trusted as "where the leg is now".
POSE_MAX_AGE_S      = 1.0

# Jog: speed of a jog move, and how far a joint may move the wrong way before
# the Pi cuts motor drive. POS arrives every 200 ms, so a wrongly wired motor
# can still run for up to that long: keep a hand on the 12 V e-stop.
JOG_DEG_PER_TICK    = 2.0
JOG_WRONG_WAY_DEG   = 3.0
JOG_BUTTONS_DEG     = (-10, -3, 3, 10)    # |delta| of 3 or more verifies polarity

# Slider changes while walking move toward their target by at most this much
# per SLEW_PERIOD_S, so the knee never gets a whole step in one tick.
SLEW_PERIOD_S   = 0.25
SLEW_PER_PERIOD = {'direction': 10.0, 'stride': 0.5, 'height': 0.5, 'lateral': 0.25}
SLIDER_LIMITS   = {'direction': (-180.0, 180.0), 'stride': (0.0, 25.0),
                   'height': (25.0, 45.0), 'lateral': (-5.0, 5.0)}

# Tracking-error guard: if any joint's (target - measured) stays above this for
# this many POS reports while the leg is powered, motor drive is cut (RELAX).
# Catches a runaway or a collapse. 0 disables it.
TRACK_FAULT_DEG     = 30.0
TRACK_FAULT_REPORTS = 3

# What Ctrl+C / SIGTERM does to the leg: "relax" cuts motor drive (a loaded leg
# sags), "none" leaves it to the Pico's 1 s heartbeat timeout (stops stepping
# and holds the last target, still powered).
EXIT_ACTION         = "relax"
# ─────────────────────────────────────────────

JOINTS = ('roll', 'pitch', 'knee')


# ─────────────────────────────────────────────
# Pure helpers (no hardware, unit-testable)
# ─────────────────────────────────────────────

def build_gait_angles(ik, leg, direction, stride, height_z, lateral):
    """The leg's [step][roll, pitch, knee, is_swing] gait, built the way
    pi5_main.build_gait builds it (minus body sway, which one leg has none of).

    direction: degrees, 0 = forward in the BODY frame, +90 = body right.
    lateral:   extra roll offset in the leg's own frame, cm.
    """
    d = math.radians(direction)
    path = body_twist_xy_path(
        HIP_POSITIONS[leg], LEG_SIGN_X[leg], LEG_SIGN_Y[leg],
        num_steps=GAIT_STEPS, swing_fraction=SWING_STEPS / GAIT_STEPS,
        fwd_cm=stride * math.cos(d), yaw_rad=0.0, center_height_z=height_z,
        swing_height=DEFAULT_HEIGHT1, stance_push=DEFAULT_HEIGHT2)
    # The sideways part of an angled stride is a body-frame X move; the leg's
    # own X axis is mirrored on the left side, hence LEG_SIGN_X.
    roll_offset = lateral + stride * 0.5 * math.sin(d) * LEG_SIGN_X[leg]
    return GaitIK(ik, path, lateral_roll_offset=roll_offset).get_gait_ik()


def slowed_ramp(ik, start, target, max_deg_s=None):
    """Ramp from one joint pose to another along the straight Cartesian line the
    foot would take, sampled so the fastest joint moves exactly max_deg_s at
    STEP_TICK_S per step (and no faster).

    A uniform Cartesian step count cannot do this: near the straight-knee home
    pose a small foot move is a huge knee move, so a fixed count has to be very
    long to keep that one stretch slow. Sampling by joint motion spends the
    ticks where they are needed."""
    limit = (RAMP_MAX_DEG_S if max_deg_s is None else max_deg_s) * STEP_TICK_S
    sx, sy, sz = ik.calculate_fk(*start[:3])
    tx, ty, tz = ik.calculate_fk(*target[:3])

    def pose(t):
        s = ik.calculate(x=sx + (tx - sx) * t, y=sy + (ty - sy) * t, z=sz + (tz - sz) * t)
        return [s.roll, s.pitch, s.knee, 0.0]

    def dist(a, b):
        return max(abs(a[j] - b[j]) for j in range(3))

    out = [pose(0.0)]
    t = 0.0
    while t < 1.0 and len(out) < 2000:
        last = out[-1]
        end = pose(1.0)
        if dist(last, end) <= limit:
            t = 1.0
            out.append(end)
            break
        lo, hi = 0.0, 1.0 - t
        for _ in range(30):
            mid = (lo + hi) / 2
            if dist(last, pose(t + mid)) <= limit:
                lo = mid
            else:
                hi = mid
        t += max(lo, 1e-5)
        out.append(pose(t))
    if t < 1.0:
        out.append(pose(1.0))
    if len(out) < 2:
        out.append(list(out[0]))
    return out


def chunk_ramp(ramp, max_len=PICO_MAX_FRAMES):
    """Splits a ramp into frames of at most max_len entries. Each chunk starts
    on the previous chunk's last entry, so the joins are seamless."""
    chunks = []
    i = 0
    while i < len(ramp) - 1:
        chunks.append(ramp[i:i + max_len])
        i += max_len - 1
    return chunks or [ramp]


def chunk_time(chunk):
    """How long the Pico takes to play a one-shot chunk, plus a margin."""
    return (len(chunk) - 1) * STEP_TICK_S + RAMP_CHUNK_MARGIN_S


def approach(cur, target, step):
    if abs(target - cur) <= step:
        return target
    return cur + math.copysign(step, target - cur)


class SingleLegController:
    def __init__(self, leg=TEST_LEG):
        self.leg = leg
        self.ser = None
        self._connect_serial()

        self.ik_engine       = InverseKinematics(IK_SEGMENTS)
        self.recovery_engine = RecoveryPath(self.ik_engine)
        self.recovery_engine.home_z = DEFAULT_HEIGHT_Z

        # Live tuning params. `target` is what the sliders ask for, `cur` is
        # what the gait is actually built from (walked toward target while the
        # leg is walking).
        self.target = {'direction': 0.0, 'stride': DEFAULT_STRIDE_LEN,
                       'height': DEFAULT_HEIGHT_Z, 'lateral': 0.0}
        self.cur = dict(self.target)
        self.all_angles = self._build(self.cur)

        self.end_marker         = b'\xFF' * 16   # gait: Pico loops the buffer
        self.oneshot_end_marker = b'\xFE' * 16   # ramps, recovery: Pico holds the final step
        self.serial_lock  = threading.Lock()
        self.tx_seq       = link_frame.SeqCounter()
        self.gait_queue   = None        # (frame, cycle) pending for the worker
        self.recovery_job = None        # pending recovery frame
        self.is_running   = True
        self.is_recovery  = False
        self.relax_unconfirmed = None   # when to repeat RELAX; None = the Pico confirmed it
        self.command_queue = []         # 2-byte markers (HOME, RELAX) for the worker
        self.ramp_chunks  = []          # one-shot chunks still to send
        self.ramp_next    = 0.0         # monotonic time the next chunk may go
        self.move_until   = 0.0         # monotonic time a jog / hold finishes
        self.homed         = False      # set by the Pico's HOMED, cleared if it resets
        self.walking       = False      # the cyclic gait is playing
        self.walk_pending  = None       # monotonic deadline while START's ramp plays
        self.holding       = False      # HOLD ramp sent; leg is at the stand pose
        self.powered_cmd   = False      # a motion frame was sent and no RELAX since
        self.guard_off_until = 0.0      # tracking guard paused (recovery)
        self.err_count     = 0
        self.leg_pose      = None       # (monotonic time, (roll, pitch, knee)) from POS

        # Telemetry
        self.events    = collections.deque(maxlen=14)
        self.tele      = {'errs': None, 'enc_err': 0, 'fw': None, 'amps': None,
                          'vbat': None, 'cur_t': 0.0}
        self.peak      = [0.0, 0.0, 0.0]
        self.jog_ok    = {j: None for j in JOINTS}
        self.jog_watch = None

        self.worker = threading.Thread(target=self._serial_worker, daemon=True)
        self.worker.start()
        self.slew_thread = threading.Thread(target=self._slew_loop, daemon=True)
        self.slew_thread.start()

    # ── Serial setup / logging ─────────────────────────────────────────────────

    def _connect_serial(self):
        try:
            self.ser = serial.Serial(PICO_PORT, baudrate=BAUD_RATE, timeout=0.1)
            print(f"[SERIAL] Connected to Pico on {PICO_PORT}")
        except Exception as e:
            print(f"[SERIAL] Failed to open {PICO_PORT}: {e}")
            self.ser = None

    def log(self, msg):
        print(msg, flush=True)
        self.events.append(f"{time.strftime('%H:%M:%S')} {msg}")

    # ── Gait generation and live tuning ────────────────────────────────────────

    def _build(self, p):
        return build_gait_angles(self.ik_engine, self.leg, p['direction'],
                                 p['stride'], p['height'], p['lateral'])

    def _idle(self):
        """True when nothing is moving or about to move, so a slider change can
        take effect at once (it only changes what START will ramp into)."""
        return not (self.walking or self.walk_pending is not None
                    or self.ramp_chunks or self.is_recovery)

    def set_targets(self, direction=None, stride=None, height_z=None, lateral_offset=None):
        """Slider changes. Clamped, then either applied at once (leg idle) or
        walked toward by the slew loop (leg walking). During START's ramp they
        are held, so the cyclic gait begins exactly where the ramp ended."""
        new = {'direction': direction, 'stride': stride,
               'height': height_z, 'lateral': lateral_offset}
        with self.serial_lock:
            for k, v in new.items():
                if v is not None:
                    lo, hi = SLIDER_LIMITS[k]
                    self.target[k] = max(lo, min(hi, float(v)))
            idle = self._idle()
            if idle:
                self.cur = dict(self.target)
            snapshot = dict(self.cur)
        if idle:
            angles = self._build(snapshot)
            with self.serial_lock:
                self.all_angles = angles

    def _slew_loop(self):
        while self.is_running:
            time.sleep(SLEW_PERIOD_S)
            with self.serial_lock:
                if not self.walking or self.cur == self.target:
                    continue
                for k in self.cur:
                    self.cur[k] = approach(self.cur[k], self.target[k], SLEW_PER_PERIOD[k])
                snapshot = dict(self.cur)
            try:
                angles = self._build(snapshot)
            except Exception as e:
                self.log(f"[SLEW] gait build failed: {e}")
                continue
            with self.serial_lock:
                self.all_angles = angles
                if self.walking:
                    self.gait_queue = (angles, True)

    def queue_recovery(self, abort_line):
        """Parse ABORTED message from Pico and queue a recovery path."""
        try:
            parts = abort_line.split(',')
            curr_roll  = float(parts[1])
            curr_pitch = float(parts[2])
            curr_knee  = float(parts[3])

            start_x, start_y, start_z = self.ik_engine.calculate_fk(curr_roll, curr_pitch, curr_knee)
            with self.serial_lock:
                self.recovery_engine.home_z = self.cur['height']
            recovery_gait = self.recovery_engine.get_recovery_gait(start_x, start_y, start_z)

            with self.serial_lock:
                self.is_recovery  = True
                self.recovery_job = recovery_gait
                self.gait_queue   = None
                self.ramp_chunks  = []
                self.walking      = False   # holds after recovery; START resumes
                self.walk_pending = None
                self.holding      = False
                self.jog_watch    = None
                self.guard_off_until = time.monotonic() + 3.5
                self.err_count    = 0
            self.log(f"[RECOVERY] Queued recovery from ({start_x:.1f}, {start_y:.1f}, {start_z:.1f})")
        except Exception as e:
            self.log(f"[RECOVERY] Parse error: {e}")

    # ── Commands from the web page ─────────────────────────────────────────────

    def _fresh_pose(self):
        with self.serial_lock:
            pose = self.leg_pose
        if pose is not None and time.monotonic() - pose[0] <= POSE_MAX_AGE_S:
            return pose[1]
        return None

    def _busy(self):
        """Caller holds serial_lock."""
        return (self.walking or self.walk_pending is not None or self.is_recovery
                or bool(self.ramp_chunks) or time.monotonic() < self.move_until)

    def home(self):
        """Zero the leg's encoders where it physically is. Place the leg in the
        home pose by hand first (roll 90, pitch 0, knee 180)."""
        with self.serial_lock:
            if self._busy():
                return "Refused: press RELAX first -- homing a moving leg gives a wrong zero."
            self.homed = False
            self.holding = False
            self.powered_cmd = True      # the Pico holds at the new zero
            self.err_count = 0
            self.peak = [0.0, 0.0, 0.0]
            self.jog_ok = {j: None for j in JOINTS}
            self.command_queue.append(link_frame.HOME_CMD)
        return "HOME sent -- waiting for the Pico's HOMED"

    def _schedule(self, ramp):
        """Queues a ramp as one-shot chunks. Returns its total duration. Caller
        holds serial_lock."""
        chunks = chunk_ramp(ramp)
        self.ramp_chunks = chunks
        self.ramp_next = time.monotonic()
        return sum(chunk_time(c) for c in chunks)

    def start(self):
        """Ramp (slowed) from where the leg is into the gait's first step, then walk."""
        with self.serial_lock:
            if not self.homed:
                return "Refused: HOME the leg first."
            if self._busy():
                return "Already running."
            gait = self.all_angles
        pose = self._fresh_pose()
        if pose is None:
            return "Refused: no fresh POS report from the Pico. Check the UART link and firmware."
        ramp = slowed_ramp(self.ik_engine, pose, gait[0])
        with self.serial_lock:
            total = self._schedule(ramp)
            self.holding = False
            self.walk_pending = time.monotonic() + total + 0.2
            self.peak = [0.0, 0.0, 0.0]
        return f"START: ramping into the gait ({total:.1f} s, {len(ramp) - 1} steps)"

    def hold(self):
        """Stop walking and ramp to the stand pose at the current height, then
        hold it under power. This is the pose for a load test."""
        with self.serial_lock:
            if not self.homed:
                return "Refused: HOME the leg first."
            if self.is_recovery:
                return "Refused: a recovery is in progress."
            height, lateral = self.cur['height'], self.cur['lateral']
        pose = self._fresh_pose()
        if pose is None:
            return "Refused: no fresh POS report from the Pico. Check the UART link and firmware."
        s = self.ik_engine.calculate(lateral, 0.0, height)
        ramp = slowed_ramp(self.ik_engine, pose, (s.roll, s.pitch, s.knee))
        with self.serial_lock:
            self.walking = False
            self.walk_pending = None
            self.gait_queue = None
            total = self._schedule(ramp)
            self.move_until = time.monotonic() + total + 0.2
            self.holding = True
            self.jog_watch = None
        return f"HOLD: ramping to the stand pose ({total:.1f} s), then holding"

    def jog(self, joint, delta):
        """Move one joint by delta degrees (slowly) and watch whether it went the
        right way. Positive delta must RAISE that joint's reported angle."""
        if joint not in JOINTS:
            return "Refused: unknown joint."
        delta = float(delta)
        if delta == 0 or abs(delta) > 15:
            return "Refused: jog must be 1 to 15 degrees."
        with self.serial_lock:
            if not self.homed:
                return "Refused: HOME the leg first."
            if self._busy():
                return "Refused: the leg is moving. HOLD or RELAX first."
            if self.jog_watch is not None:
                return "Refused: the previous jog is still being checked."
        pose = self._fresh_pose()
        if pose is None:
            return "Refused: no fresh POS report from the Pico. Check the UART link and firmware."
        idx = JOINTS.index(joint)
        n = max(1, math.ceil(abs(delta) / JOG_DEG_PER_TICK))
        target = list(pose)
        target[idx] += delta
        ramp = [[pose[j] + (target[j] - pose[j]) * i / n for j in range(3)] + [0.0]
                for i in range(n + 1)]
        with self.serial_lock:
            total = self._schedule(ramp)
            self.move_until = time.monotonic() + total + 0.2
            self.holding = False
            self.jog_watch = {'idx': idx, 'joint': joint, 'start': pose[idx], 'delta': delta,
                              'until': time.monotonic() + n * STEP_TICK_S + 0.8}
        return f"JOG {joint} {delta:+.0f} deg to {target[idx]:.1f}"

    def relax(self):
        """Stop walking and cut holding torque. The Pico keeps its zero."""
        with self.serial_lock:
            self.walking = False
            self.walk_pending = None
            self.gait_queue = None
            self.ramp_chunks = []
            self.move_until = 0.0
            self.holding = False
            self.powered_cmd = False
            self.jog_watch = None
            self.err_count = 0
            self.command_queue.append(link_frame.RELAX_CMD)
            self.relax_unconfirmed = time.monotonic() + 0.1
        return "RELAX sent -- motor drive off, homing kept"

    def reset_peaks(self):
        with self.serial_lock:
            self.peak = [0.0, 0.0, 0.0]
        return "Peak currents cleared"

    # ── Background serial worker ───────────────────────────────────────────────

    def _serial_worker(self):
        local_gait = None
        cycle = True
        last_heartbeat = 0.0

        while self.is_running:
            # --- Grab state under lock, release immediately ---
            pending_recovery = None
            command = None
            with self.serial_lock:
                now = time.monotonic()
                if self.is_recovery and self.recovery_job is not None:
                    pending_recovery  = self.recovery_job
                    self.recovery_job = None
                elif self.command_queue:
                    command = self.command_queue.pop(0)
                elif self.relax_unconfirmed is not None and now >= self.relax_unconfirmed:
                    # No RELAXED from the Pico yet: say it again. Any new move
                    # (powered_cmd) replaces it.
                    if self.powered_cmd or self.gait_queue or self.ramp_chunks:
                        self.relax_unconfirmed = None
                    else:
                        command = link_frame.RELAX_CMD
                        self.relax_unconfirmed = now + 0.1
                elif self.gait_queue is not None:
                    local_gait, cycle = self.gait_queue
                    self.gait_queue = None
                elif self.ramp_chunks and now >= self.ramp_next:
                    # Next one-shot chunk of a ramp (START, HOLD or a jog).
                    local_gait, cycle = self.ramp_chunks.pop(0), False
                    self.ramp_next = now + chunk_time(local_gait)
                elif (self.walk_pending is not None and not self.is_recovery
                        and not self.ramp_chunks and now >= self.walk_pending):
                    # START's ramp has played out: begin the cyclic gait.
                    local_gait, cycle = self.all_angles, True
                    self.walk_pending = None
                    self.walking = True

            if self.ser is None or not self.ser.is_open:
                if pending_recovery is not None:
                    with self.serial_lock:
                        self.is_recovery = False
                local_gait = None
                time.sleep(0.1)
                continue

            # --- HOME / RELAX marker (lock NOT held) ---
            if command is not None:
                try:
                    self.ser.reset_output_buffer()
                    self.ser.write(command)
                    self.ser.flush()
                except Exception as e:
                    self.log(f"[SERIAL] Command error: {e}")
                continue

            # --- Recovery transmission (lock NOT held) ---
            if pending_recovery is not None:
                try:
                    if not self._fw_ready():
                        raise RuntimeError(self._fw_refusal())
                    self.ser.reset_output_buffer()
                    fb = link_frame.FrameBuilder(self.tx_seq.take('leg'), len(pending_recovery))
                    self.ser.write(b'\xAA\xAA')
                    self.ser.write(fb.header())
                    for step in pending_recovery:
                        self.ser.write(fb.add(link_frame.pack_step(step)))
                        time.sleep(0.01)
                    self.ser.write(self.oneshot_end_marker)
                    self.ser.write(fb.trailer(self.oneshot_end_marker))
                    self.ser.flush()
                    self.powered_cmd = True
                    self.log("[RECOVERY] Transmission complete")
                except Exception as e:
                    self.log(f"[RECOVERY] Serial error: {e}")

                with self.serial_lock:
                    self.is_recovery = False
                local_gait = None
                continue

            if local_gait is None:
                # Heartbeat. The Pico firmware stops a cyclic gait and holds
                # position if it hears nothing from the Pi for 1 s, so an idle
                # link has to say it is alive. Sent only between frames, from
                # this one thread, so it can never land inside a frame.
                now = time.monotonic()
                if now - last_heartbeat >= 0.2:
                    last_heartbeat = now
                    try:
                        self.ser.write(link_frame.HEARTBEAT_CMD)
                    except Exception as e:
                        self.log(f"[SERIAL] Heartbeat error: {e}")
                time.sleep(0.005)
                continue

            # --- Gait or ramp transmission ---
            # Always sent whole. Breaking off part-way would leave the tail and
            # end marker in the output buffer for the next reset_output_buffer()
            # to discard, stranding the Pico mid-frame.
            try:
                if not self._fw_ready():
                    raise RuntimeError(self._fw_refusal())
                self.ser.reset_output_buffer()
                marker = self.end_marker if cycle else self.oneshot_end_marker
                fb = link_frame.FrameBuilder(self.tx_seq.take('leg'), len(local_gait))
                self.ser.write(b'\xAA\xAA')
                self.ser.write(fb.header())
                for step in local_gait:
                    self.ser.write(fb.add(link_frame.pack_step(step)))
                    time.sleep(0.001)
                self.ser.write(marker)
                self.ser.write(fb.trailer(marker))
                # Wait for the wire, so the next frame's reset_output_buffer()
                # cannot cut this one's tail off.
                self.ser.flush()
                self.powered_cmd = True
            except Exception as e:
                self.log(f"[SERIAL] Write error: {e}")

            # The Pico cycles the buffer itself, so one clean frame is enough.
            local_gait = None
            last_heartbeat = time.monotonic()

    # ── Inbound serial reader (runs in its own thread) ─────────────────────────

    def _serial_reader(self):
        """Reads the Pico's lines: HOMED, POS, CUR, VBAT, ABORTED and the fault reports."""
        while self.is_running:
            if self.ser and self.ser.is_open and self.ser.in_waiting > 0:
                try:
                    line = self.ser.readline().decode('utf-8', errors='ignore').strip()
                    line, checked = link_frame.check_line(line)
                    if checked or line.startswith("LEG,"):
                        self.handle_line(line)
                except Exception as e:
                    print(f"[SERIAL] Read error: {e}")
            time.sleep(0.005)

    def handle_line(self, line):
        if line.startswith("POS,"):
            self._record_pose(line)
        elif line.startswith("CUR,"):
            self._record_current(line)
        elif line.startswith("VBAT,"):
            self._record_vbat(line)
        elif line.startswith("ABORTED"):
            self.log(f"[ABORT] {line}")
            self.queue_recovery(line)
        elif line.startswith("HOMED,"):
            with self.serial_lock:
                self.homed = True
                self.leg_pose = None    # measured from the old zero; wait for the next
            self.log("[HOME] Leg homed. Jog each joint to check polarity, then START.")
        elif line.startswith("RELAXED,"):
            self.relax_unconfirmed = None
        elif line.startswith(("STALL,", "RUNAWAY,", "JUMP,", "CONTACT,", "NOTHOMED,", "PILOST,", "FAULT,",
                              "ADCFAULT,", "TDCAL,")):
            self.log(f"[PICO] {line}")
        elif line.startswith("TD,"):
            parts = line.split(',')
            if len(parts) > 2 and parts[2] != 'P':      # plant events are routine
                self.log(f"[PICO] {line}")

    def _record_current(self, line):
        """CUR,<leg>,<roll R>,<roll L>,<pitch R>,<pitch L>,<knee R>,<knee L>, in mA."""
        try:
            v = [int(x) for x in line.split(',')[2:8]]
        except ValueError:
            return
        if len(v) != 6:
            return
        amps = []
        for j in range(3):
            r, l = v[2 * j], v[2 * j + 1]
            amps.append(None if r < 0 or l < 0 else (r + l) / 1000.0)
        with self.serial_lock:
            self.tele['amps'] = amps
            self.tele['cur_t'] = time.monotonic()
            for j, a in enumerate(amps):
                if a is not None and a > self.peak[j]:
                    self.peak[j] = a

    def _record_vbat(self, line):
        try:
            mv = int(line.split(',')[2])
        except (IndexError, ValueError):
            return
        with self.serial_lock:
            self.tele['vbat'] = None if mv < 0 else mv / 1000.0

    def _record_pose(self, line):
        """Stores 'POS,<leg>,<roll>,<pitch>,<knee>,<enc errors>,<homed>,<fw>,<err r>,<err p>,<err k>'."""
        parts = line.split(',')
        try:
            pose = (float(parts[2]), float(parts[3]), float(parts[4]))
            pico_homed = bool(int(parts[6])) if len(parts) > 6 else None
        except (IndexError, ValueError):
            return
        enc_err = fw = errs = None
        try:
            enc_err = int(parts[5])
            fw = int(parts[7]) if len(parts) > 7 else None
            if len(parts) > 10:
                errs = [float(parts[8]), float(parts[9]), float(parts[10])]
        except (IndexError, ValueError):
            pass

        trip = None
        now = time.monotonic()
        with self.serial_lock:
            self.leg_pose = (now, pose)
            if enc_err is not None:
                self.tele['enc_err'] = enc_err
            if fw is not None:
                self.tele['fw'] = fw
            if errs is not None:
                self.tele['errs'] = errs
            lost = pico_homed is False and self.homed
            if lost:
                # The Pico reset: its zero is gone, and it refuses motion
                # frames until it is homed again. Match that here.
                self.homed = False
                self.walking = False
                self.walk_pending = None
                self.gait_queue = None
                self.ramp_chunks = []
                self.holding = False
                self.powered_cmd = False
                self.jog_watch = None
            elif pico_homed is True and not self.homed:
                # This script restarted while the Pico kept its zero.
                self.homed = True

            # Jog polarity check: positive delta must raise the reported angle.
            jw = self.jog_watch
            if jw is not None:
                sign = 1.0 if jw['delta'] > 0 else -1.0
                moved = (pose[jw['idx']] - jw['start']) * sign
                if moved < -JOG_WRONG_WAY_DEG:
                    if abs(jw['delta']) >= 3:
                        self.jog_ok[jw['joint']] = False
                    trip = (f"POLARITY WRONG on {jw['joint']}: commanded {jw['delta']:+.0f} deg, "
                            f"it moved {moved * sign:+.1f}. If it ran away from the target, swap "
                            "that joint's encoder A/B wires or its motor wires; the reverse "
                            "flag cannot fix that.")
                    self.jog_watch = None
                elif now >= jw['until']:
                    if abs(jw['delta']) >= 3:
                        ok = moved >= 0.5 * abs(jw['delta'])
                        self.jog_ok[jw['joint']] = ok
                        if ok:
                            self.events.append(f"{time.strftime('%H:%M:%S')} [JOG] {jw['joint']} "
                                               f"polarity OK ({moved:+.1f} of {abs(jw['delta']):.0f} deg)")
                        else:
                            self.events.append(f"{time.strftime('%H:%M:%S')} [JOG] {jw['joint']} did not "
                                               f"follow ({moved:+.1f} of {abs(jw['delta']):.0f} deg): check "
                                               "motor and encoder wiring, EN, fuse, supply")
                    self.jog_watch = None

            # Tracking guard (runaway or collapse).
            if (trip is None and TRACK_FAULT_DEG and self.powered_cmd and errs is not None
                    and not self.is_recovery and now >= self.guard_off_until):
                if max(abs(e) for e in errs) > TRACK_FAULT_DEG:
                    self.err_count += 1
                else:
                    self.err_count = 0
                if self.err_count >= TRACK_FAULT_REPORTS:
                    trip = (f"TRACKING FAULT: a joint stayed more than {TRACK_FAULT_DEG:.0f} deg off "
                            f"its target ({errs[0]:+.0f}, {errs[1]:+.0f}, {errs[2]:+.0f}).")
            else:
                self.err_count = 0

        if lost:
            self.log("[HOME] The Pico reset and lost its home position. Place the leg "
                     "and press HOME again.")
        if trip:
            self.log(f"[GUARD] {trip} Motor drive cut.")
            self.relax()

    def start_reader(self):
        threading.Thread(target=self._serial_reader, daemon=True).start()

    # ── Telemetry snapshot for the web page ────────────────────────────────────

    def state_name(self):
        """Caller holds serial_lock."""
        now = time.monotonic()
        if self.is_recovery:
            return 'RECOVERY'
        if not self.homed:
            return 'NOT HOMED'
        if self.walking:
            return 'WALKING'
        if self.walk_pending is not None:
            return 'RAMPING IN'
        if self.ramp_chunks or now < self.move_until:
            return 'MOVING'
        if not self.powered_cmd:
            return 'RELAXED'
        return 'HOLDING' if self.holding else 'HOMED, IDLE'

    def _fw_ready(self):
        """Motion frames only go to a Pico that has reported the firmware that
        speaks link protocol 2; any other would misread them."""
        with self.serial_lock:
            return self.tele['fw'] == EXPECTED_PICO_FW

    def _fw_refusal(self):
        with self.serial_lock:
            fw = self.tele['fw']
        return (f"Pico firmware {fw if fw is not None else '(not reported yet)'} does not "
                f"match {EXPECTED_PICO_FW}. Reflash the Pico (link protocol 3).")

    def snapshot(self):
        with self.serial_lock:
            now = time.monotonic()
            pose = self.leg_pose
            fw = self.tele['fw']
            return {
                'leg': LEG_NAMES[self.leg],
                'state': self.state_name(),
                'homed': self.homed,
                'link': pose is not None and now - pose[0] <= POSE_MAX_AGE_S,
                'pos': list(pose[1]) if pose else None,
                'errs': self.tele['errs'],
                'enc_err': self.tele['enc_err'],
                'fw': fw,
                'fw_ok': None if fw is None else fw == EXPECTED_PICO_FW,
                'amps': self.tele['amps'] if now - self.tele['cur_t'] < 1.5 else None,
                'peak': list(self.peak),
                'vbat': self.tele['vbat'],
                'jog_ok': dict(self.jog_ok),
                'events': list(self.events),
                'cur': dict(self.cur),
                'target': dict(self.target),
            }

    def close(self):
        if EXIT_ACTION == "relax" and self.ser is not None and self.ser.is_open:
            self.relax()
            deadline = time.monotonic() + 1.0
            while time.monotonic() < deadline:
                with self.serial_lock:
                    if not self.command_queue:
                        break
                time.sleep(0.01)
            time.sleep(0.1)
        self.is_running = False
        self.worker.join(timeout=0.5)
        if self.ser and self.ser.is_open:
            self.ser.close()
        print("[SERIAL] Closed")


# ─────────────────────────────────────────────
# Camera
# ─────────────────────────────────────────────

class Camera:
    def __init__(self, device):
        self.cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        self.frame  = None
        self.lock   = threading.Lock()
        self.active = self.cap.isOpened()
        if not self.active:
            print(f"[CAM] Could not open camera: {device}")
        else:
            print(f"[CAM] Camera online: {device}")

    def update_loop(self):
        while True:
            if self.active:
                ret, frame = self.cap.read()
                if ret:
                    with self.lock:
                        self.frame = frame
            time.sleep(0.03)

    def get_jpeg(self):
        with self.lock:
            if self.frame is None:
                return None
            ok, buf = cv2.imencode('.jpg', self.frame)
            return bytearray(buf) if ok else None

    def release(self):
        self.cap.release()


# ─────────────────────────────────────────────
# Web page
# ─────────────────────────────────────────────

PAGE = """
<!DOCTYPE html>
<html>
<head>
    <title>Apex - Single Leg Test</title>
    <meta name="viewport" content="width=device-width, initial-scale=1">
    <style>
        * { box-sizing: border-box; margin: 0; padding: 0; }
        body {
            background: #0d0d0d; color: #e0e0e0; font-family: 'Courier New', monospace;
            display: flex; flex-direction: column; align-items: center;
            padding: 20px; gap: 16px;
        }
        h1 { color: #00ff88; letter-spacing: 4px; font-size: 1.2rem; margin-top: 8px; }
        h3 { color: #888; font-size: 0.75rem; letter-spacing: 2px; }
        img { width: 90%; max-width: 580px; border: 1px solid #222; border-radius: 4px; background: #111; }
        .panel {
            width: 90%; max-width: 580px; background: #111; border: 1px solid #222;
            border-radius: 6px; padding: 16px;
        }
        .panel h3 { margin-bottom: 12px; }
        .grid3 { display: grid; grid-template-columns: repeat(3, 1fr); gap: 8px; margin-bottom: 12px; }
        .grid4 { display: grid; grid-template-columns: repeat(4, 1fr); gap: 8px; }
        .btn {
            background: #1a1a1a; color: #ccc; border: 1px solid #333; padding: 12px 8px;
            border-radius: 4px; cursor: pointer; font-family: inherit; font-size: 0.8rem;
            letter-spacing: 1px; transition: background 0.1s, color 0.1s;
        }
        .btn:active { background: #00ff88; color: #000; border-color: #00ff88; }
        .btn.stop { border-color: #ff4444; color: #ff4444; }
        .btn.stop:active { background: #ff4444; color: #000; }
        .btn.small { padding: 8px 4px; }
        .spacer { visibility: hidden; }
        .slider-row { display: flex; align-items: center; gap: 12px; margin-bottom: 10px; }
        .slider-row label { width: 130px; font-size: 0.75rem; color: #888; flex-shrink: 0; }
        .slider-row input[type=range] { flex: 1; }
        .slider-row span { width: 45px; text-align: right; font-size: 0.8rem; color: #00ff88; }
        #status { font-size: 0.7rem; color: #777; letter-spacing: 1px; min-height: 18px; text-align: center; }
        #state { font-size: 1.1rem; letter-spacing: 3px; color: #00ff88; }
        #state.bad { color: #ff4444; }
        table { width: 100%; border-collapse: collapse; font-size: 0.8rem; margin-bottom: 8px; }
        th { color: #888; font-weight: normal; text-align: right; font-size: 0.7rem; }
        th:first-child, td:first-child { text-align: left; }
        td { text-align: right; padding: 3px 0; color: #00ff88; }
        .warn { color: #ffaa00; font-size: 0.75rem; min-height: 16px; margin-bottom: 6px; }
        .jogrow { display: grid; grid-template-columns: 60px repeat(4, 1fr) 40px; gap: 6px;
                  align-items: center; margin-bottom: 6px; font-size: 0.8rem; }
        .badge { text-align: center; font-size: 0.75rem; color: #777; }
        .badge.ok { color: #00ff88; } .badge.bad { color: #ff4444; }
        pre { font-size: 0.65rem; color: #999; white-space: pre-wrap; max-height: 170px; overflow-y: auto; }
    </style>
</head>
<body>
    <h1>&#9632; APEX TEST RIG</h1>
    <div id="state">--</div>
    <p id="status"></p>

    <img src="/video_feed" alt="camera feed">

    <div class="panel">
        <h3>TELEMETRY &mdash; __LEG__</h3>
        <div class="warn" id="warn"></div>
        <table>
            <tr><th></th><th>ANGLE</th><th>ERR</th><th>AMPS</th><th>PEAK</th></tr>
            <tr><td>ROLL</td><td id="a0">--</td><td id="e0">--</td><td id="i0">--</td><td id="p0">--</td></tr>
            <tr><td>PITCH</td><td id="a1">--</td><td id="e1">--</td><td id="i1">--</td><td id="p1">--</td></tr>
            <tr><td>KNEE</td><td id="a2">--</td><td id="e2">--</td><td id="i2">--</td><td id="p2">--</td></tr>
        </table>
        <p style="font-size:0.7rem;color:#888;margin-bottom:8px" id="misc"></p>
        <button class="btn small" onclick="cmd('/reset_peaks')">CLEAR PEAKS</button>
        <pre id="events" style="margin-top:10px"></pre>
    </div>

    <div class="panel">
        <h3>SETUP</h3>
        <p style="font-size:0.7rem;color:#888;margin-bottom:10px">
            Place the leg in the home pose by hand (roll 90&deg;, pitch 0&deg;, knee 180&deg;),
            press HOME, jog each joint to check polarity, then START. HOLD ramps to the stand
            pose and holds it. RELAX cuts motor drive.
        </p>
        <div class="grid4">
            <button class="btn" onclick="cmd('/home')">HOME</button>
            <button class="btn" onclick="cmd('/start')">START</button>
            <button class="btn" onclick="cmd('/hold')">HOLD</button>
            <button class="btn stop" onclick="cmd('/relax')">RELAX</button>
        </div>
    </div>

    <div class="panel">
        <h3>JOINT JOG (deg) &mdash; a + jog must RAISE the angle</h3>
        <div id="jogs"></div>
    </div>

    <div class="panel">
        <h3>DIRECTION</h3>
        <div class="grid3">
            <div class="spacer"></div>
            <button class="btn" onclick="sendDir(0)">FWD</button>
            <div class="spacer"></div>
            <button class="btn" onclick="sendDir(-90)">LEFT</button>
            <button class="btn stop" onclick="sendDir(0); setStride(0)">IN PLACE</button>
            <button class="btn" onclick="sendDir(90)">RIGHT</button>
            <div class="spacer"></div>
            <button class="btn" onclick="sendDir(180)">BACK</button>
            <div class="spacer"></div>
        </div>
        <div class="slider-row">
            <label>ANGLE (deg)</label>
            <input type="range" id="dirSl" min="-180" max="180" value="0" step="5"
                   oninput="sendDir(parseInt(this.value))">
            <span id="dirVal">0&deg;</span>
        </div>
    </div>

    <div class="panel">
        <h3>GAIT TUNING (changes are walked in, not stepped)</h3>
        <div class="slider-row">
            <label>STRIDE (cm)</label>
            <input type="range" id="strSl" min="0" max="20" value="10" step="0.5"
                   oninput="setStride(parseFloat(this.value))">
            <span id="strideVal">10</span>
        </div>
        <div class="slider-row">
            <label>HEIGHT (cm)</label>
            <input type="range" id="htSl" min="25" max="45" value="36" step="0.5"
                   oninput="setHeight(parseFloat(this.value))">
            <span id="heightVal">36</span>
        </div>
        <div class="slider-row">
            <label>LATERAL (cm, leg frame)</label>
            <input type="range" id="latSl" min="-5" max="5" value="0" step="0.1"
                   oninput="setLateral(parseFloat(this.value))">
            <span id="latVal">0</span>
        </div>
        <p style="font-size:0.7rem;color:#888" id="applied"></p>
    </div>

    <script>
        let currentDir = 0, currentStride = 10, currentHeight = 36, currentLat = 0;
        let debounce = null;
        const JOINTS = ['roll', 'pitch', 'knee'];
        const JOG = __JOG__;

        function status(msg) { document.getElementById('status').innerText = msg; }

        function cmd(path) {
            fetch(path, {method: 'POST'}).then(r => r.json()).then(d => status(d.msg))
                .catch(() => status('no response'));
        }

        function jog(joint, delta) {
            fetch('/jog', {method: 'POST',
                headers: {'Content-Type': 'application/x-www-form-urlencoded'},
                body: new URLSearchParams({joint: joint, delta: delta}).toString()})
                .then(r => r.json()).then(d => status(d.msg)).catch(() => status('no response'));
        }

        function post(endpoint, params) {
            clearTimeout(debounce);
            debounce = setTimeout(() => {
                fetch(endpoint, {method: 'POST',
                    headers: {'Content-Type': 'application/x-www-form-urlencoded'},
                    body: new URLSearchParams(params).toString()
                }).then(r => r.json()).then(d => status(d.msg || 'OK'));
            }, 50);
        }

        function sendUpdate() {
            post('/update', {dir: currentDir, stride: currentStride,
                             height: currentHeight, lateral: currentLat});
        }
        function sendDir(v) { currentDir = v; document.getElementById('dirSl').value = v;
            document.getElementById('dirVal').innerText = v + '\\u00b0'; sendUpdate(); }
        function setStride(v) { currentStride = v; document.getElementById('strSl').value = v;
            document.getElementById('strideVal').innerText = v.toFixed(1); sendUpdate(); }
        function setHeight(v) { currentHeight = v;
            document.getElementById('heightVal').innerText = v.toFixed(1); sendUpdate(); }
        function setLateral(v) { currentLat = v;
            document.getElementById('latVal').innerText = v.toFixed(1); sendUpdate(); }

        // Jog rows
        const jogDiv = document.getElementById('jogs');
        JOINTS.forEach(j => {
            const row = document.createElement('div');
            row.className = 'jogrow';
            const name = document.createElement('span');
            name.innerText = j.toUpperCase();
            row.appendChild(name);
            JOG.forEach(d => {
                const b = document.createElement('button');
                b.className = 'btn small';
                b.innerText = (d > 0 ? '+' : '') + d;
                b.onclick = () => jog(j, d);
                row.appendChild(b);
            });
            const badge = document.createElement('span');
            badge.className = 'badge'; badge.id = 'jb_' + j; badge.innerText = '?';
            row.appendChild(badge);
            jogDiv.appendChild(row);
        });

        function f(v, d) { return (v === null || v === undefined) ? '--' : v.toFixed(d); }

        async function poll() {
            const st = document.getElementById('state');
            try {
                const t = await (await fetch('/telemetry')).json();
                st.innerText = t.state + (t.link ? '' : '  (NO POS FROM PICO)');
                st.className = (t.link && t.state !== 'RECOVERY') ? '' : 'bad';
                for (let i = 0; i < 3; i++) {
                    document.getElementById('a' + i).innerText = f(t.pos ? t.pos[i] : null, 1);
                    document.getElementById('e' + i).innerText = f(t.errs ? t.errs[i] : null, 1);
                    document.getElementById('i' + i).innerText = f(t.amps ? t.amps[i] : null, 2);
                    document.getElementById('p' + i).innerText = f(t.peak[i], 2);
                }
                let warn = '';
                if (t.fw_ok === false) warn = 'Pico firmware ' + t.fw + ' does not match expected __FW__. Reflash.';
                else if (t.enc_err > 0) warn = 'Encoder errors: ' + t.enc_err + ' (counts are being lost).';
                document.getElementById('warn').innerText = warn;
                document.getElementById('misc').innerText =
                    'PACK ' + f(t.vbat, 2) + ' V   FW ' + (t.fw === null ? '--' : t.fw) +
                    '   ENC ERR ' + t.enc_err;
                document.getElementById('events').textContent = t.events.slice().reverse().join('\\n');
                JOINTS.forEach(j => {
                    const b = document.getElementById('jb_' + j);
                    const v = t.jog_ok[j];
                    b.innerText = v === true ? 'OK' : (v === false ? 'BAD' : '?');
                    b.className = 'badge' + (v === true ? ' ok' : (v === false ? ' bad' : ''));
                });
                document.getElementById('applied').innerText =
                    'in use: dir ' + t.cur.direction.toFixed(0) + ', stride ' + t.cur.stride.toFixed(1) +
                    ', height ' + t.cur.height.toFixed(1) + ', lateral ' + t.cur.lateral.toFixed(2);
            } catch (e) {
                st.innerText = 'NO LINK TO PI';
                st.className = 'bad';
            }
        }
        setInterval(poll, 300);
        poll();
    </script>
</body>
</html>
"""


# ─────────────────────────────────────────────
# Flask web server
# ─────────────────────────────────────────────

def make_app(controller: SingleLegController, camera: Camera) -> Flask:
    app = Flask(__name__)

    def gen_frames():
        while True:
            jpg = camera.get_jpeg()
            if jpg:
                yield (b'--frame\r\nContent-Type: image/jpeg\r\n\r\n' + jpg + b'\r\n')
            time.sleep(0.03)

    @app.route('/')
    def index():
        return (PAGE.replace('__LEG__', LEG_NAMES[controller.leg].upper())
                    .replace('__JOG__', str(list(JOG_BUTTONS_DEG)))
                    .replace('__FW__', str(EXPECTED_PICO_FW)))

    @app.route('/video_feed')
    def video_feed():
        return Response(gen_frames(), mimetype='multipart/x-mixed-replace; boundary=frame')

    @app.route('/telemetry')
    def telemetry():
        return jsonify(controller.snapshot())

    @app.route('/update', methods=['POST'])
    def update():
        try:
            direction      = float(request.form.get('dir',     0))
            stride_length  = float(request.form.get('stride',  DEFAULT_STRIDE_LEN))
            height_z       = float(request.form.get('height',  DEFAULT_HEIGHT_Z))
            lateral_offset = float(request.form.get('lateral', 0.0))

            controller.set_targets(direction=direction, stride=stride_length,
                                   height_z=height_z, lateral_offset=lateral_offset)
            return jsonify({"msg": f"DIR:{direction:.0f}° STR:{stride_length:.1f} HT:{height_z:.1f}"})
        except Exception as e:
            return jsonify({"msg": f"ERROR: {e}"}), 400

    @app.route('/jog', methods=['POST'])
    def jog():
        try:
            return jsonify({"msg": controller.jog(request.form.get('joint', ''),
                                                  float(request.form.get('delta', 0)))})
        except Exception as e:
            return jsonify({"msg": f"ERROR: {e}"}), 400

    @app.route('/home', methods=['POST'])
    def home():
        return jsonify({"msg": controller.home()})

    @app.route('/start', methods=['POST'])
    def start():
        return jsonify({"msg": controller.start()})

    @app.route('/hold', methods=['POST'])
    def hold():
        return jsonify({"msg": controller.hold()})

    @app.route('/relax', methods=['POST'])
    def relax():
        return jsonify({"msg": controller.relax()})

    @app.route('/reset_peaks', methods=['POST'])
    def reset_peaks():
        return jsonify({"msg": controller.reset_peaks()})

    return app


# ─────────────────────────────────────────────
# Entry point
# ─────────────────────────────────────────────

def _raise_interrupt(signum, frame):
    raise KeyboardInterrupt


def main():
    print("=" * 45)
    print("  APEX SINGLE-LEG TEST HARNESS")
    print("=" * 45)

    signal.signal(signal.SIGTERM, _raise_interrupt)

    controller = SingleLegController()
    controller.start_reader()

    camera = Camera(CAMERA_INDEX)
    threading.Thread(target=camera.update_loop, daemon=True).start()

    # Nothing is sent until the leg is homed and STARTed from the web page.
    print(f"[GAIT] Leg: {LEG_NAMES[controller.leg]} (LEG_SIGN_X {LEG_SIGN_X[controller.leg]:+.0f}, "
          f"LEG_SIGN_Y {LEG_SIGN_Y[controller.leg]:+.0f}). Gait ready "
          f"({len(controller.all_angles)} steps).")
    print("[GAIT] Place the leg in the home pose (roll 90, pitch 0, knee 180), press HOME, "
          "jog each joint to check polarity, then START.")
    print(f"[WEB]  Control panel → http://<pi-ip>:{FLASK_PORT}/")

    app = make_app(controller, camera)

    try:
        app.run(host='0.0.0.0', port=FLASK_PORT, debug=False,
                threaded=True, use_reloader=False)
    except KeyboardInterrupt:
        pass
    finally:
        print("\n[SHUTDOWN] Closing hardware...")
        controller.close()
        camera.release()
        print("[SHUTDOWN] Done.")


if __name__ == '__main__':
    main()