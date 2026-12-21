# =============================================================================
# pi5_main.py: APEX main controller (ROS 2 node + control loop).
#
# Commands it accepts, all as ROS 2 topics. The web dashboard, the iOS and Windows
# apps (all through stream_server.py) and the game controller (gamepad_node.py)
# publish these same topics, so this file has no controller-specific code.
#
#   /apex/navigation/cmd_dir      Int32  steering, -90..90 degrees (+ is right)
#   /apex/navigation/manual_hold  Bool   march in place, steering ignored
#   /apex/navigation/nav_mode     Bool   autonomous GPS navigation on or off
#   /apex/homing/cmd_home_leg     Int32  home one leg: 0 FL, 1 FR, 2 RR, 3 RL
#   /apex/homing/cmd_stand        Bool   stand (while walking: settle and stop)
#   /apex/homing/cmd_go           Bool   start walking
#   /apex/homing/cmd_stop         Bool   cut holding torque (legs sag)
#   /apex/client/heartbeat        Bool   "an operator is present"; with none for
#                                        CLIENT_TIMEOUT_S while walking in MANUAL
#                                        mode, the robot settles to stand
#
# Game controller (Gamesir T1d, run gamepad_node.py next to this file):
#
#   Hold left trigger   deadman (L2): heartbeats only while held
#   Left stick up       walk (released: march in place)
#   Left stick angle    steering: up 0, right +90, left -90, curved (gentle near up); the bottom half of the
#                       stick does nothing (a 15 degree margin below the horizontal)
#   Right trigger       Go (deadman held)
#   B                   Stand (no deadman needed): stands up, or stops and holds if walking
#   Hold R1 + D-pad     home one leg: up FL, right FR, down RR, left RL
#   Hold C1 + C2 1.5 s  Stop (cuts torque, the legs sag)
#
# Releasing the deadman or losing Bluetooth switches to march in place at once and
# stops the heartbeats, so the robot settles to stand within CLIENT_TIMEOUT_S.
# A dashboard left open keeps sending heartbeats of its own. Full notes:
# README.md, "Game controller".
# =============================================================================
import threading
import math
import time
from collections import deque
import serial
import struct
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from std_msgs.msg import Float32MultiArray, Float64MultiArray, Int32, Int32MultiArray, Bool
import os
import signal

WAV_DIR = os.path.dirname(os.path.abspath(__file__))


def _load_env_file(path):
    """KEY=VALUE lines from a gitignored .env into os.environ, for per-robot
    private settings (see .env.example). Variables already set win."""
    try:
        with open(path) as f:
            for line in f:
                line = line.strip()
                if not line or line.startswith('#') or '=' not in line:
                    continue
                key, value = line.split('=', 1)
                os.environ.setdefault(key.strip(), value.strip().strip('"\''))
    except FileNotFoundError:
        pass


_load_env_file(os.path.join(WAV_DIR, '.env'))


_last_logged = {}


def _log_every(key, msg, every_s=2.0):
    """Print msg at most once per every_s seconds per key. The control loop
    runs at ~100 Hz, so the old `int(time) % 2 == 0` gate printed every pass
    for the whole even second -- ~100 copies of each warning."""
    now = time.monotonic()
    if now - _last_logged.get(key, -1e9) >= every_s:
        _last_logged[key] = now
        print(msg)

# Core hardware and engine imports
from power_monitor import INA219
from inverse_kinematics.ik_and_gait import (
    InverseKinematics, GaitPath, GaitIK, RecoveryPath,
    LEG_FL, LEG_FR, LEG_RR, LEG_RL, LEG_ORDER, LEG_NAMES,
    HIP_POSITIONS, LEG_SIGN_X, LEG_SIGN_Y,
    phase_offsets, HOME_POSE, cartesian_ramp, body_twist_xy_path,
    body_shift_profile, apply_body_shift, attitude_height_offsets,
    GAIT_STEPS, SWING_STEPS,
)
from audio import QuadrupedAudio
from webcam import USBWebcam
from stream_server import RobodogStreamer
from navigation import GPSReader, CompassReader, Navigator
from imu import IMU
import link_frame
from hold_still import HoldStill, HOLD_AFTER_S
from sensor_hub import SensorHub
from pi_health import PiHealth
from boot_display import BootDisplay

# Vision-based obstacle avoidance is optional and guarded: it pulls in
# onnxruntime and a ~100MB model file, neither of which is needed to walk. A
# missing or broken install has to degrade to "no avoidance", never to a robot
# that will not boot.
try:
    from vision_obstacle import ObstacleAvoider, AvoidState
except Exception as _vision_err:
    ObstacleAvoider, AvoidState = None, None
    print(f"[VISION] obstacle avoidance unavailable: {_vision_err}")

# ToF terrain check: same rule. tof_terrain itself only needs numpy; the
# Arducam SDK is imported inside it and a missing one shows up at bring-up.
try:
    from tof_terrain import (TerrainGuard, TerrainState, ToFCamera, Foothold,
                             TerrainLog)
except Exception as _tof_err:
    TerrainGuard = TerrainState = ToFCamera = Foothold = TerrainLog = None
    print(f"[TOF] terrain check unavailable: {_tof_err}")

# Ground height measured by the feet (foothold_feedback.py), from the Picos'
# self-calibrating touchdown reports (TD / TDCAL lines). Independent of the
# ToF code; same rule: a broken import degrades to "no feedback".
try:
    from foothold_feedback import FootholdFeedback
except Exception as _feet_err:
    FootholdFeedback = None
    print(f"[FEET] foothold feedback unavailable: {_feet_err}")

class RobotMode:
    """What the operator asked for. Only nav_mode_callback writes this."""
    MANUAL = 0
    AUTONOMOUS = 1


class RobotActivity:
    """What the robot is doing right now. Only the recovery path writes this.

    Split out of the old single `current_state` field, which used one variable
    for both meanings. That caused a real hazard: nav_mode_callback overwrote
    it unconditionally from a ROS executor thread, so a NAV toggle landing
    between handle_recovery() staging a recovery and _gait_serial_worker
    reading it made the worker's `== RECOVERY` test fail. The recovery was then
    never transmitted and the aborted leg stayed frozen at zero PWM with
    has_aborted latched, while the other three kept walking -- i.e. the robot
    falls. It also meant every recovery silently reset the mode to MANUAL,
    dropping the robot out of GPS nav while the dashboard still read NAV: ON.
    """
    NORMAL = 0
    RECOVERY = 1


# Back-compat alias: RobotState.MANUAL / .AUTONOMOUS still resolve for anything
# that imports them. RECOVERY deliberately does NOT exist here any more, so a
# stale reference fails loudly instead of silently comparing against a mode.
RobotState = RobotMode

# Leg identity, body geometry and mounting all live in ik_and_gait.py so that
# pi5_main and quadruped_sim cannot drift apart. build_gait() lays the second
# axis out in LEG_ORDER and _gait_serial_worker indexes it by leg id, which only
# lines up while LEG_ORDER is sorted.
assert LEG_ORDER == tuple(range(len(LEG_ORDER))), "LEG_ORDER must stay in leg-id order"

# Gait timing (GAIT_STEPS ticks per cycle, SWING_STEPS swing samples per leg)
# is set in ik_and_gait.py, the one place pi5_main, quadruped_sim and
# system_sim all read it from. See the notes there before changing it.
SWING_FRACTION = SWING_STEPS / GAIT_STEPS
STAND_HEIGHT = 36.0
SWING_HEIGHT = 5.0
# Highest swing the ToF terrain check may raise the gait to (tof_terrain's
# MAX_SWING_HEIGHT_CM, repeated here so a bad value from there is still
# bounded). The limit is the knee motor, not the leg geometry: the 188:1 knee
# peaks at ~59% of its free speed at a 5 cm swing and gains ~10 points per cm,
# so 6 cm is 70% straight and 79% in the worst walking case (turning, +-4 cm
# levelling offsets), the bound already accepted for turns below. 7 cm is 90%
# worst case, 9 cm is over 100% of free speed. Raising this needs a new
# measurement of knee rate and motor current on the robot first.
SWING_HEIGHT_MAX = 6.0
# Whether an enabled terrain check may raise the swing at all. APEX_TERRAIN_SWING=0
# in .env keeps it to stride changes only (the behavior before this existed).
TERRAIN_SWING_ENABLED = os.environ.get('APEX_TERRAIN_SWING', '1') != '0'
# Swing change that justifies a new gait frame (the ladder steps are 0.5 cm).
SWING_RESEND_CM = 0.25

# Must match Pico/pico_main.py STEP_TICK_MS -- used to time the startup ramp.
# 90 ms is set by the 188:1 (30 RPM, 180 deg/s) knee motors. With the 26-step
# gait and its 5-sample swing the knee peaks at ~60% of free speed. One cycle
# is GAIT_STEPS * STEP_TICK_S = 2.34 s and covers 12.4 cm (the 10 cm stride
# over the 21/26 of the cycle each foot is planted), so the crawl walks at
# ~5.3 cm/s.
STEP_TICK_S = 0.090

# Floor on how often the control loop may push a rebuilt gait to the legs.
#
# A frame is 2 + 26*16 + 16 = 434 bytes; at 115200 8N1 that is 37.7 ms of wire
# time per port. The resend trigger (steering moved >5 deg, tilt >1.5 deg,
# stride >0.05) is evaluated every ~10 ms and nothing rate-limited it, so a
# turn or a bit of uneven ground could queue frames faster than the wire could
# carry them. Two failures, both measured in scratchpad/wire_timing.py:
#
#   * under ~30 ms the worker starts the next frame while the previous is still
#     draining, and its reset_output_buffer() (POSIX tcflush) DISCARDS the tail
#     -- including the end marker, which leaves the Pico stuck in is_receiving;
#   * under wire time + one tick (29.3 + 40 ms when this was measured, with
#     the old 20-step frame at the old 40 ms tick) the old firmware never
#     advanced a single gait step, because it reset its step clock on every end
#     marker: 0 steps in 20 s, i.e. the robot stands still while the dashboard
#     says WALKING.
#
# 100 ms keeps steering latency at 10 Hz -- 0.5 cm of travel at 5.3 cm/s -- and
# leaves 2.7x margin over the 37.7 ms wire time of a 26-step frame. The Pico-side staging fix removes the
# floor as well, but this stays as the wire-level backstop and so that
# newer Pi code against un-reflashed firmware degrades rather than freezes.
MIN_GAIT_RESEND_S = 0.10

# Must match Pico/pico_main.py MAX_GAIT_STEPS. The Pico treats an overlong frame
# as a desynced stream and throws the whole thing away, so a frame that exceeds
# this does not degrade -- it silently does nothing. send_entire_gait() refuses
# to transmit past it rather than letting that happen unnoticed. The largest
# legitimate frame is the Stand/Go ramp at RAMP_STEPS + 1.
PICO_MAX_FRAMES = 48
# Cartesian ramp resolution for Stand and Go. steps+1 entries are sent.
RAMP_STEPS = 40

# Zero, not 2.5. Three feet are planted at different points in the stance phase,
# so any downward push commands them to depths spanning ~2.2 cm -- on flat rigid
# ground they cannot all be there, and it becomes body bob or lost contact.
# Raise it only alongside closed-loop FSR contact for uneven terrain.
STANCE_PUSH = 0.0

# How far the body leans toward the supporting tripod before each lift. Without
# it the center of mass rides the support triangle's edge with ~4 mm of margin;
# 2 cm takes that to ~2.2 cm. Costs foot workspace, so do not inflate it.
BODY_SHIFT_CM = 2.0
# During a turn the feet arc off their nominal positions, which the 2 cm lean no
# longer covers -- quadruped_sim --report shows the margin falling to +0.7 cm at
# a full spin. Ramping the lean to 4 cm as the turn tightens restores it to
# +2.6 cm, and the reduced forward stride keeps the joint rate in bounds (79%).
# Straight walking (yaw 0) is untouched -- it still uses BODY_SHIFT_CM exactly.
TURN_BODY_SHIFT_CM = 4.0

# IMU levelling -- an INTEGRATING controller (see the control loop in main()).
#
# The first version fed the measured tilt straight into build_gait with a gain
# of 0.6. That is proportional control on the RESIDUAL: once the legs have
# taken out part of a slope, the IMU reads less tilt, so the next frame asks
# for less correction and the body tips back. On a slope S it settles at
# S / (1 + 0.6) = 62% of the slope still uncorrected, hunting on the way there.
#
# Now the control loop keeps a running correction (level_roll / level_pitch, in
# degrees) and adds LEVEL_KI x the measured tilt to it every LEVEL_PERIOD_S.
# The correction only stops growing when the measured tilt is inside
# LEVEL_DEADBAND_DEG, i.e. when the body is actually level. build_gait is handed
# that accumulated correction, so the gain applied to it is 1.0.
#
# SIGNS ARE STILL UNVERIFIED (ENGINEERING_NOTES, "IMU signs"). An integrator
# with an inverted axis drives itself to the limit instead of settling, so the
# loop watches for exactly that: correction pinned at the limit while the tilt
# it is supposed to remove is still large. It then switches levelling off and
# says so, rather than walking the robot around at full lean.
ATTITUDE_GAIN = 1.0
ATTITUDE_LIMIT_CM = 4.0
LEVEL_KI = 0.15              # fraction of the measured tilt added per update
LEVEL_PERIOD_S = 0.2         # update interval -> ~1.3 s time constant
LEVEL_DEADBAND_DEG = 0.5     # ignore tilt smaller than this (gait sway, noise)
LEVEL_MAX_DEG = 10.0         # clamp on the accumulated correction
LEVEL_RESEND_DEG = 1.0       # correction change that justifies a new gait frame
# With the correction pinned at LEVEL_MAX_DEG, the 4 cm leg-height limit lets
# the legs tilt the body at most ~6.8 deg in pitch (67.5 cm hip spacing) and
# ~8.6 deg in roll (53 cm). An inverted axis on flat ground therefore settles
# at about those tilts, so the fault threshold has to sit below them -- at the
# old 8 deg an inverted PITCH sign could never trip it. Cost: with correct
# signs, a slope steeper than ~11 deg (pitch) / ~13 deg (roll) also trips it
# and levelling turns off until restart.
LEVEL_FAULT_TILT_DEG = 4.0   # see the sign note above
LEVEL_FAULT_S = 3.0

# --- Pi -> Pico link supervision ---
# The serial worker sends this 2-byte marker to every leg whenever it has been
# idle for HEARTBEAT_S. A Pico that hears nothing valid for 1 s (its
# PI_TIMEOUT_MS) stops stepping a cyclic gait and holds. Must match
# HEARTBEAT_MARKER in Pico/pico_main.py.
HEARTBEAT_MARKER = link_frame.HEARTBEAT_CMD   # marker + CRC-16, 4 bytes
HEARTBEAT_S = 0.2
# The heartbeat comes from the serial worker thread, but it has to mean "the
# thing steering the robot is alive". So it is only sent while the control
# loop has completed a pass within this long; a hung loop then lets the
# Picos time out and hold instead of walking on unsteered.
CONTROL_LOOP_STALE_S = 0.5
# Must match FW_VERSION in Pico/pico_main.py. A leg reporting anything else
# (or nothing -- firmware too old to report it) was missed in a reflash; it is
# logged and flagged on the dashboard. Since 20261220 (link protocol 2: frame
# header, CRC-16, sequence number -- see link_frame.py) it is also enforced:
# motion frames go only to a leg that has reported exactly this version, and
# Stand / Go refuse until every leg has. An older Pico would misread the new
# frames, and a newer one would drop the old ones.
# Stand still instead of marching in place after this long with nothing to do
# (see hold_still.py). 0 or None keeps the old march-in-place behaviour.
HOLD_STILL_AFTER_S = HOLD_AFTER_S

EXPECTED_PICO_FW = 20261221

# Event log for the dashboard: the last EVENT_LOG_LEN STALL / CONTACT / ABORTED
# lines, with the time, leg and joint. Codes go into the status message.
EVENT_LOG_LEN = 20
EVENT_KINDS = {'STALL': 1, 'CONTACT': 2, 'ABORTED': 3}
JOINT_CODES = {'roll': 0, 'pitch': 1, 'knee': 2}

# Client link watchdog. The dashboard and the iOS app both poll the robot
# about once a second; stream_server turns those polls into a heartbeat on
# /apex/client/heartbeat. While the robot is walking (or starting to) in
# MANUAL mode and no client has been heard for this long, it settles to the
# stand pose and holds -- a phone that locks, a closed tab or a Wi-Fi drop
# stops the walk instead of leaving it walking with nobody steering.
# AUTONOMOUS runs are exempt: they may legitimately have no client at all.
CLIENT_TIMEOUT_S = 3.0

# Re-identify legs. Heartbeats to the Picos are paused for this long: each
# Pico drops into its Pi-lost state after 1 s of silence (PI_TIMEOUT_MS) and
# then announces LEG,<id>,<homed> every 500 ms, so 2.5 s collects at least
# two announcements from every board. Not walking, so nothing is playing
# that the pause could stop; a standing robot keeps holding its pose.
REID_WINDOW_S = 2.5
# Each Pico reports its measured joint angles every 200 ms (POS line). A report
# older than this is not trusted as "where the leg is now".
LEG_POSE_MAX_AGE_S = 1.0
# Stand refuses to ramp a leg whose measured pose the IK cannot reproduce to
# within this many degrees at any joint (e.g. a knee folded onto the other IK
# branch): the ramp's first entry would not be where the leg is, which is the
# very slam the ramp exists to prevent.
# A reachable pose round-trips through FK/IK to well under 1 deg, so 5 deg is
# generous; 15 allowed a 15 deg first-step jump at full duty.
RAMP_START_TOL_DEG = 5.0

# --- Body-twist steering ---
# Steering is by yawing the body (each foot arcs about the body center), not by
# differential stride length. See ik_and_gait.body_twist_xy_path.
#
# MAX_YAW_PER_CYCLE: commanded body yaw at a full turn, per gait cycle. One
# cycle is GAIT_STEPS * STEP_TICK_S = 2.34 s. The phased crawl over-rotates a
# little, so 10 commanded gives ~12.3 deg/cycle measured in quadruped_sim -->
# ~5.3 deg/s, a 90 deg turn in ~17 s. Turning lays a lateral hip-roll sweep on
# top of the forward gait, which costs stability margin and joint-rate
# headroom, so this is set from quadruped_sim.py --report (spin case), not
# guessed. Raise it only after re-running that.
MAX_YAW_PER_CYCLE = 10.0
# Turn command (deg) at or above which the forward stride collapses to zero
# and the robot spins in place; below it, forward travel and yaw blend into an
# arc. 90 means only a hard LEFT/RIGHT button or a ~180 deg heading reversal
# spins -- moderate heading errors are corrected on the move, which is what the
# obstacle-avoidance planner wants (it commits to gaps 20-40 deg off and needs
# to keep progressing past them, not stop and pirouette).
YAW_FULL_SPIN_DEG = 90.0

# Order of the subsystem-health bitmask published in the status array
# (bit i set = subsystem i came up at boot). The dashboard decodes this to
# show a 'running degraded' banner. Obstacle avoidance is NOT here -- the
# existing avoid_available field already carries it.
# 'tof' (bit 6) is the Arducam ToF camera: up while the terrain worker is
# receiving frames, so it behaves like the IMU or GPS. The live depth PICTURE
# is separate and only streams while a viewer has it open (/tof_feed).
# 'gamepad' (bit 7) is the optional Bluetooth game controller: up while
# gamepad_node.py reports a live link on /apex/gamepad/connected. It is
# OPTIONAL, so a missing controller shows as "not connected" but never counts
# as degraded (the dashboard banner, the iOS and Windows banners, the OLED
# DOWN list and health.ok all skip it).
HEALTH_BITS = ('imu', 'gps', 'compass', 'power', 'camera', 'audio', 'tof', 'gamepad')
OPTIONAL_HEALTH = ('gamepad',)
# gamepad_node publishes its link state about once a second; no message for
# this long (node not running, ROS down) reads as not connected.
GAMEPAD_STALE_S = 3.0

# Magnetic declination at the operating area, degrees, EAST positive. The
# compass measures magnetic north; GPS waypoint bearings -- and the lat/lon you
# copy off Google Maps -- are true north. CompassReader adds this to every
# heading. Look yours up (magnetic-declination.com / NOAA) and set it here;
# northern NJ is about -13 (13 W) in 2026. It is small enough that the closed
# nav loop still converges without it, but every straight leg crabs ~this many
# degrees off course until it is set.
MAGNETIC_DECLINATION_DEG = -13.0

# Under AUTONOMOUS, if the last good compass read is older than this the robot
# holds position instead of driving on a frozen heading (which curves it off
# course while it believes it is tracking). The nav poller runs at 10 Hz.
HEADING_MAX_AGE_S = 3.0
# Likewise for the GPS: a receiver that goes silent leaves has_fix latched True
# with a frozen lat/lon, so bearing-to-waypoint stops changing. GGA is 1 Hz;
# allow a few missed sentences before treating the fix as stale.
GPS_FIX_MAX_AGE_S = 5.0
# ToF camera: the worker reads ~30 fps; no new frame for this long means the
# camera or its CSI link died, and the 'tof' subsystem reports offline.
TOF_MAX_AGE_S = 2.0
# Picos report currents every 200 ms; older than this shows as "no data".
MOTOR_CURRENT_MAX_AGE_S = 1.0
# 3S pack (VBAT lines, averaged). Separate from LOW_VOLT_THRESHOLD, which is
# the 5 V rail. Warn at 3.5 V/cell. At 3.3 V/cell, once it has stayed that low
# for PACK_CUTOFF_HOLD_S (so a load sag mid-stride doesn't trip it), stop
# walking and hold the stand pose under power -- the robot stays up, it just
# stops going anywhere -- and Go is refused until the pack recovers.
PACK_LOW_MV = 10500
PACK_CUTOFF_MV = 9900
PACK_CUTOFF_HOLD_S = 3.0
# low_battery.wav is ~0.65 s. It repeats faster as the pack gets worse.
PACK_LOW_AUDIO_EVERY_S = 10.0
PACK_CUTOFF_AUDIO_EVERY_S = 3.0

class PiQuadrupedController(Node):
    def __init__(self):
        super().__init__('pi5_main_node')
        
        # --- ROS 2 Publishers & Subscribers ---
        self.joint_pub = self.create_publisher(Float32MultiArray, '/apex/kinematics/joint_targets', 10)
        self.gamepad_sub = self.create_subscription(Bool, '/apex/gamepad/connected', self.gamepad_callback, 10)
        self.dir_sub = self.create_subscription(Int32, '/apex/navigation/cmd_dir', self.direction_callback, 10)
        self.nav_mode_sub = self.create_subscription(Bool, '/apex/navigation/nav_mode', self.nav_mode_callback, 10)
        self.avoid_sub = self.create_subscription(Bool, '/apex/vision/cmd_avoid', self.avoid_callback, 10)
        self.terrain_sub = self.create_subscription(Bool, '/apex/terrain/cmd_enable', self.terrain_callback, 10)
        # Route editing from the dashboard. Flat [lat0, lon0, lat1, lon1, ...];
        # an empty array is a valid message meaning "no route", which parks the
        # robot at the next AUTONOMOUS pass rather than leaving a stale one.
        # Float64: a float32 latitude near 40 deg only resolves ~4e-6 deg
        # (~0.4 m), which is lost precision on every waypoint. Must match the
        # publisher in stream_server.py.
        self.waypoints_sub = self.create_subscription(
            Float64MultiArray, '/apex/navigation/waypoints', self.waypoints_callback, 10)
        # Route transport from the dashboard: 1 START, 2 PAUSE, 3 STOP. Separate
        # from nav_mode (the master MANUAL/AUTONOMOUS switch) so Start can also
        # rewind the route and Pause can hold without leaving autonomous mode.
        self.nav_cmd_sub = self.create_subscription(
            Int32, '/apex/navigation/nav_cmd', self.nav_cmd_callback, 10)

        # --- Homing / stand / go / stop / per-leg debug deactivation, driven
        # from the web dashboard ---
        self.home_leg_sub = self.create_subscription(Int32, '/apex/homing/cmd_home_leg', self.home_leg_callback, 10)
        self.stand_sub = self.create_subscription(Bool, '/apex/homing/cmd_stand', self.stand_callback, 10)
        self.go_sub = self.create_subscription(Bool, '/apex/homing/cmd_go', self.go_callback, 10)
        self.stop_sub = self.create_subscription(Bool, '/apex/homing/cmd_stop', self.stop_callback, 10)
        self.deactivate_leg_sub = self.create_subscription(
            Int32, '/apex/homing/cmd_deactivate_leg', self.deactivate_leg_callback, 10)
        self.reactivate_leg_sub = self.create_subscription(
            Int32, '/apex/homing/cmd_reactivate_leg', self.reactivate_leg_callback, 10)
        self.reidentify_sub = self.create_subscription(
            Bool, '/apex/homing/cmd_reidentify', self.reidentify_callback, 10)
        self.manual_hold_sub = self.create_subscription(
            Bool, '/apex/navigation/manual_hold', self.manual_hold_callback, 10)
        self.client_heartbeat_sub = self.create_subscription(
            Bool, '/apex/client/heartbeat', self.client_heartbeat_callback, 10)
        self.homing_status_pub = self.create_publisher(Int32MultiArray, '/apex/homing/status', 10)

        # --- Hardware Serial Setup ---
        self.pico_ports = ['/dev/ttyAMA0', '/dev/ttyAMA2', '/dev/ttyAMA3', '/dev/ttyAMA4']
        self.ser_list = []
        self.rx_buffers = []
        self.port_by_leg = {}   # leg id -> serial, filled from Pico announcements
        self.init_serial_ports()
        self.end_marker = b'\xFF' * 16          # gait: Pico loops the buffer
        self.oneshot_end_marker = b'\xFE' * 16  # recovery: Pico holds the final step
        self.home_marker = link_frame.HOME_CMD          # zero one leg's encoder to HOME_POSE
        self.relax_marker = link_frame.RELAX_CMD         # cut holding torque, keep encoder tracking
        self.heartbeat_marker = HEARTBEAT_MARKER  # "the Pi is alive" (see HEARTBEAT_S)
        self.tx_seq = link_frame.SeqCounter()     # frame sequence number, per serial port

        # --- Sub-Engine Initializations (Standardized to Centimeters) ---
        self.ik_engine = InverseKinematics({'a': 9.65, 'b': 26.84, 'c': 24.37})
        self.path_gen = GaitPath()
        self.recovery_engine = RecoveryPath(self.ik_engine)
        # RecoveryPath hard-codes its target height (36.0). Tie it to
        # STAND_HEIGHT so changing the stand height cannot leave an aborted leg
        # recovering to a different height from the other three.
        self.recovery_engine.home_z = STAND_HEIGHT

        # Default straight-ahead gait (fwd 10 cm/cycle, no yaw), already in
        # per-leg format. Kept as a reference only: nothing sends it. Go builds
        # its gait from the live command (engage_walking / gait_for_command).
        self.all_angles = self.build_gait(10.0, 0.0)

        # Static, feet-under-hips pose, identical for all four legs for the same
        # reason HOME_POSE is: the per-joint reverse flags handle the mirroring.
        stand_ik = self.ik_engine.calculate(0.0, 0.0, STAND_HEIGHT)
        self.stand_pose = (stand_ik.roll, stand_ik.pitch, stand_ik.knee)

        # --- Homing / stand / walk gating ---
        # No leg starts homed, so request_stand()/engage_walking() refuse to run
        # until the operator has homed every leg from the web UI. This is the
        # actual answer to "how does firmware know a leg is at HOME_POSE" --
        # it doesn't, the human says so by pressing the button.
        self.homed = {leg_id: False for leg_id in LEG_ORDER}
        self.standing = False
        self.walking_enabled = False

        # Latest measured joint angles per leg, from each Pico's POS line:
        # leg_id -> (monotonic time, (roll, pitch, knee)). This is what lets
        # Stand ramp each leg from where it really is.
        self.leg_pose = {}
        # Running total of encoder decode errors each Pico has reported.
        self.enc_errors = {}
        # From the POS line too: firmware version (-1 = too old to report one)
        # and tracking error, target minus measured, deg (None = not reported).
        self.leg_fw = {}
        self.leg_track_err = {}
        self._fw_warned = {}
        # Link protocol 2 health, per leg: (ok frames, bad frames, sequence gaps,
        # reason of the last bad frame), as last reported by that Pico's LINK line.
        self.link_stats = {}
        # monotonic time each UART last delivered a complete line, by port name.
        self.port_last_heard = {}
        # [valid, roll*10, pitch*10] from the IMU, refreshed by the control loop
        # for the dashboard (it is shown even when the robot is not walking).
        self.imu_readout = [0, 0, 0]
        # [distance to the active waypoint dm, GPS HDOP*100, vision inference ms,
        #  Pi CPU temperature*10 (deg C), Pi throttle flags], -1 = no data.
        # Refreshed by the control loop just before each status publish.
        self.extra_readout = [-1, -1, -1, -1, -1]
        # (unix time s, kind code, leg id or -1, joint code or -1), newest last.
        self.events = deque(maxlen=EVENT_LOG_LEN)
        # Manual hold-in-place (march in place), from the dashboard / app.
        self.manual_hold = False
        # monotonic time a dashboard / app client was last heard, or None.
        self.client_seen_t = None
        # Re-identify legs: monotonic start time while one is running, and the
        # map being built from fresh announcements (see request_reidentify).
        self.reid_started = None
        self.reid_map = {}
        # True once anything has been sent that could have moved a leg away
        # from the pose it was homed in (a motion frame, a recovery, a Stop,
        # which lets it sag). Only matters against firmware that sends no POS
        # line: HOME_POSE is then a valid ramp start ONLY while this is False.
        self.moved_since_home = {leg_id: False for leg_id in LEG_ORDER}

        # Debug/testing only: a deactivated leg is still fully computed every
        # gait tick (nothing about the loop changes), it just never receives
        # the resulting wire signal, so it holds whatever it was last told
        # while the other three keep walking normally.
        self.deactivated_legs = set()

        # Latest motor currents per leg, from each Pico's CUR line: leg_id ->
        # (monotonic time, [roll R, roll L, pitch R, pitch L, knee R, knee L] mA,
        # -1 where that joint's ADC reads as dead). Dashboard display only.
        self.motor_currents = {}
        # Latest pack voltage per leg, from the Picos whose ADC has the CH6
        # divider (one per board, so normally two): leg_id -> (monotonic time,
        # mV), mV = -1 when that ADC reads as dead.
        self.pack_voltage = {}

        # Live position/heading for the dashboard's GPS readout, refreshed by
        # the control loop: [has_fix, satellites, lat*1e7, lon*1e7,
        # heading*10 (true north, filtered; -1 = no compass)]. Replaced as a
        # whole list, so a reader never sees half an update.
        self.nav_readout = [0, 0, 0, 0, -1]
        # [valid, current mA, voltage mV] from the INA226, set by the control loop.
        self.power_readout = [0, 0, 0]

        # System State Tracking Management
        self.current_mode = RobotMode.MANUAL
        self.current_activity = RobotActivity.NORMAL
        # Pause holds position (march in place) while staying in AUTONOMOUS, so
        # Resume picks the route straight back up. Only nav_cmd_callback and the
        # control loop touch it.
        self.nav_paused = False
        self.last_sent_direction = 0
        self.last_sent_pitch = 0.0
        self.last_sent_roll = 0.0
        self.last_sent_stride_scale = 1.0
        self.last_sent_swing = SWING_HEIGHT
        self.target_direction = 0
        # The command the control loop would send right now, published every
        # pass whether or not the robot is walking. Go starts from this, not
        # from a gait built at boot (see engage_walking).
        self.cmd_direction = 0
        self.cmd_stride_scale = 1.0
        self.cmd_swing_height = SWING_HEIGHT
        # (deadline, gait) while Go's ramp is playing. The serial worker starts
        # the cyclic gait at the deadline unless Stop, Stand, a recovery or a
        # reset clears it first.
        self.walk_pending = None
        # monotonic time of the control loop's last pass; None until main()
        # starts it. See CONTROL_LOOP_STALE_S.
        self.control_loop_t = None
        self.filtered_heading = 0.0

        # --- Vision obstacle avoidance ---
        # Kept in its own fields rather than as another RobotState value on
        # purpose. That enum already conflates operating mode (MANUAL/
        # AUTONOMOUS) with transient activity (RECOVERY), which ENGINEERING_NOTES
        # flags as the cause of three separate bugs -- and avoidance is
        # orthogonal to both anyway: it modifies the steering command in either
        # mode without changing which mode is active.
        # Set by main() once it exists; the dashboard edits the route through
        # this rather than main() owning it privately.
        self.nav_engine = None

        self.avoider = None          # set by main() once the camera exists
        # {name: bool} filled by main() from the boot sequence. Missing keys
        # read as healthy, so an older main() reports all-ok rather than
        # tripping a false alarm on the dashboard.
        self.subsystem_health = {}
        # Game controller link, fed by gamepad_callback; main() folds it into
        # subsystem_health['gamepad'] with a staleness check.
        self.gamepad_up = False
        self.gamepad_seen_t = 0.0
        self.avoid_enabled = False
        self.avoid_state_code = 0    # AvoidState.CODES value, for the dashboard
        self.avoid_steer = 0.0
        self.avoid_stride_scale = 1.0

        # --- ToF terrain check (tof_terrain.py) ---
        # Same pattern as avoidance: its own fields, toggled from the
        # dashboard, only ever SLOWS the robot. OFF at boot unless
        # APEX_TERRAIN=1 in .env, so plain walking tests are unaffected.
        self.terrain = None          # set by main() once the ToF camera is up
        self.terrain_enabled = os.environ.get('APEX_TERRAIN', '0') == '1'
        self.terrain_state_code = 0  # TerrainState.CODES value
        self.terrain_stride_scale = 1.0
        self.terrain_side_code = 0   # TerrainState.SIDE_CODES value
        self.terrain_leg_codes = [0, 0, 0, 0]   # Foothold.CODES, LEG_ORDER

        # --- Background Serial Worker Thread Management ---
        self.serial_lock = threading.Lock()
        self.gait_update_queue = None
        self.emergency_queue = None
        # FIFO of (marker_bytes, [(leg_id, serial), ...]) jobs -- Home (one leg)
        # and Stop (all legs) both go through this, so every wire write still
        # comes from the single worker thread.
        self.command_queue = []
        self.is_running = True
        
        self.gait_worker_thread = threading.Thread(target=self._gait_serial_worker, daemon=True)
        self.gait_worker_thread.start()

    def init_serial_ports(self):
        """Initializes connection to all 4 leg Picos."""
        for port in self.pico_ports:
            try:
                s = serial.Serial(port, baudrate=115200, timeout=0.1)
                self.ser_list.append(s)
                self.rx_buffers.append(b'')
                self.get_logger().info(f"UART setup successful: {port}")
            except Exception as e:
                self.get_logger().error(f"Failed to open {port}: {e}")

    def read_pico_lines(self):
        """Drains every Pico UART without blocking, returning [(serial, line), ...].

        readline() is unusable here: in_waiting > 0 does not mean a full line is
        present, so a partial one blocks for the whole 0.1s timeout -- up to 0.4s
        across four ports, inside a loop that is meant to run at 100Hz.
        """
        messages = []
        for idx, s in enumerate(self.ser_list):
            try:
                pending = s.in_waiting
                if pending:
                    self.rx_buffers[idx] += s.read(pending)
                while b'\n' in self.rx_buffers[idx]:
                    raw, self.rx_buffers[idx] = self.rx_buffers[idx].split(b'\n', 1)
                    line = raw.decode('utf-8', errors='ignore').strip()
                    if line:
                        messages.append((s, line))
                        self.port_last_heard[s.port] = time.monotonic()
            except Exception as e:
                self.get_logger().error(f"Serial read error on {s.port}: {e}")
        return messages

    def build_gait(self, fwd_stride, yaw_deg, roll_tilt=0.0, pitch_tilt=0.0,
                   height_z=STAND_HEIGHT, body_shift_cm=BODY_SHIFT_CM,
                   swing_height=None):
        """Builds a [step][leg_id][roll, pitch, knee, is_swing] matrix for a body
        twist: the robot advances `fwd_stride` cm and yaws `yaw_deg` degrees
        (CCW / turning left positive) per gait cycle.

        `body_shift_cm` is the lift-phase lean toward the supporting tripod;
        the caller raises it above BODY_SHIFT_CM while turning (see
        TURN_BODY_SHIFT_CM) because the arced feet need more margin.

        Steering is by yaw, not differential stride -- each foot arcs about the
        body center (see ik_and_gait.body_twist_xy_path), which is what pulls the
        hip-roll joint into the turn. `yaw_deg == 0` reproduces the old
        straight-line gait exactly.

        On top of the twist:

          * body sway, phased with the lift sequence, so the center of mass stays
            inside the support triangle instead of riding its edge;
          * differential leg height from the IMU, which actually levels the body
            (a common offset on all four legs only translates it).

        The second axis is ordered by LEG_ORDER, which is how
        _gait_serial_worker indexes it.
        """
        offsets = phase_offsets(GAIT_STEPS, SWING_STEPS)
        # swing_height: None (or anything not a finite number) is the normal
        # SWING_HEIGHT; otherwise it is held between SWING_HEIGHT and
        # SWING_HEIGHT_MAX, the knee-speed ceiling, whoever asked.
        if swing_height is None or not math.isfinite(swing_height):
            swing = SWING_HEIGHT
        else:
            swing = max(SWING_HEIGHT, min(SWING_HEIGHT_MAX, float(swing_height)))
        dz = attitude_height_offsets(roll_tilt, pitch_tilt,
                                     gain=ATTITUDE_GAIN, limit_cm=ATTITUDE_LIMIT_CM)
        yaw_rad = math.radians(yaw_deg)

        xy_by_leg = {
            leg_id: body_twist_xy_path(
                HIP_POSITIONS[leg_id], LEG_SIGN_X[leg_id], LEG_SIGN_Y[leg_id],
                num_steps=GAIT_STEPS, swing_fraction=SWING_FRACTION,
                fwd_cm=fwd_stride, yaw_rad=yaw_rad,
                center_height_z=height_z + dz[leg_id],
                swing_height=swing, stance_push=STANCE_PUSH,
            )
            for leg_id in LEG_ORDER
        }
        # Airborne buffer indices, from the path itself (the same for every
        # leg: the swing flag depends only on the phase).
        swing_steps = [i for i, step in enumerate(xy_by_leg[LEG_FL]) if step[3]]
        shift = body_shift_profile(swing_steps, offsets, GAIT_STEPS, body_shift_cm)

        per_leg = {}
        for leg_id in LEG_ORDER:
            path = apply_body_shift(xy_by_leg[leg_id], leg_id, offsets, shift, GAIT_STEPS)
            per_leg[leg_id] = GaitIK(self.ik_engine, path).get_gait_ik()

        num_steps = len(per_leg[LEG_FL])
        return [[per_leg[leg_id][i] for leg_id in LEG_ORDER] for i in range(num_steps)]

    def build_ramp(self, start_pose, target_by_leg, steps=RAMP_STEPS):
        """One-shot Cartesian ramp into a per-leg target, e.g. the stand pose,
        or the gait's first step. `start_pose` is either one joint pose shared
        by all four legs, or a {leg_id: pose} dict when each leg starts
        somewhere different (Stand, from the measured poses).
        target_by_leg entries may carry a trailing is_swing flag (gait frames
        do) -- cartesian_ramp only looks at the first three.
        """
        def _start(leg_id):
            return start_pose[leg_id] if isinstance(start_pose, dict) else start_pose
        ramp = {
            leg_id: cartesian_ramp(self.ik_engine, _start(leg_id),
                                   target_by_leg[leg_id], steps=steps)
            for leg_id in LEG_ORDER
        }
        num_steps = len(ramp[LEG_FL])
        return [[ramp[leg_id][i] for leg_id in LEG_ORDER] for i in range(num_steps)]

    def home_leg_callback(self, msg):
        self.request_home_leg(msg.data)

    def stand_callback(self, msg):
        if msg.data:
            self.request_stand()

    def go_callback(self, msg):
        if msg.data:
            self.engage_walking()

    def stop_callback(self, msg):
        if msg.data:
            self.request_stop()

    def deactivate_leg_callback(self, msg):
        self.request_deactivate_leg(msg.data)

    def reactivate_leg_callback(self, msg):
        self.request_reactivate_leg(msg.data)

    def request_home_leg(self, leg_id):
        """Queues the wire command that zeroes one leg's encoders to HOME_POSE
        where it currently, physically is. Fire-and-forget: the Pico's
        HOMED,<id> ack, picked up by read_pico_lines() in the main loop, is
        what actually flips self.homed[leg_id].
        """
        if leg_id not in LEG_ORDER:
            self.get_logger().error(f"Cannot home unknown leg id {leg_id}")
            return
        # Homing declares "this leg is at HOME_POSE now". Mid-walk or standing
        # that is false, and the next frame drives the leg from a wrong zero
        # (simulated: 112 deg slam). Only allowed once the robot is stopped.
        with self.serial_lock:
            busy = (self.standing or self.walking_enabled or self.walk_pending is not None
                    or self.current_activity == RobotActivity.RECOVERY
                    or self.reid_started is not None)
        if busy:
            self.get_logger().error(
                f"Refusing to home {LEG_NAMES.get(leg_id, leg_id)}: the robot is standing "
                "or walking. Press Stop, support the robot, place the leg in the home "
                "pose by hand, then home it.")
            return
        s = self.port_by_leg.get(leg_id)
        if s is None:
            self.get_logger().error(
                f"Cannot home {LEG_NAMES.get(leg_id, leg_id)}: leg not identified yet.")
            return
        with self.serial_lock:
            self.command_queue.append((self.home_marker, [(leg_id, s)]))

    def request_stop(self):
        """Ends the active walk and cuts holding torque on every identified
        leg -- no active power, but the Pico's encoder ISR keeps counting
        regardless, so re-homing is NOT required to resume.

        This does not lower the robot into any kind of resting pose first. If
        it is standing or walking under its own weight when this is sent, the
        legs will sag or the robot may collapse the instant power is cut --
        there is no sit-down sequence. Safe once it is off the ground or
        otherwise supported; use with that in mind while it's load-bearing.
        """
        with self.serial_lock:
            self.walking_enabled = False
            self.walk_pending = None
            self.standing = False
            # Unpowered legs sag, so they are no longer where they were homed.
            for leg_id in LEG_ORDER:
                self.moved_since_home[leg_id] = True
            targets = self.active_legs()
            if targets:
                self.command_queue.append((self.relax_marker, targets))

    def request_deactivate_leg(self, leg_id):
        """Debug/testing only: the gait loop keeps computing this leg's path
        exactly as before, it just stops being written to the wire, so the
        Pico holds whatever it was last told while the other three keep
        walking. Does not touch self.homed -- deactivating and reactivating a
        leg never requires re-homing it.
        """
        if leg_id not in LEG_ORDER:
            self.get_logger().error(f"Cannot deactivate unknown leg id {leg_id}")
            return
        with self.serial_lock:
            self.deactivated_legs.add(leg_id)

    def request_reactivate_leg(self, leg_id):
        if leg_id not in LEG_ORDER:
            return
        with self.serial_lock:
            self.deactivated_legs.discard(leg_id)

    def settle_to_stand(self):
        """Direct one-shot move of all four legs to the stand pose, for when the
        robot is ALREADY up and we just want it to stop moving and hold.

        No Cartesian ramp: mid-walk the legs are moving, so the last POS report
        (up to 200 ms old) is not where they are by the time a ramp would start.
        Same reasoning -- and the same 2-entry one-shot
        buffer -- as the neutral move handle_recovery sends the non-aborting
        legs. Measured worst case from any walking-gait pose (15 cm steering
        stride, body shift on) is 16.3 deg at a joint / 9.2 cm at the foot,
        against 105.6 deg / 68.6 cm for a HOME_POSE ramp from the same place.

        Two identical entries, not one, because the Pico skips index 0 of every
        buffer -- it advances to index 1 on the first tick (see the "stale
        target for one tick" note in ENGINEERING_NOTES).
        """
        if not self._send_stand_hold():
            return False
        with self.serial_lock:
            self.standing = True
            self.walking_enabled = False
        self.get_logger().info("Settling to stand pose; walking stopped.")
        return True

    def _send_stand_hold(self):
        """Queue the 2-entry one-shot that sends every HOMED leg to the stand
        pose and holds it there. Does not touch standing/walking_enabled."""
        with self.serial_lock:
            self.walk_pending = None    # a Go ramp in progress must not turn into a walk
        hold = list(self.stand_pose) + [0.0]
        frame = [[list(hold) for _ in LEG_ORDER] for _ in range(2)]
        return self.send_entire_gait(frame, cycle=False)

    def stand_start_poses(self):
        """{leg_id: joint pose to ramp from} for Stand, or (None, reason).

        Uses each leg's measured pose (the Pico's POS report) when it is fresh.
        That makes Stand correct from ANY starting point: straight after
        homing, after a Stop has let the legs sag, after a stall recovery, or
        when Stand is pressed a second time while already standing. The old
        code always ramped from HOME_POSE, so every one of those cases except
        the first began by commanding the legs back toward HOME_POSE (roll 90,
        knee 180) at full duty.

        Against firmware that sends no POS line, HOME_POSE is still accepted --
        but only for a leg nothing has been sent to since it was homed.
        """
        now = time.monotonic()
        starts = {}
        with self.serial_lock:
            poses = dict(self.leg_pose)
            moved = dict(self.moved_since_home)
        for leg_id in LEG_ORDER:
            entry = poses.get(leg_id)
            name = LEG_NAMES.get(leg_id, leg_id)
            if entry is not None and now - entry[0] <= LEG_POSE_MAX_AGE_S:
                pose = entry[1]
                # Would the ramp really start where the leg is?
                fk = self.ik_engine.calculate_fk(*pose)
                back = self.ik_engine.calculate(*fk).as_tuple()
                worst = max(abs(a - b) for a, b in zip(pose, back))
                if worst > RAMP_START_TOL_DEG:
                    return None, (f"{name} is at roll {pose[0]:.0f}, pitch {pose[1]:.0f}, "
                                  f"knee {pose[2]:.0f} deg, which the IK cannot ramp from "
                                  f"({worst:.0f} deg off). Stop, reposition and re-home it.")
                starts[leg_id] = pose
            elif not moved[leg_id]:
                starts[leg_id] = HOME_POSE
            else:
                return None, (f"no fresh position report from {name}, and it has moved "
                              "since it was homed. Re-home every leg before Stand.")
        return starts, None

    def request_stand(self):
        """Bring the robot to the static stand pose.

        From rest this is a Cartesian ramp out of HOME_POSE. If the robot is
        already walking it is a direct settle instead -- ramping from HOME_POSE
        here would first command the legs to straighten (roll 90, knee 180),
        a 105 deg / 68.6 cm lurch at full duty, which is precisely the slam the
        whole Home -> Stand -> Go sequence exists to prevent. Nothing gated
        that before: the dashboard leaves STAND enabled while walking.

        Refuses unless every leg has been homed either way -- otherwise the ramp
        starts from a pose the firmware only assumes, which is what homing
        exists to establish.
        """
        if not all(self.homed.values()):
            self.get_logger().error("Refusing to stand: not every leg is homed yet.")
            return False
        not_ready = self._legs_not_ready()
        if not_ready:
            self.get_logger().error(
                f"Refusing to stand: {', '.join(not_ready)} has not reported Pico firmware "
                f"{EXPECTED_PICO_FW} (link protocol 2). Flash every Pico with the matching "
                "firmware, or wait a second if the robot was only just powered.")
            return False
        if self.reid_started is not None:
            self.get_logger().error("Refusing to stand: legs are being re-identified.")
            return False
        with self.serial_lock:
            self.walk_pending = None    # Stand during Go's ramp cancels the walk
        if self.walking_enabled:
            return self.settle_to_stand()
        starts, why_not = self.stand_start_poses()
        if starts is None:
            self.get_logger().error(f"Refusing to stand: {why_not}")
            return False
        target = {leg_id: self.stand_pose for leg_id in LEG_ORDER}
        ramp = self.build_ramp(starts, target)
        if not self.send_entire_gait(ramp, cycle=False):
            return False
        with self.serial_lock:
            self.standing = True
            self.walking_enabled = False
        return True

    def gait_entry_pose(self, gait):
        """{leg_id: first frame that leg will actually be commanded} for a cyclic gait.

        NOT gait[0] for every leg. _gait_serial_worker rotates each leg's buffer
        by phase_offsets(), so leg L's Pico receives gait[offsets[L]][L] at its
        buffer position 0 -- buffer index j for leg L is global tick j - offset_L,
        which is exactly what apply_body_shift() assumes.

        Ramping all four legs to gait[0] instead put them at four DIFFERENT
        global ticks at once, an attitude the body never actually holds, and the
        first cyclic tick then snapped each one to its real phase: measured 11.0,
        11.4 and 21.5 deg at a joint for FR/RR/RL, i.e. a planted foot yanked
        7.1, 6.9 and 13.2 cm sideways in a single tick against 0.67 cm of
        normal stance travel. All four feet are on the ground at that moment, so
        the legs fight each other through the frame at full duty. FL was the only
        leg the old ramp aimed at correctly, because its offset is 0.
        """
        offsets = phase_offsets(len(gait))
        return {leg_id: gait[offsets[leg_id] % len(gait)][leg_id]
                for leg_id in LEG_ORDER}

    def gait_for_command(self, direction, stride_scale, roll_tilt=0.0, pitch_tilt=0.0,
                         swing_height=None):
        """Gait for a turn command and stride scale. The one mapping used both
        by the control loop's re-sends and by Go's first frame, so the two can
        never disagree.

        direction is + for a right turn: RIGHT on the dashboard is +90, and
        Navigator returns a positive heading error when the waypoint is
        clockwise of the current heading. It maps to a yaw rate plus a forward
        stride that tapers to zero as the turn tightens -- a large heading
        error spins in place, a small one arcs while walking.

        stride_scale is 1.0 unless something is slowing or halting the robot
        (0.0 = march in place, still standing -- NOT the dashboard STOP). It
        scales forward travel only: BLOCKED already sends direction 0 (so yaw
        is 0 anyway), and ESCAPE wants a real spin, not one throttled to a
        third by its low stride_scale.

        swing_height is None (the normal SWING_HEIGHT) unless the ToF terrain
        check asked for a higher swing to clear something in a foot's path;
        build_gait bounds it.
        """
        fwd_stride, yaw_deg = self.command_motion(direction, stride_scale)
        # Lean harder into the support tripod as the turn tightens.
        turn_frac = abs(yaw_deg) / MAX_YAW_PER_CYCLE
        body_shift_cm = (BODY_SHIFT_CM
                         + (TURN_BODY_SHIFT_CM - BODY_SHIFT_CM) * turn_frac)
        return self.build_gait(fwd_stride, yaw_deg, roll_tilt=roll_tilt,
                               pitch_tilt=pitch_tilt, body_shift_cm=body_shift_cm,
                               swing_height=swing_height)

    @staticmethod
    def command_motion(direction, stride_scale):
        """(forward stride cm, yaw deg per cycle) for a turn command -- the
        mapping gait_for_command builds from. Split out so the ToF terrain
        odometry integrates exactly what the legs were sent."""
        d = max(-90.0, min(90.0, float(direction)))
        spin_frac = min(1.0, abs(d) / YAW_FULL_SPIN_DEG)
        fwd_stride = 10.0 * stride_scale * (1.0 - spin_frac)
        # Negate: +d (turn right / clockwise) is a negative (clockwise) yaw in
        # the math frame body_twist_xy_path uses.
        yaw_deg = -MAX_YAW_PER_CYCLE * spin_frac * math.copysign(1.0, d)
        return fwd_stride, yaw_deg

    def engage_walking(self):
        """Ramps from the stand pose into the gait's first frame; the serial
        worker then starts the continuous cyclic walk when the ramp is done.
        Refuses unless the robot is already standing (which itself requires
        every leg homed) -- Home and Stand exist so this never has to guess
        where the legs physically are.

        The gait is built from the control loop's CURRENT command
        (cmd_direction / cmd_stride_scale), and last_sent_* are set to match.
        It used to be the straight full-stride gait built once at boot, with
        last_sent_* left from the previous walk -- so if the loop was holding
        stride 0 (avoidance BLOCKED, nav paused, no GPS fix, route done), it
        saw no change to re-send and the robot walked off at full stride.

        Returns at once instead of sleeping through the ramp. The sleep ran
        inside a ROS callback, and every callback shares one mutually
        exclusive group, so a STOP pressed during Go's ~3.8 s ramp waited for
        it to finish -- and an abort during it was then overridden by the
        walk starting anyway. Stop, Stand, a recovery or a Pico reset now
        cancel the pending walk (walk_pending) before it starts.
        """
        with self.serial_lock:
            if self.walking_enabled or self.walk_pending is not None:
                return True
        if not (self.standing and all(self.homed.values())):
            self.get_logger().error("Refusing to walk: home every leg and Stand first.")
            return False
        not_ready = self._legs_not_ready()
        if not_ready:
            self.get_logger().error(
                f"Refusing to walk: {', '.join(not_ready)} has not reported Pico firmware "
                f"{EXPECTED_PICO_FW}.")
            return False
        if self.reid_started is not None:
            self.get_logger().error("Refusing to walk: legs are being re-identified.")
            return False
        pack_mv = self.pack_voltage_mv()
        if 0 <= pack_mv < PACK_CUTOFF_MV:
            self.get_logger().error(
                f"Refusing to walk: pack at {pack_mv / 1000:.2f} V, below the "
                f"{PACK_CUTOFF_MV / 1000:.1f} V cutoff. Charge the battery.")
            return False

        with self.serial_lock:
            direction = self.cmd_direction
            stride_scale = self.cmd_stride_scale
            swing_height = self.cmd_swing_height
        gait = self.gait_for_command(direction, stride_scale, swing_height=swing_height)
        ramp = self.build_ramp(self.stand_pose, self.gait_entry_pose(gait))
        if not self.send_entire_gait(ramp, cycle=False):
            return False
        with self.serial_lock:
            self.walk_pending = (time.monotonic() + (len(ramp) - 1) * STEP_TICK_S + 0.2, gait)
            self.last_sent_direction = direction
            self.last_sent_stride_scale = stride_scale
            self.last_sent_swing = swing_height
            self.last_sent_roll = 0.0
            self.last_sent_pitch = 0.0
        return True

    def record_motor_currents(self, line):
        """Stores a 'CUR,<leg>,<6 x mA>' line. True if the line was consumed."""
        if not line.startswith("CUR,"):
            return False
        try:
            parts = [int(p) for p in line.split(',')[1:]]
        except ValueError:
            return True
        if len(parts) == 7 and parts[0] in LEG_NAMES:
            with self.serial_lock:
                self.motor_currents[parts[0]] = (time.monotonic(), parts[1:])
        return True

    def record_pack_voltage(self, line):
        """Stores a 'VBAT,<leg>,<mV>' line. True if the line was consumed."""
        if not line.startswith("VBAT,"):
            return False
        try:
            parts = [int(p) for p in line.split(',')[1:]]
        except ValueError:
            return True
        if len(parts) == 2 and parts[0] in LEG_NAMES:
            with self.serial_lock:
                self.pack_voltage[parts[0]] = (time.monotonic(), parts[1])
        return True

    def pack_voltage_mv(self):
        """Pack voltage in mV: the mean of every leg's valid reading from the
        last MOTOR_CURRENT_MAX_AGE_S (same 200 ms schedule as CUR). Every board
        measures the same common B+, so the readings should agree within
        calibration. -1 if no leg has a fresh valid reading."""
        now = time.monotonic()
        with self.serial_lock:
            entries = list(self.pack_voltage.values())
        fresh = [mv for t, mv in entries
                 if mv >= 0 and now - t <= MOTOR_CURRENT_MAX_AGE_S]
        if not fresh:
            return -1
        return int(round(sum(fresh) / len(fresh)))

    def record_leg_pose(self, line):
        """Stores a 'POS,<leg>,<roll>,<pitch>,<knee>,<enc errors>,<homed>,<fw>,
        <roll err>,<pitch err>,<knee err>' line (the last four are optional, for
        older firmware). True if the line was consumed.

        Besides the angles, the trailing <homed> flag is the Pico's own view of
        whether it still has its encoder zero, and it is reconciled with ours:

          * Pico says 0, we say homed  -> the board RESET mid-run (brownout,
            watchdog, crash). Its angles now mean nothing; see _leg_lost_home.
          * Pico says 1, we say not    -> this process restarted while the
            Picos kept running. Their zero is still good, so take it back
            rather than forcing a re-home.
        """
        if not line.startswith("POS,"):
            return False
        parts = line.split(',')
        try:
            leg_id = int(parts[1])
            pose = (float(parts[2]), float(parts[3]), float(parts[4]))
            errs = int(parts[5]) if len(parts) > 5 else 0
            pico_homed = bool(int(parts[6])) if len(parts) > 6 else None
            fw = int(parts[7]) if len(parts) > 7 else -1
            track = (tuple(float(v) for v in parts[8:11])
                     if len(parts) > 10 else None)
        except (IndexError, ValueError):
            return True
        if leg_id not in LEG_NAMES or not all(math.isfinite(v) for v in pose):
            return True
        if track is not None and not all(math.isfinite(v) for v in track):
            track = None

        lost = restored = False
        with self.serial_lock:
            self.leg_pose[leg_id] = (time.monotonic(), pose)
            prev_errs = self.enc_errors.get(leg_id, 0)
            self.enc_errors[leg_id] = errs
            self.leg_fw[leg_id] = fw
            self.leg_track_err[leg_id] = track
            fw_news = fw != EXPECTED_PICO_FW and self._fw_warned.get(leg_id) != fw
            if fw_news:
                self._fw_warned[leg_id] = fw
            if pico_homed is False and self.homed[leg_id]:
                lost = True
            elif pico_homed is True and not self.homed[leg_id]:
                self.homed[leg_id] = True
                # Where it has been since is unknown, so never fall back to
                # assuming HOME_POSE for it.
                self.moved_since_home[leg_id] = True
                restored = True
        if fw_news:
            self.get_logger().error(
                f"{LEG_NAMES[leg_id]} is running Pico firmware "
                f"{fw if fw >= 0 else '(too old to report a version)'}, expected "
                f"{EXPECTED_PICO_FW}. It was probably missed in a reflash -- flash it "
                "before walking.")
        if errs > prev_errs:
            self.get_logger().warn(
                f"{LEG_NAMES[leg_id]}: encoder decode errors now {errs} "
                f"(+{errs - prev_errs}). Counts are being lost -- that leg's angles are drifting.")
        if restored:
            self.get_logger().info(
                f"{LEG_NAMES[leg_id]} reports it is still homed; keeping its zero.")
        if lost:
            self._leg_lost_home(leg_id)
        return True

    def _leg_lost_home(self, leg_id):
        """A Pico has reset: its encoder zero is gone and it is holding wherever
        it happened to be. Stop treating it as homed, stop the walk, and park
        the legs that ARE still homed at the stand pose. The reset leg is sent
        nothing (the worker never sends motion to an un-homed leg) -- any angle
        commanded to it now would be measured from a false zero.
        """
        with self.serial_lock:
            self.homed[leg_id] = False
            was_up = self.walking_enabled or self.standing
            self.walking_enabled = False
            self.standing = False
            self.gait_update_queue = None
        self.get_logger().error(
            f"{LEG_NAMES.get(leg_id, leg_id)} controller RESET and lost its home position. "
            "Walking stopped. Support the robot, press Stop, reposition that leg and home it again.")
        if was_up:
            self._send_stand_hold()

    def handle_pi_link_lost(self, line):
        """A Pico dropped its walking gait because it heard nothing from us for
        over a second (this process stalled, or the UART glitched). It is now
        holding mid-stride. Bring everything to the stand pose so the state we
        believe matches the state the legs are in. True if the line was consumed."""
        if not line.startswith("PILOST,"):
            return False
        with self.serial_lock:
            was_walking = self.walking_enabled
        if was_walking:
            self.get_logger().error(
                "A leg controller timed out waiting for the Pi and stopped walking. "
                "Settling to the stand pose; press Go to resume.")
            self.settle_to_stand()
        return True

    # --- Dashboard / app controls ---------------------------------------

    def reidentify_callback(self, msg):
        if msg.data:
            self.request_reidentify()

    def manual_hold_callback(self, msg):
        with self.serial_lock:
            self.manual_hold = bool(msg.data)
        self.get_logger().info(
            "Manual hold ON: marching in place, steering ignored." if msg.data
            else "Manual hold OFF.")

    def gamepad_callback(self, msg):
        with self.serial_lock:
            self.gamepad_up = bool(msg.data)
            self.gamepad_seen_t = time.monotonic()

    def client_heartbeat_callback(self, msg):
        with self.serial_lock:
            self.client_seen_t = time.monotonic()

    def check_client_link(self):
        """Settle to the stand pose if the robot is walking (or starting to) in
        MANUAL mode and no dashboard / app client has been heard for
        CLIENT_TIMEOUT_S. True if it acted. Called every control-loop pass."""
        with self.serial_lock:
            moving = self.walking_enabled or self.walk_pending is not None
            manual = self.current_mode == RobotMode.MANUAL
            seen = self.client_seen_t
        if not (moving and manual):
            return False
        if seen is not None and time.monotonic() - seen <= CLIENT_TIMEOUT_S:
            return False
        self.get_logger().error(
            f"No dashboard or app has been heard for over {CLIENT_TIMEOUT_S:.0f} s while "
            "driving manually. Stopping the walk and holding the stand pose; press Go to "
            "resume once reconnected.")
        self.settle_to_stand()
        return True

    def request_reidentify(self):
        """Rebuild the leg -> UART map from fresh announcements, without
        power-cycling the Picos. Refused while walking, starting, recovering or
        already re-identifying. True if started.

        Heartbeats are paused for REID_WINDOW_S; every Pico times out after 1 s
        and announces LEG,<id> again, and register_leg_announcement collects
        those into reid_map. The old map stays in force meanwhile, so Stop still
        reaches the right boards. service_reidentify then swaps the maps in one
        step. Home, Stand and Go are refused until it has finished."""
        with self.serial_lock:
            busy = (self.walking_enabled or self.walk_pending is not None
                    or self.current_activity == RobotActivity.RECOVERY
                    or self.reid_started is not None)
            if not busy:
                self.reid_map = {}
                self.reid_started = time.monotonic()
        if busy:
            self.get_logger().error(
                "Refusing to re-identify legs while the robot is walking, starting, "
                "recovering or already re-identifying.")
            return False
        self.get_logger().info(
            f"Re-identifying legs: heartbeats paused for {REID_WINDOW_S:.1f} s so every "
            "Pico announces itself again.")
        return True

    def service_reidentify(self):
        """Finish a re-identification once its window has passed. Called every
        control-loop pass. A leg that announced takes its fresh port; one that
        did not keeps its old port unless another leg now claims that port.
        Returns the new map when it finishes, else None."""
        with self.serial_lock:
            start = self.reid_started
            if start is None or time.monotonic() - start < REID_WINDOW_S:
                return None
            fresh = dict(self.reid_map)
            old = dict(self.port_by_leg)
            claimed = {id(s) for s in fresh.values()}
            new = dict(fresh)
            for leg_id, s in old.items():
                if leg_id not in new and id(s) not in claimed:
                    new[leg_id] = s
            self.port_by_leg = new
            self.reid_started = None
            self.reid_map = {}
        for leg_id in LEG_ORDER:
            name = LEG_NAMES[leg_id]
            before, after = old.get(leg_id), new.get(leg_id)
            if after is None:
                self.get_logger().error(f"Re-identify: {name} did not announce and has no port.")
            elif leg_id not in fresh:
                self.get_logger().warn(
                    f"Re-identify: {name} did not announce; keeping it on {after.port}.")
            elif before is not after:
                self.get_logger().info(
                    f"Re-identify: {name} now on {after.port}"
                    + (f" (was {before.port})." if before is not None else "."))
            else:
                self.get_logger().info(f"Re-identify: {name} confirmed on {after.port}.")
        return new

    def control_block(self):
        """[manual_hold 0/1, re-identifying 0/1, seconds since a client was
        heard *10 (-1 = never)] for the status message."""
        with self.serial_lock:
            hold = int(self.manual_hold)
            reid = int(self.reid_started is not None)
            seen = self.client_seen_t
        age = -1 if seen is None else min(int((time.monotonic() - seen) * 10), 2 ** 31 - 1)
        return [hold, reid, age]

    def terrain_block(self):
        """[available, enabled, state code, stride %, blocked side code,
        foothold code x4 in LEG_ORDER] for the status message. Codes are
        TerrainState.CODES / SIDE_CODES and Foothold.CODES in tof_terrain."""
        with self.serial_lock:
            return ([int(self.terrain is not None), int(self.terrain_enabled),
                     int(self.terrain_state_code),
                     int(round(self.terrain_stride_scale * 100)),
                     int(self.terrain_side_code)]
                    + [int(c) for c in self.terrain_leg_codes])

    def record_event_line(self, s, line):
        """Adds a STALL / CONTACT / ABORTED line to the dashboard's event log.
        Does not consume the line; the normal handlers still see it. ABORTED
        carries no leg id, so its leg comes from the port it arrived on."""
        kind = line.split(',', 1)[0].strip()
        code = EVENT_KINDS.get(kind)
        if code is None:
            return
        parts = line.split(',')
        leg, joint = -1, -1
        with self.serial_lock:
            if kind == 'ABORTED':
                for leg_id, port in self.port_by_leg.items():
                    if port is s:
                        leg = leg_id
            else:
                try:
                    leg = int(parts[1])
                except (IndexError, ValueError):
                    leg = -1
                joint = JOINT_CODES.get(parts[2].strip(), -1) if len(parts) > 2 else -1
            self.events.append((int(time.time()), code,
                                leg if leg in LEG_NAMES else -1, joint))

    def events_block(self):
        """1 + 4*EVENT_LOG_LEN ints: the count, then newest first
        (unix time s, kind 1 STALL / 2 CONTACT / 3 ABORTED, leg id or -1,
        joint 0 roll / 1 pitch / 2 knee or -1), zero-padded."""
        with self.serial_lock:
            evs = list(self.events)[::-1]
        out = [len(evs)]
        for i in range(EVENT_LOG_LEN):
            out += list(evs[i]) if i < len(evs) else [0, 0, -1, -1]
        return out

    def diagnostics_block(self):
        """Ints for the status message, appended after pack_mV:

          imu_valid, roll*10, pitch*10,   (deg; 0s when the IMU is down)
          expected Pico firmware version,
          then per leg in LEG_ORDER, 10 each:
            ms since its UART last sent a line (-1 = never),
            firmware version (-1 = not reported),
            pose flags (bit 0: fresh position report, bit 1: with tracking error),
            roll*10, pitch*10, knee*10        (measured, deg),
            roll err*10, pitch err*10, knee err*10   (target - measured, deg),
            encoder decode errors (total).
        """
        now = time.monotonic()
        out = list(self.imu_readout) + [EXPECTED_PICO_FW]
        heard = dict(self.port_last_heard)
        with self.serial_lock:
            ports = dict(self.port_by_leg)
            poses = dict(self.leg_pose)
            fws = dict(self.leg_fw)
            tracks = dict(self.leg_track_err)
            encs = dict(self.enc_errors)
        for leg_id in LEG_ORDER:
            s = ports.get(leg_id)
            t = heard.get(s.port) if s is not None else None
            age_ms = min(int((now - t) * 1000), 2 ** 31 - 1) if t is not None else -1
            entry = poses.get(leg_id)
            fresh = entry is not None and now - entry[0] <= LEG_POSE_MAX_AGE_S
            track = tracks.get(leg_id) if fresh else None
            pose = entry[1] if fresh else (0.0, 0.0, 0.0)
            flags = (1 if fresh else 0) | (2 if track is not None else 0)
            out += [age_ms, int(fws.get(leg_id, -1)), flags]
            out += [int(round(v * 10)) for v in pose]
            out += [int(round(v * 10)) for v in (track or (0.0, 0.0, 0.0))]
            out.append(int(encs.get(leg_id, 0)))
        return out

    def motor_current_block(self):
        """24 ints for the status message: LEG_ORDER x (roll, pitch, knee) x
        (R, L), in mA. -1 for a leg with no report in the last second."""
        now = time.monotonic()
        out = []
        with self.serial_lock:
            for leg_id in LEG_ORDER:
                entry = self.motor_currents.get(leg_id)
                if entry is None or now - entry[0] > MOTOR_CURRENT_MAX_AGE_S:
                    out.extend([-1] * 6)
                else:
                    out.extend(entry[1])
        return out

    def publish_homing_status(self):
        """Wire layout: [homed x4, standing, walking, deactivated x4,
        avoid_available, avoid_enabled, avoid_state_code, avoid_steer_deg,
        avoid_stride_pct, wp_index, wp_total, nav_mode, nav_paused,
         health_mask, motor currents x24 (see motor_current_block),
         has_fix, satellites, lat*1e7, lon*1e7, heading*10 (see nav_readout),
         power_valid, current_mA, voltage_mV (see power_readout; the 5 V rail),
         pack_mV (battery pack from the VBAT line, -1 = invalid or stale),
         IMU / firmware / per-leg link, pose and tracking (see diagnostics_block),
         waypoint distance dm, HDOP*100, vision ms, CPU temp*10, throttle flags
         (see extra_readout), event log (see events_block),
         manual hold, re-identifying, client age (see control_block),
         ToF terrain check (see terrain_block)].

        Fields are only ever APPENDED, never inserted: stream_server reads each
        block by fixed index behind a length check, so an older dashboard against
        a newer controller still works.
        """
        with self.serial_lock:
            homed = [int(self.homed[leg_id]) for leg_id in LEG_ORDER]
            standing = int(self.standing)
            walking = int(self.walking_enabled)
            deactivated = [int(leg_id in self.deactivated_legs) for leg_id in LEG_ORDER]
            avoid = [
                int(self.avoider is not None and self.avoider.available),
                int(self.avoid_enabled),
                int(self.avoid_state_code),
                int(round(self.avoid_steer)),
                int(round(self.avoid_stride_scale * 100)),
            ]
        # Outside the lock: Navigator has its own, and nesting the two in one
        # order here while another path takes them in the other is how deadlocks
        # get written.
        wp_idx, wp_total = (self.nav_engine.progress()
                            if self.nav_engine is not None else (0, 0))
        with self.serial_lock:
            nav_mode = int(self.current_mode == RobotMode.AUTONOMOUS)
            nav_paused = int(self.nav_paused)
        health_mask = 0
        for i, key in enumerate(HEALTH_BITS):
            if self.subsystem_health.get(key, True):
                health_mask |= (1 << i)
        msg = Int32MultiArray()
        msg.data = (homed + [standing, walking] + deactivated + avoid
                    + [int(wp_idx), int(wp_total), nav_mode, nav_paused,
                       int(health_mask)]
                    + self.motor_current_block()
                    + list(self.nav_readout)
                    + list(self.power_readout)
                    + [int(self.pack_voltage_mv())]
                    + self.diagnostics_block()
                    + [int(v) for v in self.extra_readout]
                    + self.events_block()
                    + self.control_block()
                    + self.terrain_block())
        self.homing_status_pub.publish(msg)

    def swing_steps(self, height_z):
        """Buffer indices where the foot is clear of the ground. (From the real
        gait path: GaitPath is fixed at 20 steps, which no longer matches.)"""
        path = body_twist_xy_path(
            HIP_POSITIONS[LEG_FL], LEG_SIGN_X[LEG_FL], LEG_SIGN_Y[LEG_FL],
            num_steps=GAIT_STEPS, swing_fraction=SWING_FRACTION,
            center_height_z=height_z, swing_height=SWING_HEIGHT, stance_push=STANCE_PUSH)
        return [i for i, s in enumerate(path) if s[3]]

    def register_leg_announcement(self, s, line):
        """Handles a 'LEG,<id>' line from a Pico. True if the line was consumed."""
        if not line.startswith("LEG,"):
            return False
        try:
            leg_id = int(line.split(',')[1])
        except (IndexError, ValueError):
            self.get_logger().warn(f"Malformed leg announcement on {s.port}: {line}")
            return True

        if leg_id not in LEG_NAMES:
            self.get_logger().error(f"Pico on {s.port} announced invalid LEG_ID {leg_id}")
            return True

        # serial_lock: this runs from the control-loop thread on every pass
        # (a Pico that resets mid-run re-announces), while the gait worker
        # reads port_by_leg via active_legs() on another thread -- an
        # unguarded insert there is a "dict changed size during iteration".
        with self.serial_lock:
            if self.reid_started is not None:
                # Re-identifying: collect into the new map; port_by_leg keeps
                # the old one until service_reidentify swaps them.
                fresh = self.reid_map.get(leg_id)
                if fresh is None:
                    self.reid_map[leg_id] = s
                elif fresh is not s:
                    self.get_logger().error(
                        f"Two Picos both claim {LEG_NAMES[leg_id]}: {fresh.port} and "
                        f"{s.port}. Set a unique LEG_ID on each board before walking.")
                return True
            claimed = self.port_by_leg.get(leg_id)
            if claimed is None:
                self.port_by_leg[leg_id] = s
                self.get_logger().info(f"Identified {LEG_NAMES[leg_id]} on {s.port}")
            elif claimed is not s:
                self.get_logger().error(
                    f"Two Picos both claim {LEG_NAMES[leg_id]}: {claimed.port} and {s.port}. "
                    "Set a unique LEG_ID on each board before walking.")
        return True

    def identify_legs(self, timeout=5.0):
        """Waits at startup for each Pico to announce which corner it drives.

        Boards repeat their announcement every 500ms until they receive a gait
        frame, so this works whether the Pi or the Picos powered up first.
        """
        deadline = time.time() + timeout
        while time.time() < deadline and len(self.port_by_leg) < len(self.ser_list):
            for s, line in self.read_pico_lines():
                self.register_leg_announcement(s, line)
            time.sleep(0.02)

        missing = [LEG_NAMES[i] for i in LEG_ORDER if i not in self.port_by_leg]
        if missing:
            self.get_logger().error(
                f"No LEG_ID announcement from: {', '.join(missing)}. "
                "Those legs will not be driven -- check each Pico's LEG_ID constant.")
        else:
            self.get_logger().info("All four legs identified.")
        return not missing

    def active_legs(self):
        """[(leg_id, serial), ...] for every identified leg.

        Falls back to ser_list order only when nothing announced itself, so a bench
        setup running older firmware still moves -- but in that mode the corner
        mapping is a guess, which identify_legs has already logged as an error.
        """
        if self.port_by_leg:
            return sorted(self.port_by_leg.items())
        return list(enumerate(self.ser_list))

    def direction_callback(self, msg):
        """Callback to handle arriving steering targets from other ROS 2 nodes."""
        with self.serial_lock:
            self.target_direction = msg.data

    def _route_loaded(self):
        """True when the Navigator holds at least one waypoint. NAV MODE is
        refused otherwise -- an empty route used to flip AUTONOMOUS on and just
        march in place, which looks like the toggle is broken."""
        return self.nav_engine is not None and len(self.nav_engine.get_waypoints()) > 0

    def nav_mode_callback(self, msg):
        """Changes the robot's primary operating state machine channel."""
        with self.serial_lock:
            if msg.data:
                if not self._route_loaded():
                    self.get_logger().warn(
                        "NAV MODE ignored: no waypoints. Send a route first.")
                    return
                self.current_mode = RobotMode.AUTONOMOUS
                self.get_logger().info("Robot State Transited to: AUTONOMOUS_NAV")
            else:
                self.current_mode = RobotMode.MANUAL
                self.nav_paused = False
                self.get_logger().info("Robot State Transited to: MANUAL")

    def nav_cmd_callback(self, msg):
        """Route transport. 1 START (autonomous + rewind + unpause),
        2 PAUSE (hold in place, stay autonomous), 3 STOP (back to manual +
        rewind + unpause)."""
        cmd = int(msg.data)
        with self.serial_lock:
            if cmd == 1:
                if not self._route_loaded():
                    self.get_logger().warn(
                        "NAV: start ignored, no waypoints loaded.")
                    return
                self.current_mode = RobotMode.AUTONOMOUS
                self.nav_paused = False
                if self.nav_engine is not None:
                    self.nav_engine.reset_progress()
                self.get_logger().info("NAV: start (route from waypoint 1)")
            elif cmd == 2:
                self.nav_paused = True
                self.get_logger().info("NAV: pause (holding position)")
            elif cmd == 3:
                self.current_mode = RobotMode.MANUAL
                self.nav_paused = False
                if self.nav_engine is not None:
                    self.nav_engine.reset_progress()
                self.get_logger().info("NAV: stop (back to manual steering)")

    def avoid_callback(self, msg):
        """Dashboard toggle for vision obstacle avoidance.

        Only sets the flag -- the control loop notices the change and resets the
        planner there, so the planner's state machine is only ever touched from
        the one thread that drives it.
        """
        with self.serial_lock:
            self.avoid_enabled = bool(msg.data)
        self.get_logger().info(
            f"Obstacle avoidance {'ENABLED' if msg.data else 'DISABLED'}")

    def terrain_callback(self, msg):
        """Dashboard toggle for the ToF terrain check. Flag only, like
        avoid_callback: the control loop applies it."""
        with self.serial_lock:
            self.terrain_enabled = bool(msg.data)
        self.get_logger().info(
            f"Terrain check {'ENABLED' if msg.data else 'DISABLED'}")

    def waypoints_callback(self, msg):
        """Replace the GPS route from the dashboard.

        Navigator does its own validation and locking, so this hands the pairs
        straight over. Setting a route always restarts it at waypoint 0 -- there
        is no way to express "keep going from where you were" through a list
        that may have been reordered underneath you.
        """
        if self.nav_engine is None:
            self.get_logger().error("Waypoints arrived before the navigator existed")
            return
        flat = list(msg.data)
        pairs = list(zip(flat[0::2], flat[1::2]))
        accepted = self.nav_engine.set_waypoints(pairs)
        if len(accepted) != len(pairs):
            self.get_logger().warn(
                f"Dropped {len(pairs) - len(accepted)} waypoint(s) outside valid "
                "lat/lon range")
        self.get_logger().info(f"Route set: {len(accepted)} waypoint(s)")

    def publish_joints(self, angles_matrix):
        """Flattens gait matrix and publishes to the ROS world for visualization/logging."""
        msg = Float32MultiArray()
        flat_angles = []
        
        if len(angles_matrix) == 0:
            return
            
        # Detect if it's an interleaved multi-leg matrix shape: [Steps][Leg_Idx][Angles]
        if isinstance(angles_matrix[0][0], (list, tuple)):
            for multi_leg_step in angles_matrix:
                for leg in multi_leg_step:
                    flat_angles.extend([leg[0], leg[1], leg[2]])
        else:
            # Fallback for standard single-stream leg gait layouts [Steps][Angles]
            for step in angles_matrix:
                flat_angles.extend([step[0], step[1], step[2]])
                
        msg.data = flat_angles
        self.joint_pub.publish(msg)

    def send_entire_gait(self, angles_list, cycle=True):
        """Hand off the path array safely to the background worker thread.

        cycle=True is the normal walking gait, phase-offset per leg and looped
        by the Pico. cycle=False is a one-shot point-to-point move (the startup
        ramp) -- every leg plays the same tick index with no phase rotation,
        since the four paths are independent trajectories, not a shared cycle
        sampled at different offsets.

        Refuses a frame longer than the Pico will accept. The firmware treats an
        overlong frame as a desynced stream and discards it wholesale, so
        oversizing is not a graceful degradation -- the move silently never
        happens. Better to log and skip than to believe it was sent.
        """
        if len(angles_list) > PICO_MAX_FRAMES:
            self.get_logger().error(
                f"Refusing to send a {len(angles_list)}-frame buffer: the Pico "
                f"discards anything over MAX_GAIT_STEPS ({PICO_MAX_FRAMES}). "
                "Raise it in Pico/pico_main.py or shorten the trajectory.")
            return False
        self.publish_joints(angles_list)
        with self.serial_lock:
            self.gait_update_queue = (angles_list, cycle)
            for leg_id in LEG_ORDER:
                self.moved_since_home[leg_id] = True
        return True

    def handle_recovery(self, abort_payload, trigger_serial):
        """Processes recovery calculations safely and hands off execution to the
        background thread.

        Policy: go to neutral, not freeze in place. The leg that aborted gets
        its own Cartesian recovery path (get_recovery_gait, targeting x=y=0,
        z=STAND_HEIGHT -- the same point as self.stand_pose). The other three
        get sent directly to self.stand_pose too, so the robot isn't left
        trying to walk on three legs while the fourth recovers.

        The other three legs were walking, so their last POS report (up to
        200 ms old) is not where they are now, and this is not a smooth
        Cartesian ramp like the Stand ramp. It's a direct single-target PID move, bounded by the same PWM limits
        as any ordinary gait step; walking-gait poses stay close to stand_pose
        by construction, so the jump is small next to the original HOME_POSE
        one.
        """
        try:
            parts = abort_payload.split(',')
            curr_roll, curr_pitch, curr_knee = float(parts[1]), float(parts[2]), float(parts[3])

            # Calculate current Cartesian coordinates via Forward Kinematics
            start_x, start_y, start_z = self.ik_engine.calculate_fk(curr_roll, curr_pitch, curr_knee)

            # Generate path back to neutral home stance
            recovery_gait = self.recovery_engine.get_recovery_gait(start_x, start_y, start_z)

            with self.serial_lock:
                # Homed legs only: an un-homed leg's angles are measured from an
                # unknown zero, so the stand pose would send it somewhere random.
                other_targets = [(leg_id, s) for leg_id, s in self.active_legs()
                                  if s is not trigger_serial and self.homed.get(leg_id, False)
                                  and self._link_ready(leg_id)]
                for leg_id in LEG_ORDER:
                    self.moved_since_home[leg_id] = True
            neutral_hold = [list(self.stand_pose) + [0.0]] * 2

            # Stage details to background worker thread atomically
            with self.serial_lock:
                self.current_activity = RobotActivity.RECOVERY
                self.emergency_queue = (trigger_serial, recovery_gait, other_targets, neutral_hold)
                self.gait_update_queue = None  # Clear outstanding standard gait steps
                self.walk_pending = None       # and a Go that had not started yet
                self.standing = False
                self.walking_enabled = False

        except Exception as e:
            self.get_logger().error(f"Error in recovery parsing: {e}")

    def _link_ready(self, leg_id):
        """True once this leg's Pico has reported the firmware this Pi speaks.
        Unknown counts as not ready: a frame sent to a board running the other
        link protocol would be misread, not just ignored."""
        return self.leg_fw.get(leg_id) == EXPECTED_PICO_FW

    def _serial_link_ready(self, s):
        for leg_id, port in list(self.port_by_leg.items()):
            if port is s:
                return self._link_ready(leg_id)
        return False

    def _legs_not_ready(self):
        """Names of identified legs whose Pico has not confirmed the expected
        firmware (wrong version, or no POS line heard yet)."""
        return [LEG_NAMES[l] for l in LEG_ORDER if not self._link_ready(l)]

    def record_link_stats(self, line):
        """Handles 'LINK,<leg>,<ok>,<bad>,<gaps>,<reason>' from a Pico, sent when
        it rejects a frame (bad CRC, wrong length...) or sees a sequence gap.
        True if the line was consumed."""
        if not line.startswith("LINK,"):
            return False
        parts = line.split(',')
        try:
            leg_id = int(parts[1])
            ok, bad, gaps = int(parts[2]), int(parts[3]), int(parts[4])
            reason = parts[5].strip() if len(parts) > 5 else '?'
        except (IndexError, ValueError):
            return True
        if leg_id not in LEG_NAMES:
            return True
        with self.serial_lock:
            prev = self.link_stats.get(leg_id, (0, 0, 0, '-'))
            self.link_stats[leg_id] = (ok, bad, gaps, reason)
        if bad > prev[1]:
            self.get_logger().warn(
                f"{LEG_NAMES[leg_id]}: {bad - prev[1]} corrupted frame(s) rejected "
                f"(last reason: {reason}; {bad} bad of {ok + bad} total). The leg kept "
                "its previous gait. Check the UART wiring, ground and cable length.")
        if gaps > prev[2]:
            self.get_logger().warn(
                f"{LEG_NAMES[leg_id]}: {gaps - prev[2]} whole frame(s) never arrived "
                f"(sequence gap, {gaps} total).")
        return True

    def _drain(self, targets, deactivated=()):
        """Block until every byte just written has actually left the UART.

        The worker's own send loop is ~22 ms (20 x time.sleep(0.001)) but a
        20-step frame is 338 bytes = 29.3 ms on the wire at 115200. Without this
        the next frame's reset_output_buffer() -- tcflush(TCOFLUSH) on POSIX --
        discards the ~7 ms of tail still queued, and the piece most likely to go
        is the end marker. The Pico is then stuck in is_receiving, eats the next
        START_MARKER as payload, and only recovers once enough garbage arrives
        to trip MAX_GAIT_STEPS. Draining makes the worker's loop period at least
        the wire time, which makes that race impossible rather than unlikely.
        """
        for leg_id, s in targets:
            if leg_id in deactivated:
                continue
            try:
                s.flush()
            except Exception:
                pass

    def _gait_serial_worker(self):
        local_gait = None
        cycle_this_gait = True
        last_heartbeat = 0.0

        while self.is_running:
            recovery_job = None
            command_job = None

            with self.serial_lock:
                state_check = self.current_activity

                if state_check == RobotActivity.RECOVERY and self.emergency_queue is not None:
                    recovery_job = self.emergency_queue
                    self.emergency_queue = None

                elif self.command_queue:
                    command_job = self.command_queue.pop(0)

                elif self.gait_update_queue is not None:
                    local_gait, cycle_this_gait = self.gait_update_queue
                    self.gait_update_queue = None

                elif (self.walk_pending is not None
                        and state_check == RobotActivity.NORMAL
                        and time.monotonic() >= self.walk_pending[0]):
                    # Go's ramp has played out: start the walk. See
                    # engage_walking for why this is not done there.
                    local_gait, cycle_this_gait = self.walk_pending[1], True
                    self.walk_pending = None
                    self.walking_enabled = True

            # --- Lock is now RELEASED ---

            if command_job is not None:
                marker, cmd_targets = command_job
                for leg_id, s in cmd_targets:
                    try:
                        s.reset_output_buffer()
                        s.write(marker)
                    except Exception as e:
                        print(f"Command failed on {LEG_NAMES.get(leg_id, leg_id)}: {e}")
                self._drain(cmd_targets)
                continue

            if recovery_job is not None:
                trigger_serial, recovery_gait, other_targets, neutral_hold = recovery_job

                # The other three go to neutral first -- one 2-step one-shot
                # frame each, no phase offsets (independent point moves, same
                # reasoning as the startup/stand ramps).
                for leg_id, s in other_targets:
                    try:
                        s.reset_output_buffer()
                        fb = link_frame.FrameBuilder(self.tx_seq.take(s.port), len(neutral_hold))
                        s.write(b'\xAA\xAA')
                        s.write(fb.header())
                        for step in neutral_hold:
                            s.write(fb.add(link_frame.pack_step(step)))
                        s.write(self.oneshot_end_marker)
                        s.write(fb.trailer(self.oneshot_end_marker))
                    except Exception as e:
                        print(f"Neutral recovery move failed on {LEG_NAMES.get(leg_id, leg_id)}: {e}")

                try:
                    trigger_serial.reset_output_buffer()
                    fb = link_frame.FrameBuilder(self.tx_seq.take(trigger_serial.port),
                                                 len(recovery_gait))
                    trigger_serial.write(b'\xAA\xAA')
                    trigger_serial.write(fb.header())
                    for step in recovery_gait:
                        trigger_serial.write(fb.add(link_frame.pack_step(step)))
                        time.sleep(0.01)
                    trigger_serial.write(self.oneshot_end_marker)
                    trigger_serial.write(fb.trailer(self.oneshot_end_marker))
                except Exception as e:
                    print(f"Serial transmission crash during recovery: {e}")

                self._drain(other_targets + [(None, trigger_serial)])

                with self.serial_lock:
                    # Clears the RECOVERY activity only. The operating mode is
                    # a separate field now, so a stumble no longer silently
                    # drops the robot out of GPS navigation.
                    self.current_activity = RobotActivity.NORMAL
                    # All four legs are now at stand_pose -- Go re-arms the walk
                    # with a fresh ramp, same as any other post-Stand start.
                    self.standing = True
                local_gait = None
                continue

            if local_gait is None:
                # Idle: tell every leg the Pi is still here (see HEARTBEAT_S).
                # Sent from this thread, between frames only, so it can never
                # land inside one. It goes to deactivated legs too -- it is not
                # a motion command, and without it a deactivated leg that is
                # still cycling its last gait would time out and stop.
                # Only while the control loop is alive (CONTROL_LOOP_STALE_S).
                now = time.monotonic()
                loop_t = self.control_loop_t
                loop_alive = loop_t is None or now - loop_t <= CONTROL_LOOP_STALE_S
                # Paused on purpose while legs are re-identified, so the Picos
                # time out and announce themselves again.
                loop_alive = loop_alive and self.reid_started is None
                if loop_alive and now - last_heartbeat >= HEARTBEAT_S:
                    last_heartbeat = now
                    with self.serial_lock:
                        hb_targets = self.active_legs()
                    for leg_id, s in hb_targets:
                        try:
                            s.write(self.heartbeat_marker)
                        except Exception:
                            pass
                time.sleep(0.005)
                continue
                
            num_steps = len(local_gait)
            # A one-shot ramp is four independent point-to-point paths, not a
            # shared cycle sampled at different phases, so every leg plays the
            # same tick with no rotation.
            offsets = phase_offsets(num_steps) if cycle_this_gait else [0, 0, 0, 0]

            # Address legs by identity rather than by position in ser_list, so UART
            # wiring order is irrelevant and one failed port cannot shift every
            # leg's gait onto the wrong Pico. Under the lock: register_leg_announcement
            # can insert into port_by_leg from the control-loop thread.
            with self.serial_lock:
                targets = self.active_legs()
                deactivated = set(self.deactivated_legs)
                # Never send motion to a leg that is not homed. Stand and Go
                # already refuse unless all four are, so in normal use this
                # set is empty -- it exists for the moment a Pico resets
                # mid-run (see _leg_lost_home), when the other three are
                # parked and the reset one must be left strictly alone.
                deactivated |= {leg_id for leg_id, _ in targets
                                if not self.homed.get(leg_id, False)}
                # ...nor to one that has not confirmed it speaks link protocol 2.
                deactivated |= {leg_id for leg_id, _ in targets
                                if not self._link_ready(leg_id)}
            if not targets:
                local_gait = None
                continue

            # A deactivated leg gets no wire traffic at all this frame -- not
            # even the open/close markers -- so its Pico is left completely
            # alone holding whatever it last had, rather than being sent an
            # empty frame that would reset its buffer. Debug/testing only; the
            # per-tick loop below still runs and computes every leg's step
            # exactly as if nothing were deactivated.
            builders = {}       # leg id -> FrameBuilder for the frame being sent
            for leg_id, s in targets:
                if leg_id in deactivated:
                    continue
                try:
                    s.reset_output_buffer()
                    fb = link_frame.FrameBuilder(self.tx_seq.take(s.port), num_steps)
                    s.write(b'\xAA\xAA')
                    s.write(fb.header())
                    builders[leg_id] = fb
                except Exception:
                    builders.pop(leg_id, None)

            is_multi_leg_format = isinstance(local_gait[0][0], (list, tuple))

            # --- PROTECTED HYBRID SERIAL ENGINE LOOP ---
            # Always finished, even when a recovery is staged part-way
            # through. Breaking off used to leave the frame's tail and its end
            # marker in the UART output buffer, where the recovery's
            # reset_output_buffer() threw them away. Every Pico was left
            # mid-frame, read the recovery as payload and dropped it: the
            # aborted leg stayed limp, the other three kept walking, and the
            # Pi believed the robot was standing (system_sim.py
            # abort-mid-frame). Finishing costs ~25 ms. A complete re-send of
            # the walking cycle is recognised by the Pico as the same cycle,
            # so it does not clear the aborted leg's latch; the recovery
            # frame that follows does.
            for i in range(num_steps):
                for leg_id, s in targets:
                    step_idx = (i + offsets[leg_id]) % num_steps

                    if is_multi_leg_format:
                        # Extract the path mapped for this specific leg profile
                        step = local_gait[step_idx][leg_id]
                    else:
                        # Fallback parsing for legacy standard single-stream arrays
                        step = local_gait[step_idx]

                    packed_data = struct.pack('ffff', float(step[0]), float(step[1]), float(step[2]), float(step[3]))
                    fb = builders.get(leg_id)
                    if leg_id in deactivated or fb is None:
                        continue
                    try:
                        s.write(fb.add(packed_data))
                    except Exception as e:
                        print(f"Serial write error on {LEG_NAMES.get(leg_id, leg_id)}: {e}")

                time.sleep(0.001)

            marker = self.end_marker if cycle_this_gait else self.oneshot_end_marker
            for leg_id, s in targets:
                fb = builders.get(leg_id)
                if leg_id in deactivated or fb is None:
                    continue
                try:
                    s.write(marker)
                    s.write(fb.trailer(marker))
                except Exception:
                    pass

            self._drain(targets, deactivated)

            # The Pico cycles the buffer on its own, so one clean frame is
            # enough. Re-broadcasting would flush this frame mid-flight on the
            # next pass (~22ms loop vs ~29.3ms wire time) and it would never
            # arrive complete.
            local_gait = None
            cycle_this_gait = True
            # A frame counts as proof of life, so restart the heartbeat timer.
            last_heartbeat = time.monotonic()
                
    def close_hardware(self):
        """Stops a walk in progress, then closes all hardware serial lines.

        The Picos loop a cyclic gait on their own, so simply closing the ports
        used to leave the robot walking with nothing steering it. If it is
        walking, send the stand-and-hold one-shot first and give the worker
        time to put it on the wire. (If this process dies without getting
        here, the Pico-side heartbeat timeout is the backstop.)
        """
        try:
            with self.serial_lock:
                self.walk_pending = None
            if self.walking_enabled:
                self.settle_to_stand()
                deadline = time.monotonic() + 1.0
                while time.monotonic() < deadline:
                    with self.serial_lock:
                        pending = self.gait_update_queue is not None
                    if not pending:
                        break
                    time.sleep(0.01)
                time.sleep(0.15)    # let the worker finish writing and drain
        except Exception as e:
            print(f"[SHUTDOWN] could not send the stand-hold: {e}")
        self.is_running = False
        if hasattr(self, 'gait_worker_thread'):
            self.gait_worker_thread.join(timeout=0.2)
        for s in self.ser_list:
            if s.is_open:
                s.close()

def _bring_up(name, factory, disp, health):
    """Construct one hardware handle. On failure: log it, mark the subsystem
    down, return None -- the robot boots degraded rather than not at all. The
    OLED (if present) shows which step failed; if it is not present the same
    line goes to stdout."""
    disp.step(name)
    try:
        obj = factory()
        disp.ok(name)
        health[name.lower()] = True
        return obj
    except Exception as e:
        disp.fail(name)
        print(f"[BOOT] {name} init failed: {e!r}")
        health[name.lower()] = False
        return None


def main():
    rclpy.init(args=None)

    disp = BootDisplay()
    disp.line("APEX starting")
    health = {}

    # pkill and `docker stop` send SIGTERM, whose default action kills Python
    # without running `finally` -- so hardware was never released and the OLED
    # kept the last status frame up, looking live. Route it through the same
    # KeyboardInterrupt path as Ctrl+C.
    def _on_sigterm(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, _on_sigterm)

    # Navigation route is empty by default -- set from the dashboard. A hardcoded
    # default would send the robot toward somebody else's test coordinates the
    # moment NAV MODE is flipped on. (Previous default was two NJ test points.)
    MISSION_WAYPOINTS = []
    nav_engine = Navigator(MISSION_WAYPOINTS)

    # Every hardware handle below is now non-fatal: a missing IMU, dead GPS,
    # unplugged camera etc. leaves that subsystem reporting 'down' on the
    # dashboard instead of killing the boot before Flask is even up. SensorHub
    # already accepts None for any sensor.
    # I2C-0 (header pins 27/28), the IMU's own bus -- needs dtparam=i2c0=on and
    # no dtoverlay=uart1, which claims the same GPIO0/1. (i2c-13 is the Pi 5's
    # HDMI0 DDC bus, not the header.)
    imu = _bring_up("IMU", lambda: IMU(sda_pin=None, scl_pin=None, bus_id=0, window_size=12), disp, health)
    gps = _bring_up("GPS", lambda: GPSReader(uart_path='/dev/ttyUSB0', baudrate=115200), disp, health)
    # QMC5883L inside the HGLRC M100 GPS, on I2C-3 (pins 15/16) -- its own bus
    # for now; the INA226 (0x40) shares it.
    compass = _bring_up("Compass", lambda: CompassReader(
        sda_pin=None, scl_pin=None, explicit_bus_id=3,
        declination_deg=MAGNETIC_DECLINATION_DEG), disp, health)
    cam = _bring_up("Camera", lambda: USBWebcam(), disp, health)

    # The dashboard is the one genuinely required subsystem -- without it there
    # is no way to home the legs. If it will not start, say so on the OLED and
    # then let the exception stop the boot.
    disp.step("Dashboard")
    try:
        streamer = RobodogStreamer()
        disp.ok("Dashboard")
        health["dashboard"] = True
    except Exception as e:
        disp.fail("Dashboard")
        disp.line("FATAL: no dashboard")
        print(f"[BOOT] dashboard failed to start: {e!r}")
        raise

    # Obstacle avoidance shares this camera rather than opening its own: only
    # one process can hold the V4L2 device, and this loop already has it. The
    # depth model runs on the avoider's own worker thread at 1-3 fps, well off
    # the 100 Hz control loop.
    avoider = None
    if ObstacleAvoider is not None:
        disp.step("Avoidance")
        try:
            avoider = ObstacleAvoider()
            avoider.start()
            disp.ok("Avoidance") if avoider.available else disp.line("Avoidance      no model")
        except Exception as e:
            print(f"[VISION] failed to start obstacle avoidance: {e}")
            disp.fail("Avoidance")
            avoider = None
    else:
        disp.line("Avoidance      no lib")

    # Foot-measured ground. Starts at the ride height (STAND_HEIGHT) and
    # learns from every touchdown; feet.summary() / feet.plant_height_cm(leg).
    feet = None
    if FootholdFeedback is not None:
        try:
            feet = FootholdFeedback(ride_height_cm=STAND_HEIGHT)
        except Exception as e:
            print(f"[FEET] failed to start foothold feedback: {e}")

    # ToF terrain check. Its own CSI camera and its own worker thread (project,
    # map and foothold checks, a few ms per frame); the control loop only reads
    # the latest result. A missing SDK or unplugged camera boots without it.
    terrain = None
    if TerrainGuard is not None:
        disp.step("ToF")
        try:
            terrain = TerrainGuard(ToFCamera())
            terrain.start()
            # Live depth view for the dashboard and the apps (/tof_feed).
            streamer.set_tof_source(terrain.latest_depth)
            disp.ok("ToF")
        except Exception as e:
            print(f"[TOF] failed to start the terrain check: {e}")
            disp.fail("ToF")
            terrain = None
    else:
        disp.line("ToF            no lib")
    health['tof'] = terrain is not None
    # Set APEX_TERRAIN_LOG_DIR to get one CSV per walk (for the experiment);
    # APEX_TERRAIN_LABEL tags the file name, e.g. the test condition.
    terrain_log_dir = os.environ.get('APEX_TERRAIN_LOG_DIR', '')
    terrain_label = os.environ.get('APEX_TERRAIN_LABEL', '')

    def camera_loop():
        nonlocal cam
        if cam is None:
            return          # no camera this boot -- nothing to stream
        misses = 0
        while rclpy.ok():
            try:
                frame = cam.get_frame()
                if frame is None:
                    # USB cameras can wedge or re-enumerate (brownout, cable
                    # bump). Before, this spun forever on None and the feed
                    # froze on the last good frame. Reopen after ~2 s of misses.
                    misses += 1
                    if misses >= 60:
                        print("[CAM] no frames for ~2 s, reopening camera")
                        controller.subsystem_health["camera"] = False
                        try:
                            cam.release()
                        except Exception:
                            pass
                        try:
                            cam = USBWebcam()
                            controller.subsystem_health["camera"] = True
                        except Exception as e:
                            print(f"[CAM] reopen failed: {e}")
                            time.sleep(1.0)
                        misses = 0
                else:
                    misses = 0
                    if avoider is not None:
                        avoider.submit_frame(frame)
                        # Draw the costmap onto the dashboard feed whenever
                        # avoidance is on, so the ROI and threshold can actually be
                        # tuned by looking at the robot instead of guessing.
                        # annotate() copies only when it has something to draw.
                        if controller.avoid_enabled:
                            frame = avoider.annotate(frame)
                    streamer.update_frame(frame)
            except Exception as e:
                # An exception used to kill this thread silently and freeze the feed.
                print(f"[CAM] camera_loop error: {e!r}")
                time.sleep(0.5)
            time.sleep(0.03)

    streamer.run()
    print("Vision and Stream components online")

    # Telemetry & Audio System
    power_monitor = _bring_up("Power", lambda: INA219(bus_id=3), disp, health)
    # Speaker MAC comes from the gitignored .env (see .env.example) so a
    # personal device address never lands in a public file.
    audio_engine = _bring_up("Audio", lambda: QuadrupedAudio(os.environ["APEX_SPEAKER_MAC"]), disp, health)
    # The INA226 sits on the 5V regulated rail, so 4.75 V warns on regulator sag.
    # It is not battery telemetry. The alarm is voltage-only; current is shown
    # on the dashboard.
    LOW_VOLT_THRESHOLD = 4.75
    AUDIO_COOLDOWN = 10.0
    last_power_check = time.time()
    last_audio_warning = 0
    # Pack warnings get their own cooldown, separate from the 5 V rail's.
    last_pack_warning = 0
    pack_cutoff_since = None
    last_status_publish = time.time()

    # Every blocking sensor read (IMU + compass over I2C, GPS UART drain, INA226
    # battery reads) runs on its own poller thread from here on. The control
    # loop only ever reads lock-protected snapshots, so a wedged I2C bus can no
    # longer stall steering or the IMU reflex -- it just makes that snapshot go
    # stale and the loop falls back to a safe default.
    sensor_hub = SensorHub(imu=imu, gps=gps, compass=compass, power=power_monitor)
    sensor_hub.start()
    # CPU temperature and throttling for the dashboard, on its own thread.
    pi_health = PiHealth().start()

    controller = PiQuadrupedController()
    controller.avoider = avoider
    controller.terrain = terrain
    controller.nav_engine = nav_engine
    controller.subsystem_health = dict(health)
    controller.subsystem_health['gamepad'] = False   # optional; set live below

    # Started only now: camera_loop reads controller.avoid_enabled, so the
    # controller has to exist first.
    threading.Thread(target=camera_loop, daemon=True).start()

    executor = MultiThreadedExecutor()
    executor.add_node(controller)
    executor.add_node(streamer)

    executor_thread = threading.Thread(target=executor.spin, daemon=True)
    executor_thread.start()
    print("ROS 2 Unified Multi-Node Infrastructure Started")

    # Learn which UART drives which corner before anything is commanded to move.
    controller.identify_legs()

    # Nothing is sent to the legs at boot. Each Pico holds its current position
    # under light PID (target 0,0,0 -- wherever it powered on) until the
    # operator homes every leg, presses Stand, then Go from the web dashboard.
    # See PiQuadrupedController.request_home_leg / request_stand / engage_walking.
    print("Boot complete. Legs are NOT driven -- home each leg from the web "
          "dashboard, then Stand, then Go.")

    # Seed the heading filter from the first compass reading the hub gets, so it
    # does not spend its first seconds slewing from an arbitrary 0 deg.
    initial_head = None
    if compass is not None:
        for _ in range(20):
            initial_head = sensor_hub.nav_snapshot()["heading"]
            if initial_head is not None:
                break
            time.sleep(0.1)
    if initial_head is not None:
        controller.filtered_heading = initial_head
        print(f"Compass tracking initialized successfully at: {initial_head:.2f}°")
    else:
        controller.filtered_heading = 0.0
        print("[Hardware Warning] No compass reading from sensor hub; heading starts at 0°")

    # Edge-detects the avoidance toggle so a detour in progress is cleared once,
    # on the transition, rather than every pass.
    avoid_was_enabled = False
    # Same for the terrain check, plus the walk edge that starts a fresh map
    # (and a fresh CSV) for every walk.
    terrain_was_enabled = False
    terrain_was_walking = False
    terrain_log = None
    last_oled_refresh = 0.0
    # Wall time of the last gait frame handed to the worker -- see
    # MIN_GAIT_RESEND_S. 0.0 lets the first update go out immediately.
    last_gait_send = 0.0
    hold_gov = HoldStill(hold_after_s=HOLD_STILL_AFTER_S) if HOLD_STILL_AFTER_S else None

    # IMU levelling integrator state -- see the LEVEL_* constants.
    level_roll = 0.0
    level_pitch = 0.0
    last_level_t = 0.0
    level_fault_since = None
    levelling_on = True

    # The heading EMA below is tuned for one step per fresh compass sample. The
    # nav poller runs at ~10 Hz but this loop at ~100 Hz, so gate the filter on
    # the snapshot timestamp -- otherwise it steps 10x per sample and barely
    # smooths anything.
    last_heading_t = 0.0

    try:
        while rclpy.ok():
            try:
                current_time = time.time()
                controller.control_loop_t = time.monotonic()

                # Sensors are polled on their own threads now -- this is a dict
                # copy, never a hardware call, so a hung I2C bus cannot stall
                # the loop here.
                nav_s = sensor_hub.nav_snapshot()
                # heading_age is time since the last *good* compass read; the
                # shared nav poller keeps ticking (GPS) even when the compass
                # fails, so nav_s["heading"] alone stays non-None (last value
                # held) and cannot reveal this.
                heading_stale = nav_s["heading_age"] > HEADING_MAX_AGE_S
                # Same story for the GPS: has_fix can stay latched True on a
                # frozen position after the receiver goes quiet. "stale" only
                # applies once we have actually had a fix -- a cold receiver
                # with no fix yet is "no fix", not "died".
                had_fix = math.isfinite(nav_s["fix_age"])
                fix_stale = had_fix and nav_s["fix_age"] > GPS_FIX_MAX_AGE_S
                # Live health: a sensor fine at boot but no longer reading
                # should light the dashboard degrade banner, not just print.
                controller.subsystem_health['compass'] = (compass is not None) and not heading_stale
                if gps is not None:
                    # Recovers on its own: down only while a fix we once had
                    # has gone quiet, up again as soon as it returns.
                    controller.subsystem_health['gps'] = not fix_stale
                with controller.serial_lock:
                    pad_up = (controller.gamepad_up and
                              time.monotonic() - controller.gamepad_seen_t < GAMEPAD_STALE_S)
                controller.subsystem_health['gamepad'] = pad_up
                if terrain is not None:
                    # Same idea for the ToF camera: fine at boot but no longer
                    # delivering frames lights the degrade banner.
                    controller.subsystem_health['tof'] = terrain.frame_age() < TOF_MAX_AGE_S

                if nav_s["heading"] is not None and nav_s["heading_t"] != last_heading_t:
                    last_heading_t = nav_s["heading_t"]
                    raw_head = nav_s["heading"]
                    # Blend along the shortest arc. Averaging raw degrees sends
                    # the estimate the long way round every time the robot
                    # crosses north (filtered=359, raw=1 would give 305).
                    head_delta = (raw_head - controller.filtered_heading + 180.0) % 360.0 - 180.0
                    controller.filtered_heading = (controller.filtered_heading + 0.15 * head_delta) % 360.0
                elif heading_stale and compass is not None:
                    # compass None is already reported as down at boot.
                    _log_every("compass", "[Hardware Error] No compass heading; holding last estimate")

                # Dashboard readout. A stale fix reads as no fix, and no
                # heading is shown once the compass has gone quiet.
                fix_ok = bool(nav_s["has_fix"]) and not fix_stale
                head_ok = compass is not None and not heading_stale
                controller.nav_readout = [
                    int(fix_ok), int(nav_s["satellites"]),
                    int(round(nav_s["lat"] * 1e7)) if fix_ok else 0,
                    int(round(nav_s["lon"] * 1e7)) if fix_ok else 0,
                    int(round(controller.filtered_heading * 10)) if head_ok else -1,
                ]

                with controller.serial_lock:
                    snap_mode = controller.current_mode
                    snap_nav_paused = controller.nav_paused
                    snap_target_dir = controller.target_direction
                    snap_last_dir = controller.last_sent_direction
                    snap_last_pitch = controller.last_sent_pitch
                    snap_last_roll = controller.last_sent_roll
                    snap_last_stride = controller.last_sent_stride_scale
                    snap_last_swing = controller.last_sent_swing
                    snap_avoid_enabled = controller.avoid_enabled
                    snap_terrain_enabled = controller.terrain_enabled
                    snap_manual_hold = controller.manual_hold
                
                # imu_snapshot() is None when the last poll failed (imu.update()
                # returned None) or the last good sample is stale -- either way
                # a dead or hung IMU degrades to flat attitude here instead of
                # silently feeding its last reading into the gait forever.
                imu_s = sensor_hub.imu_snapshot()
                if imu_s is not None:
                    roll_tilt = imu_s["roll"]
                    pitch_tilt = imu_s["pitch"]
                    controller.imu_readout = [1, int(round(roll_tilt * 10)),
                                              int(round(pitch_tilt * 10))]
                else:
                    controller.imu_readout = [0, 0, 0]
                    roll_tilt, pitch_tilt = 0.0, 0.0
                    if imu is not None:
                        _log_every("imu", "[Hardware Error] IMU read stale/failed; stabilization disabled")

                # --- LEVELLING INTEGRATOR ---------------------------------------
                # Accumulate the measured tilt into a correction; the gait is
                # built from the correction, not from the raw tilt. Only while
                # walking (that is the only time levelled frames are sent), and
                # only on a live IMU sample -- a dead IMU holds the correction
                # where it was rather than integrating a fake 0.
                if not controller.walking_enabled:
                    level_roll = level_pitch = 0.0
                    level_fault_since = None
                elif (levelling_on and imu_s is not None
                        and current_time - last_level_t >= LEVEL_PERIOD_S):
                    last_level_t = current_time
                    if abs(roll_tilt) > LEVEL_DEADBAND_DEG:
                        level_roll = max(-LEVEL_MAX_DEG, min(
                            LEVEL_MAX_DEG, level_roll + LEVEL_KI * roll_tilt))
                    if abs(pitch_tilt) > LEVEL_DEADBAND_DEG:
                        level_pitch = max(-LEVEL_MAX_DEG, min(
                            LEVEL_MAX_DEG, level_pitch + LEVEL_KI * pitch_tilt))
                    # Correction at its limit and the tilt it should be removing
                    # still large, in the same direction: either an axis sign is
                    # inverted (the correction is making things worse) or the
                    # slope is simply beyond what the legs can take out. Either
                    # way a maxed-out lean is not helping -- drop it.
                    pinned = ((abs(level_roll) >= LEVEL_MAX_DEG
                               and roll_tilt * level_roll > 0
                               and abs(roll_tilt) > LEVEL_FAULT_TILT_DEG)
                              or (abs(level_pitch) >= LEVEL_MAX_DEG
                                  and pitch_tilt * level_pitch > 0
                                  and abs(pitch_tilt) > LEVEL_FAULT_TILT_DEG))
                    if not pinned:
                        level_fault_since = None
                    elif level_fault_since is None:
                        level_fault_since = current_time
                    elif current_time - level_fault_since >= LEVEL_FAULT_S:
                        levelling_on = False
                        level_roll = level_pitch = 0.0
                        print("[LEVEL] Correction hit its limit without reducing the tilt "
                              f"(roll {roll_tilt:+.1f}, pitch {pitch_tilt:+.1f} deg). "
                              "Levelling is OFF until restart. Check the IMU axis signs "
                              "(attitude_height_offsets) before trusting it again.")

                # Levelling is differential leg height, computed per leg inside
                # build_gait via attitude_height_offsets -- there is no common
                # X/Y correction any more, because that only translated the body.
                if abs(roll_tilt) > 8.0 or abs(pitch_tilt) > 8.0:
                    _log_every("tilt", f"[IMU Warning] Large Tilt! Roll: {roll_tilt:.2f}, Pitch: {pitch_tilt:.2f}")

                chosen_direction = snap_target_dir
                # 1.0 unless something below decides the robot should not be
                # covering ground: mission complete, or the avoidance planner
                # slowing/halting it. 0.0 marches in place -- feet still lift
                # and the body stays IMU-levelled, unlike STOP which cuts torque.
                stride_scale = 1.0
                # Swing apex: the normal one unless an ENABLED terrain check
                # below raises it (never lowers it under SWING_HEIGHT).
                swing_height = SWING_HEIGHT
                if snap_mode == RobotMode.AUTONOMOUS and snap_nav_paused:
                    # Paused: hold position, do not advance the route. Same
                    # march-in-place command as mission end.
                    chosen_direction = 0
                    stride_scale = 0.0
                    _log_every("nav", "[NAV] Paused; holding position")
                elif snap_mode == RobotMode.AUTONOMOUS:
                    if not nav_s["has_fix"] or nav_s["age"] > 5.0 or fix_stale:
                        # Without a fix lat/lon are 0.0, which would produce a
                        # confident bearing from the Gulf of Guinea; a stale
                        # snapshot (nav poller wedged) or a latched-but-frozen
                        # fix from a receiver that went quiet is the same danger.
                        # Hold position -- do NOT fall through to chosen_direction,
                        # which still carries the last manual steering value and
                        # would walk the robot off blindly at full stride.
                        chosen_direction = 0
                        stride_scale = 0.0
                        _log_every("nav", "[NAV] No usable GPS fix; holding position")
                    elif heading_stale:
                        # filtered_heading is frozen at its last value. Driving
                        # on it curves the robot off course while calculate_nav
                        # still reports a shrinking turn error -- so hold.
                        chosen_direction = 0
                        stride_scale = 0.0
                        _log_every("nav", "[NAV] Compass heading stale; holding position")
                    else:
                        nav_data = nav_engine.calculate_nav(nav_s["lat"], nav_s["lon"], controller.filtered_heading)
                        if nav_data is not None:
                            chosen_direction = nav_data["turn"]
                        else:
                            # Route finished (or none was ever set). Previously
                            # chosen_direction fell through to whatever manual
                            # heading was last commanded and the robot walked
                            # off forever. March in place instead: it holds
                            # position, stays standing, and STAND or STOP from
                            # the dashboard is still the way to end the walk.
                            chosen_direction = 0
                            stride_scale = 0.0
                            _log_every("nav", "[NAV] Route complete; holding position")

                # --- VISION OBSTACLE AVOIDANCE ---------------------------------
                # Layered on top of whichever steering source is active, in both
                # MANUAL and AUTONOMOUS, so the toggle means the same thing
                # either way. The planner takes the direction the robot WANTS to
                # travel and returns the nearest one it can actually take.
                #
                # There is no explicit "rejoin the route" step and none is
                # needed: Navigator.calculate_nav recomputes the bearing from
                # the live GPS fix on every pass, so the instant avoidance stops
                # overriding, the heading already points at the waypoint from
                # wherever the detour ended. What the planner does add is
                # commitment -- without it, steering away would take the
                # obstacle out of frame, nav would aim straight back into it,
                # and the robot would oscillate on the spot forever.
                if avoider is not None:
                    if snap_avoid_enabled:
                        decision = avoider.plan(chosen_direction)
                        chosen_direction = decision.steer_deg
                        # min(), not assignment: avoidance may only ever SLOW
                        # the robot. Assigning would let a CLEAR decision (1.0)
                        # undo the mission-complete hold above and send it
                        # walking off the end of the route again.
                        stride_scale = min(stride_scale, decision.stride_scale)
                        with controller.serial_lock:
                            controller.avoid_state_code = AvoidState.CODES.get(decision.state, 0)
                            controller.avoid_steer = decision.steer_deg
                            controller.avoid_stride_scale = decision.stride_scale
                        if decision.overriding:
                            _log_every("avoid", f"[AVOID] {decision.state}: {decision.reason} "
                                  f"-> steer {decision.steer_deg:+.0f} deg, "
                                  f"stride x{decision.stride_scale:.2f}")
                    elif avoid_was_enabled:
                        # Toggled off. Clear the detour here rather than in the
                        # ROS callback so the planner's state machine is only
                        # ever touched from this thread.
                        avoider.planner.reset()
                        with controller.serial_lock:
                            controller.avoid_state_code = 0
                            controller.avoid_steer = 0.0
                            controller.avoid_stride_scale = 1.0
                avoid_was_enabled = snap_avoid_enabled

                # --- TOF TERRAIN CHECK -------------------------------------------
                # Odometry and attitude are fed every pass, enabled or not, so
                # the map is already right the moment it is switched on. The
                # motion is what the legs were LAST SENT (0 when not walking):
                # the map is only as good as that dead reckoning.
                if terrain is not None:
                    walking_now = controller.walking_enabled
                    if walking_now and not terrain_was_walking:
                        # New walk: forget the last one (the robot may have
                        # been carried between trials) and start a new CSV.
                        terrain.reset()
                        if terrain_log_dir and terrain_log is None:
                            try:
                                terrain_log = TerrainLog(terrain_log_dir, label=terrain_label)
                                print(f"[TOF] logging to {terrain_log.path}")
                            except Exception as e:
                                print(f"[TOF] cannot open the terrain log: {e}")
                    elif terrain_log is not None and not walking_now:
                        terrain_log.close()
                        terrain_log = None
                    terrain_was_walking = walking_now
                    if walking_now:
                        fwd_cm, yaw_cycle = controller.command_motion(snap_last_dir, snap_last_stride)
                    else:
                        fwd_cm, yaw_cycle = 0.0, 0.0
                    terrain.set_motion(fwd_cm, yaw_cycle)
                    terrain.set_attitude(roll_tilt, pitch_tilt)

                    # Planned every pass, enabled or not ("shadow mode"): a
                    # blind run still logs what the check would have done,
                    # which is the comparison the experiment needs. It is
                    # only ACTED on when enabled. The yaw is the one about to
                    # be sent, so the worker checks the turn as well.
                    tdec = terrain.plan(
                        yaw_deg=controller.command_motion(chosen_direction, 1.0)[1])
                    if snap_terrain_enabled:
                        # min(), never assignment -- see the avoidance note.
                        stride_scale = min(stride_scale, tdec.stride_scale)
                        if TERRAIN_SWING_ENABLED:
                            # Clear a low obstacle in a front foot's path by
                            # lifting higher instead of shortening the stride.
                            swing_height = max(SWING_HEIGHT, min(
                                SWING_HEIGHT_MAX, tdec.swing_height_cm))
                        if tdec.state == TerrainState.BLOCKED and not tdec.turn_ok:
                            # BLOCKED and even turning in place would put a
                            # foot somewhere unsafe: march in place straight.
                            # Never on turn_ok alone: outside BLOCKED a turn
                            # request is not cancelled (plan() only ever
                            # clears turn_ok when BLOCKED anyway).
                            chosen_direction = 0
                        with controller.serial_lock:
                            controller.terrain_state_code = TerrainState.CODES.get(tdec.state, 0)
                            controller.terrain_stride_scale = tdec.stride_scale
                            controller.terrain_side_code = TerrainState.SIDE_CODES.get(tdec.blocked_side, 0)
                            controller.terrain_leg_codes = [
                                Foothold.CODES.get(tdec.legs[l].status, 0) if l in tdec.legs else 0
                                for l in LEG_ORDER]
                        if tdec.overriding:
                            _log_every("terrain", f"[TOF] {tdec.state}: {tdec.reason} "
                                                  f"-> stride x{tdec.stride_scale:.2f}")
                        elif tdec.state == TerrainState.OFF and controller.walking_enabled:
                            # Fails open, like avoidance: a dead ToF must not
                            # stop the robot -- but say loudly that it is blind.
                            _log_every("terrain_off", "[TOF] Terrain check is ON but has no "
                                                      "depth frames -- walking unchecked")
                    elif terrain_was_enabled:
                        with controller.serial_lock:
                            controller.terrain_state_code = 0
                            controller.terrain_stride_scale = 1.0
                            controller.terrain_side_code = 0
                            controller.terrain_leg_codes = [0, 0, 0, 0]
                    terrain_was_enabled = snap_terrain_enabled
                    if terrain_log is not None:
                        pose = terrain.odometry.pose()
                        terrain_log.write(tdec, {
                            'x_cm': round(pose.x, 1), 'y_cm': round(pose.y, 1),
                            'yaw_deg': round(math.degrees(pose.yaw), 1),
                            'ground_z_cm': round(terrain.ground_z, 1),
                            'roll_deg': round(roll_tilt, 2),
                            'pitch_deg': round(pitch_tilt, 2),
                            'sent_stride': snap_last_stride},
                            applied=snap_terrain_enabled)

                # Manual hold-in-place: march in place, exactly as avoidance's
                # BLOCKED state does (direction 0, stride 0). Applied last so
                # nothing above can turn or move the robot while it is held.
                # MANUAL only -- in AUTONOMOUS, nav Pause does this.
                if snap_mode == RobotMode.MANUAL and snap_manual_hold:
                    chosen_direction = 0
                    stride_scale = 0.0

                # What the robot would be told right now, walking or not --
                # Go builds its first gait from this (engage_walking).
                with controller.serial_lock:
                    controller.cmd_direction = chosen_direction
                    controller.cmd_stride_scale = stride_scale
                    controller.cmd_swing_height = swing_height

                # Nothing to do for a few seconds: stand on all four feet instead
                # of marching in place, and walk again when the command returns.
                # Only ever undoes a hold it made itself (hold_still.py).
                if hold_gov is not None:
                    with controller.serial_lock:
                        gov_standing = controller.standing
                        gov_pending = controller.walk_pending is not None
                        gov_walking = controller.walking_enabled
                    act = hold_gov.update(current_time, chosen_direction, stride_scale,
                                          gov_walking, gov_standing, gov_pending)
                    if act == "settle":
                        ok = controller.request_stand()
                        hold_gov.settled(ok, current_time)
                        if ok:
                            print("[HOLD] Nothing to do: standing still.")
                    elif act == "resume":
                        ok = controller.engage_walking()
                        hold_gov.resumed(ok, current_time)
                        if ok:
                            print("[HOLD] Moving again: walking resumed.")

                dir_delta = abs(chosen_direction - snap_last_dir) > 5
                # Compared on the accumulated CORRECTION, not the raw tilt: a
                # new frame is only worth sending when what the legs are being
                # asked to do has changed.
                pitch_delta = abs(level_pitch - snap_last_pitch) > LEVEL_RESEND_DEG
                roll_delta = abs(level_roll - snap_last_roll) > LEVEL_RESEND_DEG
                # Without this the robot could not halt for an obstacle while
                # already pointing the right way -- the heading would not have
                # changed, so nothing would trigger a resend.
                stride_delta = abs(stride_scale - snap_last_stride) > 0.05
                # A higher (or, once past the obstacle, lower again) swing is a
                # new frame too.
                swing_delta = abs(swing_height - snap_last_swing) > SWING_RESEND_CM

                # Gated on walking_enabled: home every leg, Stand, then Go from
                # the web dashboard arms this. Before that the legs simply hold
                # wherever homing/Stand left them.
                #
                # Also rate-limited: a frame costs 29.3 ms of wire time and
                # stalls the Pico's step clock while it lands, so pushing them
                # faster than MIN_GAIT_RESEND_S starves the gait instead of
                # steering it. Skipping does not lose the change -- last_sent_*
                # is only updated when a frame actually goes out, so the delta
                # stays tripped and the update leaves on the next eligible pass.
                resend_due = (current_time - last_gait_send) >= MIN_GAIT_RESEND_S
                if (controller.walking_enabled and resend_due
                        and (dir_delta or pitch_delta or roll_delta or stride_delta
                             or swing_delta)):
                    _log_every("reflex", f"[IMU Reflex] Levelling. Measured roll {roll_tilt:+.2f}, "
                                         f"pitch {pitch_tilt:+.2f} deg; correction roll "
                                         f"{level_roll:+.2f}, pitch {level_pitch:+.2f} deg")

                    # Body-twist steering; the mapping lives in gait_for_command.
                    new_angles = controller.gait_for_command(
                        chosen_direction, stride_scale,
                        roll_tilt=level_roll, pitch_tilt=level_pitch,
                        swing_height=swing_height)
                    controller.send_entire_gait(new_angles)
                    last_gait_send = current_time

                    with controller.serial_lock:
                        controller.last_sent_direction = chosen_direction
                        controller.last_sent_pitch = level_pitch
                        controller.last_sent_roll = level_roll
                        controller.last_sent_stride_scale = stride_scale
                        controller.last_sent_swing = swing_height

                if current_time - last_power_check > 1.0:
                    p = sensor_hub.power_snapshot()
                    # Published to the dashboard as [valid, current mA, voltage mV].
                    if p is not None and p["current"] is not None:
                        controller.power_readout = [1, int(round(p["current"] * 1000)),
                                                    int(round(p["voltage"] * 1000))]
                    else:
                        controller.power_readout = [0, 0, 0]
                    if p is not None:
                        # Voltage only -- see LOW_VOLT_THRESHOLD note. p["current"]
                        # is None (the shunt path is unverified).
                        if p["voltage"] < LOW_VOLT_THRESHOLD and (current_time - last_audio_warning > AUDIO_COOLDOWN):
                            if audio_engine is not None:
                                audio_engine.play(os.path.join(WAV_DIR, "low_battery.wav"))
                            last_audio_warning = current_time

                    # Battery pack (VBAT), not the 5 V rail above.
                    pack_mv = controller.pack_voltage_mv()
                    pack_audio_every = (PACK_CUTOFF_AUDIO_EVERY_S if 0 <= pack_mv < PACK_CUTOFF_MV
                                        else PACK_LOW_AUDIO_EVERY_S)
                    if 0 <= pack_mv < PACK_LOW_MV and (current_time - last_pack_warning >= pack_audio_every):
                        print(f"[PACK] Low battery: {pack_mv / 1000:.2f} V")
                        if audio_engine is not None:
                            audio_engine.play(os.path.join(WAV_DIR, "low_battery.wav"))
                        last_pack_warning = current_time
                    if 0 <= pack_mv < PACK_CUTOFF_MV:
                        if pack_cutoff_since is None:
                            pack_cutoff_since = current_time
                        with controller.serial_lock:
                            walking = controller.walking_enabled
                        if walking and current_time - pack_cutoff_since >= PACK_CUTOFF_HOLD_S:
                            print(f"[PACK] {pack_mv / 1000:.2f} V is below the cutoff "
                                  f"({PACK_CUTOFF_MV / 1000:.1f} V) -- stopping the walk, "
                                  f"holding the stand pose.")
                            # Holds every leg at the stand pose under power --
                            # NOT request_stop(), which cuts torque and drops it.
                            controller.settle_to_stand()
                    else:
                        pack_cutoff_since = None
                    last_power_check = current_time

                for s, line in controller.read_pico_lines():
                    controller.record_event_line(s, line)   # dashboard log only
                    if controller.register_leg_announcement(s, line):
                        continue
                    if controller.record_motor_currents(line):
                        continue
                    if controller.record_pack_voltage(line):
                        continue
                    if controller.record_leg_pose(line):
                        continue
                    if controller.record_link_stats(line):
                        continue
                    if controller.handle_pi_link_lost(line):
                        continue
                    if feet is not None and feet.handle_line(line):
                        continue
                    if line.startswith("NOTHOMED,"):
                        # The Pico dropped a motion frame because it has no
                        # encoder zero (it reset, or was never homed).
                        _log_every("nothomed" + s.port,
                                   f"[PICO] {s.port}: refused a motion frame -- that leg "
                                   "is not homed. Stop, place it and home it.")
                        continue
                    if line.startswith("FAULT,"):
                        # The Pico's main loop hit an exception. It has zeroed
                        # its PWMs and is about to reset; the POS lines that
                        # follow will show it un-homed and stop the walk.
                        print(f"[PICO FAULT] {s.port}: firmware exception -- that "
                              f"controller is restarting. Read its USB console for the traceback.")
                        continue
                    if line.startswith("CONTACT,"):
                        # Emitted just ahead of the ABORTED it causes: the
                        # Pico read a swing-phase current spike as its foot
                        # touching down early.
                        parts = line.split(',')
                        try:
                            leg = LEG_NAMES.get(int(parts[1]), parts[1])
                            joint = parts[2]
                        except (IndexError, ValueError):
                            leg, joint = s.port, '?'
                        print(f"[CONTACT] {leg}: early touchdown ({joint} current "
                              f"spike mid-swing) -- recovering.")
                        continue
                    if line.startswith("ADCFAULT,"):
                        print(f"[ADC] {s.port}: current-sense ADC reads as dead -- "
                              f"that leg has no touchdown abort until it recovers.")
                        continue
                    if line.startswith("HOMED,"):
                        try:
                            homed_leg = int(line.split(',')[1])
                            with controller.serial_lock:
                                controller.homed[homed_leg] = True
                                # Freshly placed and zeroed: HOME_POSE is where
                                # this leg is until something moves it.
                                controller.moved_since_home[homed_leg] = False
                            print(f"{LEG_NAMES.get(homed_leg, homed_leg)} homed.")
                        except (IndexError, ValueError):
                            pass
                        continue
                    if line.startswith("STALL,"):
                        # Emitted just ahead of the ABORTED that actually drives
                        # recovery, and it is the only thing that says WHICH
                        # joint jammed and WHY the leg aborted -- CONTACT
                        # marks the other abort cause, an early touchdown.
                        # It used to fall through every branch here and vanish.
                        parts = line.split(',')
                        try:
                            leg = LEG_NAMES.get(int(parts[1]), parts[1])
                            joint = parts[2]
                        except (IndexError, ValueError):
                            leg, joint = s.port, '?'
                        print(f"[STALL] {leg}: {joint} joint jammed at full duty "
                              f"-- drive cut, recovering. Check for a mechanical "
                              f"obstruction before walking again.")
                        continue
                    if line.startswith("ABORTED"):
                        print(f"Hardware Stall Warning on UART: {s.port}")
                        if audio_engine is not None:
                            audio_engine.play(os.path.join(WAV_DIR, "abort_sound.wav"))
                        controller.handle_recovery(line, s)

                if feet is not None and feet.has_data():
                    _log_every("feet", "[FEET] " + feet.summary(), every_s=30.0)

                # Dashboard / app link watchdog and re-identify (see methods).
                controller.check_client_link()
                controller.service_reidentify()

                if current_time - last_status_publish > 0.2:
                    # Read-only extras for the dashboard (see extra_readout).
                    wp_dist = None
                    if fix_ok:
                        wp_dist = nav_engine.distance_to_active(nav_s["lat"], nav_s["lon"])
                    hdop = nav_s.get("hdop") if fix_ok else None
                    vision_ms = None
                    if avoider is not None and avoider.available:
                        v_cost, v_age, v_ms = avoider.snapshot()
                        if v_cost is not None and v_ms is not None and v_age <= 3.0:
                            vision_ms = v_ms
                    cpu_temp, throttle = pi_health.snapshot()
                    controller.extra_readout = [
                        int(round(wp_dist * 10)) if wp_dist is not None else -1,
                        int(round(hdop * 100)) if hdop is not None else -1,
                        int(round(vision_ms)) if vision_ms is not None else -1,
                        int(round(cpu_temp * 10)) if cpu_temp is not None else -1,
                        int(throttle) if throttle is not None else -1,
                    ]
                    controller.publish_homing_status()
                    last_status_publish = current_time
                    if current_time - last_oled_refresh > 2.0:
                        # Live health (compass/GPS dropouts update it), not the
                        # boot-time snapshot, so the panel matches the dashboard.
                        disp.summary(health={k.upper(): v for k, v
                                             in controller.subsystem_health.items()},
                                     extra=(("HOLDING" if hold_gov is not None and hold_gov.held
                                             else "STOPPED") if not controller.walking_enabled
                                            else "WALKING"))
                        last_oled_refresh = current_time

                    # Watchdog: a poller that has not completed a loop in 2 s is
                    # blocked inside a hardware call. The snapshot fallbacks
                    # above already keep the robot walking; this just surfaces
                    # which bus is the problem.
                    down = [n for n, ok in sensor_hub.health(timeout=2.0).items() if not ok]
                    if down:
                        _log_every("stalled", f"[SENSOR] poller(s) stalled: {', '.join(down)}", every_s=5.0)

                time.sleep(0.01)
            except Exception as loop_err:
                print(f"[RUNTIME WARNING] Iteration skipped due to error: {loop_err}")
                time.sleep(0.01)

    except KeyboardInterrupt:
        print("\nShutting down controller hardware nodes safely...")
    finally:
        # First, so it lands even if a later cleanup step raises.
        disp.shutdown("stopped")
        controller.close_hardware()
        sensor_hub.stop()
        pi_health.stop()
        if avoider is not None:
            avoider.stop()
        if terrain is not None:
            terrain.stop()
        if terrain_log is not None:
            terrain_log.close()
        if cam is not None:
            cam.release()
        controller.destroy_node()
        streamer.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()