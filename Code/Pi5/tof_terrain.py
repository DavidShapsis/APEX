"""
tof_terrain.py
--------------
Foothold checking from the Arducam ToF depth camera: "scan, then commit".

No ROS, no serial. Like vision_obstacle.py, this module only ever sees depth
frames and returns a suggestion; pi5_main decides whether to act on it. A
failure in here degrades to "no terrain check", never to a robot that cannot
walk.

Pipeline
    depth frame -> 3D points (levelled with the IMU) -> height-registered onto
    a rolling elevation map -> per-leg foothold check for each candidate
    stride, at the yaw about to be sent -> stride_scale (+ turn_ok)

    Steps and drops are judged against the ground under each leg's CURRENT
    foot, not a fixed zero, so a steady ramp is not read as a step.

Why a map and not a per-frame check
    The camera sits on the nose and looks forward and down. The front feet land
    BEHIND the nose (hip at +33.75 cm, touchdown about +38.75 to +51 cm from the
    body center; the nose is at +47.5 cm), so the camera can never see where a
    foot is about to land in the frame it is landing in. It sees that ground a
    second or two earlier, further ahead. The ElevationMap keeps what was seen
    in a fixed ground ("odometry") frame, the Odometry integrates the commanded
    walking speed, and the foothold check reads the map where the feet will be.
    Same idea for the rear feet, which land in ground the front of the robot
    has already walked over.

How it plugs into pi5_main (same shape as obstacle avoidance; see the
"TOF TERRAIN" blocks there)
    guard = TerrainGuard(ToFCamera())
    guard.start()
    # every control-loop pass, with what the legs were last sent:
    guard.set_motion(fwd_stride_cm, yaw_deg_per_cycle)     # 0, 0 when not walking
    guard.set_attitude(roll_deg, pitch_deg)
    # next to the avoidance min(), with the yaw about to be sent:
    decision = guard.plan(yaw_deg=command_motion(direction, 1.0)[1])
    stride_scale = min(stride_scale, decision.stride_scale)
    if not decision.turn_ok:
        direction = 0

    min(), never assignment: terrain may only ever SLOW the robot, exactly like
    avoidance. stride_scale 0.0 with direction 0 marches in place, which puts
    each foot back where it already stood -- ground that is known to hold it.
    Stride 0 still TURNS if the direction asks for it, so when BLOCKED the
    turn in place is checked too, and turn_ok=False straightens it.

Sensor: Arducam Time of Flight Camera, SKU B0410. 240x180 depth, 30 fps on a
Pi, 70 deg diagonal FOV, 940 nm VCSEL, 2 m (near) / 4 m (far) range modes.
Arducam's Install_dependencies.sh adds `dtoverlay=arducam-pivariety,cam0` on a
Pi 5 and supports Debian 13 (Trixie). The Pi 5 needs the 15-to-22 pin FPC
cable, and the camera takes separate 5 V power from the GPIO header.

Run it
    python tof_terrain.py --selftest    synthetic terrain, no hardware
    python tof_terrain.py --coverage    what the configured mount can see
    python tof_terrain.py --live        on the robot: per-leg foothold status
    python tof_terrain.py --calibrate   on the robot, standing level on a flat
                                        floor: fits MOUNT_PITCH_DOWN_DEG and
                                        MOUNT_Z_CM (add --imu-roll/--imu-pitch)
"""

import argparse
import csv
import math
import os
import threading
import time

import numpy as np

try:
    import ArducamDepthCamera as ac
except ImportError:                                     # pragma: no cover
    ac = None

from inverse_kinematics.ik_and_gait import (
    FRONT_LEGS, GAIT_STEPS, HIP_POSITIONS, LEFT_LEGS, LEG_NAMES, LEG_ORDER,
    SWING_STEPS,
)


# =============================================================================
# Configuration
# =============================================================================

# --- Sensor -----------------------------------------------------------------
SENSOR_W, SENSOR_H = 240, 180
SENSOR_DIAG_FOV_DEG = 70.0      # only used if the SDK does not report fx/fy
# Near mode. Everything the footholds need is within ~1.5 m of the nose, and
# the shorter mode is the one to use when nothing further is needed.
RANGE_MM = 2000
# Same default Arducam's own preview uses for masking low-confidence pixels.
MIN_CONFIDENCE = 30
MIN_RANGE_CM = 10.0
MAX_RANGE_CM = 180.0
# Only every Nth pixel in each direction is projected. 2 -> 120x90 = 10,800
# points per frame, plenty for 2 cm cells and cheap on the Pi 5.
PIXEL_STEP = 2

# --- Mount: MEASURE THESE ON THE ROBOT ---------------------------------------
# Body frame: +X right, +Y forward (same as ik_and_gait), +Z up, origin on the
# ground under the body center when standing level. The nose of the 950 mm
# shell is at +47.5 cm. Run --coverage after changing these.
MOUNT_X_CM = 0.0
MOUNT_Y_CM = 47.5
MOUNT_Z_CM = 34.0
MOUNT_PITCH_DOWN_DEG = 45.0
# True if the camera is mounted upside down (rotates the image 180 deg).
# CHECK THIS WHENEVER THE CAMERA IS REMOUNTED OR TURNED OVER. If it is wrong the
# floor reads as a wall, every step looks like a drop, and the terrain check
# will slow or block the robot for no reason. After changing it, confirm the
# depth view is upright (floor near the robot at the BOTTOM of the picture, far
# floor at the top), then re-run --calibrate with the robot level on a flat
# floor. See "Camera orientation" in HARDWARE.md.
MOUNT_FLIPPED = False

# --- Robot (must match pi5_main.py) -----------------------------------------
STAND_HEIGHT_CM = 36.0          # pi5_main.STAND_HEIGHT; attitude pivot height
SWING_HEIGHT_CM = 5.0           # pi5_main.SWING_HEIGHT
STEP_TICK_S = 0.090             # pi5_main.STEP_TICK_S
NOMINAL_STRIDE_CM = 10.0        # pi5_main.gait_for_command: 10.0 * stride_scale
# Points inside this body-frame box are the robot itself, not terrain.
SELF_BOX_X_CM = 35.0
SELF_BOX_Y_CM = (-50.0, 47.0)

# --- Elevation map ----------------------------------------------------------
CELL_CM = 2.0
MAP_SIZE_CM = 400.0
# A cell's estimate is a running mean over at most this many frames, so it
# keeps adapting if odometry drifts instead of freezing on old data.
MAX_CELL_WEIGHT = 10.0
# The grid is shifted (not cleared) once the body is this far off its center.
RECENTER_CM = 100.0
# Height registration. The odometry has no height, and every frame measures
# heights from the ground the robot stands on NOW, so once it has climbed a
# ramp a new frame no longer agrees with what the map stored lower down. Each
# frame is shifted onto the map by the median disagreement over the cells
# both have seen; that shift is also where the robot's ground now sits.
REGISTER_MIN_WEIGHT = 3         # map cells seen at least this often anchor a frame
REGISTER_MIN_CELLS = 40         # fewer shared cells: keep the last shift

# --- Foothold thresholds (tune on the real course) --------------------------
FOOT_RADIUS_CM = 4.0            # foot pad radius (MEASURE)
# Extra radius checked around each touchdown, for odometry drift and the foot
# not landing exactly where planned. Patch radius = foot + margin.
SAFETY_MARGIN_CM = 5.0
RING_WIDTH_CM = 5.0             # ring outside the patch used for occlusion
MIN_COVERAGE = 0.5              # below this the patch is UNKNOWN (or OCCLUDED)
# A patch with this much of its ring mapped should itself be fully mapped.
# If part of it is missing, the camera could not see into it -- the classic
# signature of a hole or trench whose near edge hides its floor.
OCCLUSION_RING_COVERAGE = 0.8
OCCLUSION_PATCH_COVERAGE = 0.85
MAX_STEP_UP_CM = 3.0
MAX_STEP_DOWN_CM = 3.0
EDGE_FRACTION = 0.25            # part of the patch off-level = foot on an edge
MAX_SLOPE_DEG = 20.0
MAX_ROUGHNESS_CM = 2.0          # residual std after a plane fit
SWING_MARGIN_CM = 1.5           # toe clearance kept under the swing apex
# Adaptive swing height. When something in a front foot's swing path is taller
# than the toe clears at SWING_HEIGHT_CM, the check may ask for a higher swing
# instead of shortening the stride. The ceiling is the KNEE, not the geometry:
# the 188:1 knee motor runs at ~59% of its free speed at a 5 cm swing and the
# demand grows ~10 points per cm (70% at 6, 80% at 7, 91% at 8, over 100% from
# 9 cm). 6 cm is the most that keeps the worst case in the walking envelope
# (turning, +-4 cm levelling offsets, 4 cm body shift) at 79%, the same bound
# pi5_main already accepts for turns. pi5_main clamps to its own
# SWING_HEIGHT_MAX as a second line. Do NOT raise this without re-measuring
# knee rate and motor current on the robot.
MAX_SWING_HEIGHT_CM = 6.0
SWING_HEIGHT_STEP_CM = 0.5
SWING_LADDER = tuple(SWING_HEIGHT_CM + SWING_HEIGHT_STEP_CM * i for i in range(
    int(round((MAX_SWING_HEIGHT_CM - SWING_HEIGHT_CM) / SWING_HEIGHT_STEP_CM)) + 1))
# Once raised, the swing stays up until the body has walked this far: the rear
# feet cross the ground the front feet saw, a hip spacing (67.5 cm) later, and
# the check only looks at the front feet.
SWING_HOLD_CM = 80.0
MIN_PATCH_CELLS = 6

# --- Planner ----------------------------------------------------------------
STRIDE_CANDIDATES = (1.0, 0.75, 0.5, 0.25, 0.0)
# Front-foot ground not mapped yet (e.g. right after standing up): walk, but
# no faster than this, until it has been seen.
UNKNOWN_STRIDE_SCALE = 0.5
# Rear feet land in ground the front of the robot already crossed, so an
# unmapped rear touchdown (only happens in the first meter) does not slow it.
REAR_UNKNOWN_OK = True
# Slowing down is immediate; speeding back up waits this long, so a hazard at
# the edge of a band cannot make the stride flicker every frame.
RISE_HOLD_S = 1.5
STALE_AFTER_S = 0.5             # no fused frame for this long -> OFF
# The camera runs at 30 fps, but every processed frame is a few ms of Python
# competing with the control loop for the GIL. Every frame is still READ (so
# the SDK never hands back a stale one); only this many a second are used.
MAX_PROCESS_HZ = 12.0
# Turning checks are only trusted for the yaw they were computed with. A
# request that differs by more than this waits for the next frame's checks.
YAW_MATCH_DEG = 0.5
# Checks run once per frame but are used until the next one, and the body
# keeps walking meanwhile. Each touchdown band is stretched forward by this
# much walking time to cover that gap (and the gait resend delay).
CHECK_LATENCY_S = 0.3


STANCE_FRACTION = 1.0 - SWING_STEPS / GAIT_STEPS


def body_cm_per_cycle(fwd_cm):
    """Distance the body travels per gait cycle for a commanded stride.

    Each planted foot sweeps fwd_cm backward over the stance part of the cycle
    (STANCE_FRACTION of it), and the body moves at that rate the whole cycle.
    10 cm -> 12.4 cm per 2.34 s cycle, matching pi5_main's notes.
    """
    return fwd_cm / STANCE_FRACTION


def body_yaw_per_cycle(yaw_deg):
    """Same for turning: body_twist_xy_path rotates each planted foot through
    the commanded yaw over the stance part only, so the body turns 26/21 of
    it per cycle."""
    return yaw_deg / STANCE_FRACTION


def cycle_seconds():
    return GAIT_STEPS * STEP_TICK_S


# =============================================================================
# Geometry
# =============================================================================

class CameraIntrinsics:
    """Pinhole model. Arducam's own point-cloud code treats depth as Z-depth
    along the optical axis: x = (u - cx) * z / fx, y = (v - cy) * z / fy."""

    def __init__(self, fx, fy, cx, cy, width, height):
        self.fx, self.fy = float(fx), float(fy)
        self.cx, self.cy = float(cx), float(cy)
        self.width, self.height = int(width), int(height)

    @classmethod
    def from_fov(cls, width=SENSOR_W, height=SENSOR_H,
                 diag_fov_deg=SENSOR_DIAG_FOV_DEG):
        half_diag_px = 0.5 * math.hypot(width, height)
        f = half_diag_px / math.tan(math.radians(diag_fov_deg) / 2.0)
        return cls(f, f, width / 2.0, height / 2.0, width, height)

    def scaled(self, factor):
        """Same lens at a lower resolution (factor 0.5 -> half size)."""
        return CameraIntrinsics(self.fx * factor, self.fy * factor,
                                self.cx * factor, self.cy * factor,
                                round(self.width * factor),
                                round(self.height * factor))

    def ray_grid(self, step=1):
        """Unnormalised camera-frame rays (z component 1) for every `step`th
        pixel, shape (rows, cols, 3), plus the pixel index slices used."""
        v = np.arange(0, self.height, step, dtype=np.float32)
        u = np.arange(0, self.width, step, dtype=np.float32)
        uu, vv = np.meshgrid(u, v)
        rays = np.stack([(uu - self.cx) / self.fx,
                         (vv - self.cy) / self.fy,
                         np.ones_like(uu)], axis=-1)
        return rays, (slice(0, self.height, step), slice(0, self.width, step))

    def __repr__(self):
        return (f"CameraIntrinsics(fx={self.fx:.1f}, fy={self.fy:.1f}, "
                f"cx={self.cx:.1f}, cy={self.cy:.1f}, {self.width}x{self.height})")


class MountPose:
    """Where the camera sits on the body and how far it is pitched down."""

    def __init__(self, x_cm=MOUNT_X_CM, y_cm=MOUNT_Y_CM, z_cm=MOUNT_Z_CM,
                 pitch_down_deg=MOUNT_PITCH_DOWN_DEG):
        self.position = np.array([x_cm, y_cm, z_cm], dtype=np.float64)
        self.pitch_down_deg = float(pitch_down_deg)

    def rotation(self):
        """3x3 matrix taking camera-frame vectors (x right, y down in the
        image, z out of the lens) into the body frame."""
        t = math.radians(self.pitch_down_deg)
        s, c = math.sin(t), math.cos(t)
        # Columns: where the camera's x, y and z axes point in the body frame.
        return np.array([[1.0, 0.0, 0.0],
                         [0.0, -s, c],
                         [0.0, -c, -s]])


def attitude_rotation(roll_deg, pitch_deg):
    """Body frame -> level frame, using the repo's IMU convention (see
    ik_and_gait.attitude_height_offsets): positive roll = right side down,
    positive pitch = nose up."""
    p, r = math.radians(pitch_deg), math.radians(roll_deg)
    rx = np.array([[1, 0, 0],
                   [0, math.cos(p), -math.sin(p)],
                   [0, math.sin(p), math.cos(p)]])
    ry = np.array([[math.cos(r), 0, math.sin(r)],
                   [0, 1, 0],
                   [-math.sin(r), 0, math.cos(r)]])
    return rx @ ry


class BodyPose:
    """Body position and heading in the odometry (ground) frame. yaw is CCW
    positive, matching body_twist_xy_path."""

    __slots__ = ("x", "y", "yaw")

    def __init__(self, x=0.0, y=0.0, yaw=0.0):
        self.x, self.y, self.yaw = float(x), float(y), float(yaw)

    def to_odom(self, xy):
        """Body-frame (..., 2) points -> odometry frame."""
        xy = np.asarray(xy, dtype=np.float64)
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        ox = c * xy[..., 0] - s * xy[..., 1] + self.x
        oy = s * xy[..., 0] + c * xy[..., 1] + self.y
        return np.stack([ox, oy], axis=-1)

    def advanced(self, dist_cm, dyaw_rad):
        """The pose after walking dist_cm forward while turning dyaw_rad, as
        one constant-curvature arc (mid-heading chord, like Odometry)."""
        mid = self.yaw + 0.5 * dyaw_rad
        return BodyPose(self.x - math.sin(mid) * dist_cm,
                        self.y + math.cos(mid) * dist_cm,
                        self.yaw + dyaw_rad)

    def __repr__(self):
        return f"BodyPose(x={self.x:.1f}, y={self.y:.1f}, yaw={math.degrees(self.yaw):.1f}deg)"


class Odometry:
    """Dead reckoning from the commanded gait. Good to a few percent over the
    ~1 m the map needs; the map's capped cell weights absorb the rest."""

    def __init__(self):
        self._lock = threading.Lock()
        self.reset()

    def reset(self, now=None):
        with self._lock:
            self._pose = BodyPose()
            self._speed = 0.0           # cm/s along body +Y
            self._yaw_rate = 0.0        # rad/s, CCW positive
            # None until the first call, so the odometry adopts whatever clock
            # its caller uses (time.monotonic() on the robot, a sim clock in tests).
            self._t = now

    def set_motion(self, fwd_cm_per_cycle, yaw_deg_per_cycle=0.0, now=None):
        """Call with exactly what was just sent to the legs."""
        now = time.monotonic() if now is None else now
        with self._lock:
            self._advance(now)
            period = cycle_seconds()
            self._speed = body_cm_per_cycle(fwd_cm_per_cycle) / period
            self._yaw_rate = math.radians(body_yaw_per_cycle(yaw_deg_per_cycle)) / period

    def pose(self, now=None):
        now = time.monotonic() if now is None else now
        with self._lock:
            self._advance(now)
            p = self._pose
            return BodyPose(p.x, p.y, p.yaw)

    def _advance(self, now):
        if self._t is None:
            self._t = now
            return
        dt = now - self._t
        if dt <= 0.0:
            return
        p = self._pose
        mid_yaw = p.yaw + 0.5 * self._yaw_rate * dt
        d = self._speed * dt
        # Body forward (+Y) in the odom frame is (-sin yaw, cos yaw).
        p.x += -math.sin(mid_yaw) * d
        p.y += math.cos(mid_yaw) * d
        p.yaw += self._yaw_rate * dt
        self._t = now


# =============================================================================
# Camera
# =============================================================================

class DepthFrame:
    """Z-depth in cm (NaN where invalid) and the monotonic time it was read."""

    __slots__ = ("depth_cm", "t")

    def __init__(self, depth_cm, t):
        self.depth_cm = depth_cm
        self.t = t


class ToFCamera:
    """Arducam ToF camera over CSI, through the ArducamDepthCamera package.

    Install on the Pi with Arducam's Install_dependencies.sh
    (github.com/ArduCAM/Arducam_tof_camera), then reboot.
    """

    def __init__(self, index=0, range_mm=RANGE_MM, min_confidence=MIN_CONFIDENCE,
                 timeout_ms=200, flipped=MOUNT_FLIPPED, logger=None):
        self.index = index
        self.range_mm = range_mm
        self.min_confidence = min_confidence
        self.timeout_ms = timeout_ms
        self.flipped = flipped
        self.log = logger or (lambda msg: print(f"[TOF] {msg}"))
        self._cam = None
        self.intrinsics = CameraIntrinsics.from_fov()

    @property
    def is_open(self):
        return self._cam is not None

    def open(self):
        if ac is None:
            raise RuntimeError("ArducamDepthCamera is not installed -- run "
                               "Arducam's Install_dependencies.sh")
        cam = ac.ArducamCamera()
        ret = cam.open(ac.Connection.CSI, self.index)
        if ret != 0:
            raise RuntimeError(f"ToF camera open failed (error {ret}); check the "
                               "ribbon, the 5 V power lead and the dtoverlay line")
        ret = cam.start(ac.FrameType.DEPTH)
        if ret != 0:
            cam.close()
            raise RuntimeError(f"ToF camera start failed (error {ret})")
        cam.setControl(ac.Control.RANGE, self.range_mm)
        info = cam.getCameraInfo()
        self._cam = cam
        self.intrinsics = self._read_intrinsics(cam, info.width, info.height)
        self.log(f"open: {info.width}x{info.height}, range {self.range_mm} mm, "
                 f"{self.intrinsics}")
        return self

    def _read_intrinsics(self, cam, width, height):
        # The SDK reports intrinsics x100 (see Arducam's ROS 2 point-cloud
        # example). Fall back to the datasheet FOV if they are missing.
        try:
            fx = cam.getControl(ac.Control.INTRINSIC_FX) / 100.0
            fy = cam.getControl(ac.Control.INTRINSIC_FY) / 100.0
            cx = cam.getControl(ac.Control.INTRINSIC_CX) / 100.0
            cy = cam.getControl(ac.Control.INTRINSIC_CY) / 100.0
            if fx > 1 and fy > 1 and 0 < cx < width and 0 < cy < height:
                return CameraIntrinsics(fx, fy, cx, cy, width, height)
        except Exception as e:
            self.log(f"no intrinsics from SDK ({e}); using the 70 deg FOV")
        return CameraIntrinsics.from_fov(width, height)

    def read(self):
        """Newest depth frame, or None on timeout."""
        if self._cam is None:
            return None
        frame = self._cam.requestFrame(self.timeout_ms)
        if frame is None or not isinstance(frame, ac.DepthData):
            return None
        try:
            # Copy before releasing: the SDK reuses the buffer.
            depth = np.array(frame.depth_data, dtype=np.float32, copy=True) / 10.0
            conf = np.array(frame.confidence_data, dtype=np.float32, copy=True)
        finally:
            self._cam.releaseFrame(frame)
        depth[(conf < self.min_confidence) | (depth <= 0.0)] = np.nan
        if self.flipped:
            depth = depth[::-1, ::-1].copy()
        return DepthFrame(depth, time.monotonic())

    def close(self):
        if self._cam is not None:
            try:
                self._cam.stop()
                self._cam.close()
            finally:
                self._cam = None

    def __enter__(self):
        return self.open()

    def __exit__(self, *exc):
        self.close()


# =============================================================================
# Depth -> points
# =============================================================================

class DepthProjector:
    """Turns a depth frame into terrain points in the LEVEL body frame:
    x right, y forward, z = height above the ground the robot stands on."""

    def __init__(self, intrinsics=None, mount=None, pixel_step=PIXEL_STEP,
                 stand_height_cm=STAND_HEIGHT_CM):
        self.mount = mount or MountPose()
        self.pixel_step = pixel_step
        self.stand_height_cm = stand_height_cm
        self.set_intrinsics(intrinsics or CameraIntrinsics.from_fov())

    def set_intrinsics(self, intrinsics):
        self.intrinsics = intrinsics
        rays, self._pix = intrinsics.ray_grid(self.pixel_step)
        self._rays = rays.reshape(-1, 3).astype(np.float64)

    def project(self, depth_cm, roll_deg=0.0, pitch_deg=0.0):
        """(N, 3) points. Invalid, out-of-range and self-hit pixels dropped."""
        z = np.asarray(depth_cm, dtype=np.float64)[self._pix].reshape(-1)
        ok = np.isfinite(z) & (z >= MIN_RANGE_CM) & (z <= MAX_RANGE_CM)
        cam_pts = self._rays[ok] * z[ok, None]
        body = cam_pts @ self.mount.rotation().T + self.mount.position
        # Level it: rotate about the body center at hip height.
        pivot = np.array([0.0, 0.0, self.stand_height_cm])
        level = (body - pivot) @ attitude_rotation(roll_deg, pitch_deg).T + pivot
        inside = ((np.abs(level[:, 0]) < SELF_BOX_X_CM)
                  & (level[:, 1] > SELF_BOX_Y_CM[0])
                  & (level[:, 1] < SELF_BOX_Y_CM[1]))
        return level[~inside]


# =============================================================================
# Elevation map
# =============================================================================

class ElevationMap:
    """Square height grid in the odometry frame. NaN = never seen."""

    def __init__(self, cell_cm=CELL_CM, size_cm=MAP_SIZE_CM,
                 max_weight=MAX_CELL_WEIGHT):
        self.cell = float(cell_cm)
        self.n = int(round(size_cm / cell_cm))
        self.max_weight = float(max_weight)
        self.origin = np.array([-size_cm / 2.0, -size_cm / 2.0])
        self.height = np.zeros((self.n, self.n), dtype=np.float32)
        self.weight = np.zeros((self.n, self.n), dtype=np.float32)
        self.version = 0

    @property
    def center(self):
        return self.origin + self.n * self.cell / 2.0

    def _ij(self, xy):
        ij = np.floor((np.asarray(xy) - self.origin) / self.cell).astype(np.int64)
        return ij[..., 0], ij[..., 1]         # column (x), row (y)

    def recenter(self, xy, threshold_cm=RECENTER_CM):
        """Shift the grid by whole cells so `xy` is near its center, keeping
        everything that is still inside."""
        off = np.asarray(xy, dtype=np.float64) - self.center
        if np.all(np.abs(off) < threshold_cm):
            return False
        shift = np.round(off / self.cell).astype(int)        # (dx, dy) cells
        for arr in (self.height, self.weight):
            moved = np.zeros_like(arr)
            sx, sy = shift
            src_r = slice(max(0, sy), self.n + min(0, sy))
            dst_r = slice(max(0, -sy), self.n + min(0, -sy))
            src_c = slice(max(0, sx), self.n + min(0, sx))
            dst_c = slice(max(0, -sx), self.n + min(0, -sx))
            moved[dst_r, dst_c] = arr[src_r, src_c]
            arr[...] = moved
        self.origin += shift * self.cell
        self.version += 1
        return True

    def frame_cells(self, xyz):
        """(flat cell indices, mean height per cell) for one frame of
        odometry-frame points. Each cell gets one observation per frame (the
        mean of its points), so near cells, which collect many pixels, do not
        outweigh far ones."""
        if len(xyz) == 0:
            return np.zeros(0, dtype=np.int64), np.zeros(0)
        ix, iy = self._ij(xyz[:, :2])
        ok = (ix >= 0) & (ix < self.n) & (iy >= 0) & (iy < self.n)
        flat = iy[ok] * self.n + ix[ok]
        counts = np.bincount(flat, minlength=self.n * self.n)
        sums = np.bincount(flat, weights=xyz[ok, 2], minlength=self.n * self.n)
        hit = np.nonzero(counts)[0]
        return hit, sums[hit] / counts[hit]

    def height_offset(self, cells, means, min_weight=REGISTER_MIN_WEIGHT,
                      min_cells=REGISTER_MIN_CELLS):
        """Median (frame - map) height over the cells this frame shares with
        map cells seen at least min_weight times, or None if fewer than
        min_cells are shared. A median, so a moved object or the edge of a
        hole the odometry has slightly misplaced does not drag it."""
        if len(cells) == 0:
            return None
        seen = self.weight.reshape(-1)[cells] >= min_weight
        if int(seen.sum()) < min_cells:
            return None
        return float(np.median(means[seen] - self.height.reshape(-1)[cells[seen]]))

    def fuse_cells(self, cells, means):
        if len(cells) == 0:
            return
        h = self.height.reshape(-1)
        w = self.weight.reshape(-1)
        w_old = w[cells]
        h[cells] = (h[cells] * w_old + means) / (w_old + 1.0)
        w[cells] = np.minimum(w_old + 1.0, self.max_weight)
        self.version += 1

    def fuse(self, xyz):
        """Add one frame of odometry-frame points, as measured (no
        registration)."""
        self.fuse_cells(*self.frame_cells(xyz))

    def sample(self, xy):
        """Heights at (..., 2) odometry points; NaN where unseen or off-map."""
        ix, iy = self._ij(xy)
        ok = (ix >= 0) & (ix < self.n) & (iy >= 0) & (iy < self.n)
        out = np.full(ix.shape, np.nan, dtype=np.float64)
        seen = np.zeros(ix.shape, dtype=bool)
        seen[ok] = self.weight[iy[ok], ix[ok]] > 0
        out[seen] = self.height[iy[seen], ix[seen]]
        return out

    def disk_offsets(self, r_in_cm, r_out_cm):
        """Cell-center offsets (M, 2) with r_in <= |d| <= r_out."""
        k = int(math.ceil(r_out_cm / self.cell))
        g = np.arange(-k, k + 1) * self.cell
        dx, dy = np.meshgrid(g, g)
        d = np.hypot(dx, dy)
        keep = (d >= r_in_cm) & (d <= r_out_cm)
        return np.stack([dx[keep], dy[keep]], axis=-1)


# =============================================================================
# Foothold evaluation
# =============================================================================

class Foothold:
    SAFE = "SAFE"
    UNKNOWN = "UNKNOWN"             # not mapped yet
    OCCLUDED = "OCCLUDED"           # surroundings mapped, patch not: a hole
    STEP_UP = "STEP_UP"
    DROP = "DROP"
    EDGE = "EDGE"                   # foot would land across an edge
    SLOPE = "SLOPE"
    ROUGH = "ROUGH"
    SWING_BLOCKED = "SWING_BLOCKED"  # toe would hit something on the way

    UNSAFE = frozenset({OCCLUDED, STEP_UP, DROP, EDGE, SLOPE, ROUGH, SWING_BLOCKED})
    # Worst first, for combining several samples into one leg status. Also
    # the wire code in pi5_main's status message (stream_server mirrors it).
    SEVERITY = {SAFE: 0, UNKNOWN: 1, ROUGH: 2, SLOPE: 3, EDGE: 4,
                STEP_UP: 5, SWING_BLOCKED: 6, DROP: 7, OCCLUDED: 8}
    CODES = SEVERITY


class FootholdResult:
    # swing_cm: the lowest swing height on SWING_LADDER whose apex clears this
    # touchdown's swing path (SWING_HEIGHT_CM when nothing needs more).
    __slots__ = ("status", "xy", "median_cm", "coverage", "slope_deg", "rough_cm",
                 "swing_cm")

    def __init__(self, status, xy=(0.0, 0.0), median_cm=float("nan"),
                 coverage=0.0, slope_deg=float("nan"), rough_cm=float("nan"),
                 swing_cm=SWING_HEIGHT_CM):
        self.swing_cm = swing_cm
        self.status = status
        self.xy = (float(xy[0]), float(xy[1]))
        self.median_cm = median_cm
        self.coverage = coverage
        self.slope_deg = slope_deg
        self.rough_cm = rough_cm

    @property
    def unsafe(self):
        return self.status in Foothold.UNSAFE

    def __repr__(self):
        return (f"<{self.status} cov={self.coverage:.2f} med={self.median_cm:+.1f}cm "
                f"slope={self.slope_deg:.0f}deg rough={self.rough_cm:.1f}cm>")


class FootholdEvaluator:
    """Checks one touchdown patch, and the swing path leading to it."""

    def __init__(self, emap, radius_cm=FOOT_RADIUS_CM + SAFETY_MARGIN_CM,
                 ring_width_cm=RING_WIDTH_CM):
        self.emap = emap
        self.radius_cm = radius_cm
        self._patch = emap.disk_offsets(0.0, radius_cm)
        self._ring = emap.disk_offsets(radius_cm + emap.cell / 2.0,
                                       radius_cm + ring_width_cm)
        self._foot = emap.disk_offsets(0.0, FOOT_RADIUS_CM)

    def ground(self, xy):
        """Median map height in a foot-sized patch at xy, or None if less
        than half of it has been seen."""
        h = self.emap.sample(np.asarray(xy, dtype=np.float64) + self._foot)
        known = np.isfinite(h)
        if known.mean() < MIN_COVERAGE:
            return None
        return float(np.median(h[known]))

    def touchdown(self, xy, ref_z=0.0):
        """FootholdResult for a foot landing at odometry point xy. Steps and
        edges are judged against ref_z, the ground that leg stands on now, so
        a steady slope is not mistaken for a step; median_cm is relative to
        it too."""
        xy = np.asarray(xy, dtype=np.float64)
        h = self.emap.sample(xy + self._patch)
        known = np.isfinite(h)
        coverage = float(known.mean())
        if coverage < OCCLUSION_PATCH_COVERAGE:
            ring_cov = float(np.isfinite(self.emap.sample(xy + self._ring)).mean())
            if ring_cov >= OCCLUSION_RING_COVERAGE:
                return FootholdResult(Foothold.OCCLUDED, xy, coverage=coverage)
        if coverage < MIN_COVERAGE or known.sum() < MIN_PATCH_CELLS:
            return FootholdResult(Foothold.UNKNOWN, xy, coverage=coverage)

        hk = h[known] - ref_z
        med = float(np.median(hk))
        slope, rough = self._plane_fit(self._patch[known], hk)
        result = FootholdResult(Foothold.SAFE, xy, med, coverage, slope, rough)
        if med > MAX_STEP_UP_CM:
            result.status = Foothold.STEP_UP
        elif med < -MAX_STEP_DOWN_CM:
            result.status = Foothold.DROP
        elif (np.mean(hk > MAX_STEP_UP_CM) > EDGE_FRACTION
              or np.mean(hk < -MAX_STEP_DOWN_CM) > EDGE_FRACTION):
            result.status = Foothold.EDGE
        elif slope > MAX_SLOPE_DEG:
            result.status = Foothold.SLOPE
        elif rough > MAX_ROUGHNESS_CM:
            result.status = Foothold.ROUGH
        return result

    def swing_clear(self, start_xy, end_xy, ref_z=0.0, swing_cm=None):
        """True if nothing mapped along the swing is taller than the toe
        clears above ref_z (the ground the foot lifts from) at a swing apex of
        swing_cm (default SWING_HEIGHT_CM). Unmapped cells are not counted
        against it."""
        start = np.asarray(start_xy, dtype=np.float64)
        end = np.asarray(end_xy, dtype=np.float64)
        n = max(2, int(np.linalg.norm(end - start) / self.emap.cell) + 1)
        line = start + np.linspace(0.0, 1.0, n)[:, None] * (end - start)
        h = self.emap.sample(line[:, None, :] + self._foot[None, :, :])
        apex = SWING_HEIGHT_CM if swing_cm is None else swing_cm
        limit = ref_z + apex - SWING_MARGIN_CM
        return not np.any(h[np.isfinite(h)] > limit)

    @staticmethod
    def _plane_fit(offsets, h):
        a = np.column_stack([offsets, np.ones(len(h))])
        coef, *_ = np.linalg.lstsq(a, h, rcond=None)
        resid = h - a @ coef
        slope = math.degrees(math.atan(math.hypot(coef[0], coef[1])))
        return slope, float(np.std(resid))


# =============================================================================
# Decision
# =============================================================================

class TerrainState:
    OFF = "OFF"             # disabled, no camera, or stale frames
    CLEAR = "CLEAR"         # full stride, every touchdown checked safe
    CAUTION = "CAUTION"     # front touchdowns not mapped yet, walking slowly
    SLOWED = "SLOWED"       # hazard ahead, stride shortened to land short of it
    BLOCKED = "BLOCKED"     # no safe stride: march in place

    CODES = {OFF: 0, CLEAR: 1, CAUTION: 2, SLOWED: 3, BLOCKED: 4}
    # blocked_side on the wire.
    SIDE_CODES = {None: 0, "left": 1, "right": 2, "both": 3}


class TerrainDecision:
    """What the terrain check allows this tick.

    stride_scale  -- cap on the stride multiplier; combine with min().
    legs          -- {leg_id: FootholdResult} at the full stride, for the
                     dashboard and the trial log.
    blocked_side  -- "left", "right", "both" or None: which front foot sees
                     the hazard, for a future steering hint.
    turn_ok       -- False only when BLOCKED and even turning in place (stride
                     0 at the requested yaw) would put a foot somewhere unsafe:
                     the controller must then march in place straight.
    swing_height_cm -- swing apex the gait should use: SWING_HEIGHT_CM unless a
                     front foot's swing path needs more, never above
                     MAX_SWING_HEIGHT_CM. Unlike stride_scale it is not a cap;
                     the controller uses it as given (and clamps it).
    """

    __slots__ = ("stride_scale", "state", "reason", "legs", "blocked_side",
                 "fresh", "t", "turn_ok", "swing_height_cm")

    def __init__(self, stride_scale, state, reason, legs=None, blocked_side=None,
                 fresh=True, t=0.0, turn_ok=True, swing_height_cm=SWING_HEIGHT_CM):
        self.swing_height_cm = float(swing_height_cm)
        self.stride_scale = float(stride_scale)
        self.state = state
        self.reason = reason
        self.legs = legs or {}
        self.blocked_side = blocked_side
        self.fresh = fresh
        self.t = t
        self.turn_ok = bool(turn_ok)

    @property
    def overriding(self):
        return self.state in (TerrainState.CAUTION, TerrainState.SLOWED,
                              TerrainState.BLOCKED)

    def as_row(self):
        """Flat dict for a CSV trial log."""
        row = {"t": round(self.t, 3), "state": self.state,
               "stride_scale": self.stride_scale, "turn_ok": int(self.turn_ok),
               "swing_cm": self.swing_height_cm,
               "reason": self.reason, "blocked_side": self.blocked_side or ""}
        # Every leg always gets columns, so a CSV header taken from an OFF row
        # (no legs) still fits the rows after it.
        for leg in LEG_ORDER:
            r = self.legs.get(leg)
            row[f"leg{leg}_status"] = r.status if r else ""
            row[f"leg{leg}_median_cm"] = round(r.median_cm, 2) if r else ""
        return row

    def __repr__(self):
        return (f"<TerrainDecision {self.state} stride={self.stride_scale:.2f} "
                f"({self.reason})>")


# =============================================================================
# Orchestrator
# =============================================================================

class TerrainGuard:
    """Owns the camera thread, the map and the odometry, and answers
    plan() from the control loop.

    Threading: the worker thread reads a frame, fuses it AND runs the foothold
    checks (a few ms), so plan() on the 100 Hz control loop only picks from
    the latest checks -- it never touches the map. Call plan() from ONE thread
    (it owns the rise-hold timer).
    """

    def __init__(self, camera=None, projector=None, emap=None, logger=None):
        self.camera = camera
        self.projector = projector or DepthProjector()
        self.map = emap or ElevationMap()
        self.evaluator = FootholdEvaluator(self.map)
        self.odometry = Odometry()
        self.log = logger or (lambda msg: print(f"[TERRAIN] {msg}"))

        self._lock = threading.Lock()        # results: _checks, _last_fuse_t
        self._map_lock = threading.Lock()    # map + odometry reset vs. fusing
        self._attitude = (0.0, 0.0)
        self._last_fuse_t = -math.inf
        self._frames = 0
        self._running = False
        self._thread = None

        self._latest_frame = None       # newest DepthFrame, for the live depth view
        self._latest_frame_mono = -math.inf   # time.monotonic() it arrived, for frame_age()
        self._out_scale = 1.0
        self._last_drop_t = -math.inf
        self._swing_out = SWING_HEIGHT_CM   # swing height being asked for
        self._swing_hold_pose = None        # (x, y) where it was last needed
        self._checks = None             # {stride: {leg: FootholdResult}}
        self._checks_yaw = 0.0          # yaw (deg/cycle) _checks were made for
        self._plan_yaw = 0.0            # yaw plan() was last asked about
        # Height of the ground under the robot in the map frame (see
        # REGISTER_MIN_CELLS). 0 until the robot has climbed or descended.
        self.ground_z = 0.0

    # -- lifecycle ------------------------------------------------------------

    @property
    def available(self):
        return self.camera is not None

    def start(self):
        if self.camera is None or self._running:
            return False
        if hasattr(self.camera, "is_open") and not self.camera.is_open:
            self.camera.open()
        if getattr(self.camera, "intrinsics", None) is not None:
            self.projector.set_intrinsics(self.camera.intrinsics)
        self._running = True
        self._thread = threading.Thread(target=self._worker, name="tof-terrain",
                                        daemon=True)
        self._thread.start()
        self.log("worker started")
        return True

    def stop(self):
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None
        if self.camera is not None and hasattr(self.camera, "close"):
            self.camera.close()

    def _worker(self):
        fails = 0
        next_due = -math.inf
        period = 1.0 / MAX_PROCESS_HZ
        while self._running:
            try:
                # Read every frame so the SDK's queue never goes stale, but
                # only process MAX_PROCESS_HZ of them. A schedule rather than
                # "period since the last one", which at 30 fps would round
                # down to every 3rd frame (10 Hz); the clamp stops a burst
                # after a gap in frames.
                frame = self.camera.read()
                if frame is not None:
                    self._latest_frame = frame      # one reference; nothing copied
                    self._latest_frame_mono = time.monotonic()
                if frame is not None and frame.t >= next_due:
                    self.process_frame(frame)
                    next_due = max(next_due, frame.t - period / 2.0) + period
                    fails = 0
            except Exception as e:
                fails += 1
                if fails in (1, 10, 100):
                    self.log(f"frame failed ({fails}x): {e}")
                time.sleep(0.05)

    def frame_age(self):
        """Seconds since the camera last delivered a frame (inf if never). Health
        signal for the 'tof' subsystem; independent of the processing rate."""
        return time.monotonic() - self._latest_frame_mono

    def latest_depth(self):
        """(depth_cm, frame_time) of the newest camera frame, or (None, None).
        For the live depth view (tof_preview.py); never touches the map."""
        f = self._latest_frame
        return (None, None) if f is None else (f.depth_cm, f.t)

    # -- inputs from the controller -------------------------------------------

    def set_motion(self, fwd_cm_per_cycle, yaw_deg_per_cycle=0.0, now=None):
        self.odometry.set_motion(fwd_cm_per_cycle, yaw_deg_per_cycle, now)

    def set_attitude(self, roll_deg, pitch_deg):
        self._attitude = (float(roll_deg), float(pitch_deg))

    def reset(self, now=None):
        """Forget the map (e.g. the robot was picked up and moved). Waits for
        an in-flight frame to finish (a few ms). The last checks are kept until
        the next frame replaces them, so plan() never flips to OFF (stride
        1.0) in between; the next frame sees an empty map and says CAUTION."""
        with self._map_lock:
            self.map.height[:] = 0.0
            self.map.weight[:] = 0.0
            self.map.version += 1
            self.ground_z = 0.0
            self.odometry.reset(now)
            self._swing_out = SWING_HEIGHT_CM
            self._swing_hold_pose = None

    # -- frames -----------------------------------------------------------------

    def process_frame(self, frame):
        """Project and fuse one frame, then re-run the foothold checks. Public
        so tests and replays can feed frames without the thread."""
        roll, pitch = self._attitude
        with self._lock:
            yaw = self._plan_yaw
        pts = self.projector.project(frame.depth_cm, roll, pitch)
        with self._map_lock:
            pose = self.odometry.pose(frame.t)
            self.map.recenter((pose.x, pose.y))
            cells, means = self.map.frame_cells(
                np.column_stack([pose.to_odom(pts[:, :2]), pts[:, 2]]))
            # The frame measured heights from the ground under the robot;
            # shift them onto the map's datum. No overlap (first frames, or
            # just after a reset): keep the last shift.
            offset = self.map.height_offset(cells, means)
            if offset is not None:
                self.ground_z = -offset
            self.map.fuse_cells(cells, means + self.ground_z)
            refs = {leg: self._ground_under(pose, HIP_POSITIONS[leg]) for leg in LEG_ORDER}
            checks = {s: self._check_stride(pose, s, yaw, refs) for s in STRIDE_CANDIDATES}
        with self._lock:
            self._checks = checks
            self._checks_yaw = yaw
            self._last_fuse_t = frame.t
            self._frames += 1

    def _ground_under(self, pose, body_xy):
        """Map height under a body-frame point, falling back to the ground
        under the robot when that spot has not been mapped."""
        g = self.evaluator.ground(pose.to_odom(body_xy))
        return self.ground_z if g is None else g

    # -- planning ---------------------------------------------------------------

    def plan(self, now=None, yaw_deg=0.0):
        """yaw_deg: the yaw per cycle the controller is about to send
        (command_motion(direction, 1.0)[1]). The worker checks the next frame
        for that yaw; until then a turn it has not checked is not allowed
        while BLOCKED."""
        now = time.monotonic() if now is None else now
        yaw_deg = float(yaw_deg)
        if self.camera is None:
            self._swing_out, self._swing_hold_pose = SWING_HEIGHT_CM, None
            return TerrainDecision(1.0, TerrainState.OFF, "no camera", fresh=False, t=now)
        with self._lock:
            self._plan_yaw = yaw_deg
            checks, checks_yaw = self._checks, self._checks_yaw
            last_fuse = self._last_fuse_t
        if checks is None or now - last_fuse > STALE_AFTER_S:
            # No terrain information: back to the plain gait, like stride 1.0.
            self._swing_out, self._swing_hold_pose = SWING_HEIGHT_CM, None
            return TerrainDecision(1.0, TerrainState.OFF, "no recent depth frames",
                                   fresh=False, t=now)

        target, state, reason = self._choose(checks)
        scale = self._rate_limit(target, now)
        if scale < target:
            reason += f" (holding x{scale:.2f} before speeding up)"
        turn_ok = True
        if state == TerrainState.BLOCKED and yaw_deg != 0.0:
            if abs(yaw_deg - checks_yaw) > YAW_MATCH_DEG:
                turn_ok = False
                reason += "; turn not checked yet"
            elif any(r.unsafe for r in checks[0.0].values()):
                turn_ok = False
                reason += f"; turning in place unsafe: {self._first_hazard(checks[0.0])}"
        full = checks[STRIDE_CANDIDATES[0]]
        # The swing that goes with the stride actually being sent (which can
        # be a held, shorter one than the one just chosen).
        swing = self._plan_swing(checks.get(scale) or checks[target], now)
        if swing > SWING_HEIGHT_CM:
            reason += f"; swing {swing:.1f} cm"
        return TerrainDecision(scale, state, reason, legs=full,
                               blocked_side=self._blocked_side(full), t=now,
                               turn_ok=turn_ok, swing_height_cm=swing)

    def _plan_swing(self, legs, now):
        """Swing apex for this tick. Raising is immediate; lowering waits until
        the body has walked SWING_HOLD_CM since the swing was last needed, so
        the rear feet get the same clearance over the same ground. Marching in
        place does not move the body, so a raised swing stays raised there."""
        need = SWING_HEIGHT_CM
        if legs:
            need = max([SWING_HEIGHT_CM] + [r.swing_cm for r in legs.values()])
        need = min(need, MAX_SWING_HEIGHT_CM)
        if need <= SWING_HEIGHT_CM and self._swing_out <= SWING_HEIGHT_CM:
            self._swing_out, self._swing_hold_pose = SWING_HEIGHT_CM, None
            return self._swing_out
        pose = self.odometry.pose(now)
        here = (pose.x, pose.y)
        hold = self._swing_hold_pose
        if need >= self._swing_out or hold is None or \
                math.hypot(here[0] - hold[0], here[1] - hold[1]) >= SWING_HOLD_CM:
            self._swing_out = need
            self._swing_hold_pose = here
        return self._swing_out

    def _check_stride(self, pose, scale, yaw_deg=0.0, refs=None):
        """{leg: FootholdResult} for the next touchdown of every leg at this
        stride and yaw. As in body_twist_xy_path (frac = 1), a foot touches
        down at its hip rotated by +yaw/2, plus fwd/2 forward, in the body
        frame. The body keeps walking and turning, so that point is checked
        across the whole cycle's band and the worst sample is kept. refs:
        {leg: ground height under that leg's current foot}."""
        refs = refs or {}
        out = {}
        fwd = NOMINAL_STRIDE_CM * scale
        if fwd == 0.0 and yaw_deg == 0.0:
            # Marching in place: each foot goes back where it already stood.
            return {leg: FootholdResult(Foothold.SAFE, pose.to_odom(HIP_POSITIONS[leg]))
                    for leg in LEG_ORDER}
        stretch = 1.0 + CHECK_LATENCY_S / cycle_seconds()
        dist = body_cm_per_cycle(fwd)
        turn = math.radians(body_yaw_per_cycle(yaw_deg))
        half = math.radians(yaw_deg) / 2.0
        swing = SWING_STEPS / GAIT_STEPS
        for leg in LEG_ORDER:
            hip = HIP_POSITIONS[leg]
            ref = refs.get(leg, self.ground_z)
            touch_b = _rotate(hip, half) + np.array([0.0, fwd / 2.0])
            lift_b = _rotate(hip, -half) - np.array([0.0, fwd / 2.0])
            worst = None
            need = SWING_HEIGHT_CM      # swing this leg's path needs, any sample
            for k in (0.0, 0.5, 1.0):
                s = k * stretch                     # cycles from now
                touch = pose.advanced(dist * s, turn * s).to_odom(touch_b)
                r = self.evaluator.touchdown(touch, ref)
                if r.status == Foothold.SAFE and leg in FRONT_LEGS:
                    # The foot left the ground one swing earlier.
                    lift = pose.advanced(dist * (s - swing), turn * (s - swing)).to_odom(lift_b)
                    # Lowest swing on the ladder that clears the path; only when
                    # even the highest cannot is the touchdown SWING_BLOCKED.
                    apex = self._swing_needed(lift, touch, ref)
                    if apex is None:
                        r.status = Foothold.SWING_BLOCKED
                    else:
                        r.swing_cm = apex
                        need = max(need, apex)
                if worst is None or Foothold.SEVERITY[r.status] > Foothold.SEVERITY[worst.status]:
                    worst = r
            worst.swing_cm = max(worst.swing_cm, need)
            out[leg] = worst
        return out

    def _swing_needed(self, lift_xy, touch_xy, ref_z):
        """Lowest SWING_LADDER height that clears the swing path, or None."""
        for height in SWING_LADDER:
            if self.evaluator.swing_clear(lift_xy, touch_xy, ref_z, height):
                return height
        return None

    @staticmethod
    def _choose(checks):
        """Largest candidate stride with no unsafe touchdown. Unmapped front
        touchdowns are allowed only at UNKNOWN_STRIDE_SCALE or below."""
        for s in STRIDE_CANDIDATES:
            if s == 0.0:
                break
            legs = checks[s]
            unsafe = [l for l, r in legs.items() if r.unsafe]
            if unsafe:
                continue
            unknown_front = [l for l, r in legs.items()
                             if r.status == Foothold.UNKNOWN
                             and (l in FRONT_LEGS or not REAR_UNKNOWN_OK)]
            if unknown_front:
                if s > UNKNOWN_STRIDE_SCALE:
                    continue
                return s, TerrainState.CAUTION, "front touchdown not mapped yet"
            if s == STRIDE_CANDIDATES[0]:
                return s, TerrainState.CLEAR, "all touchdowns safe"
            hazard = TerrainGuard._first_hazard(checks[STRIDE_CANDIDATES[0]])
            return s, TerrainState.SLOWED, f"shortened stride: {hazard}"
        hazard = TerrainGuard._first_hazard(checks[STRIDE_CANDIDATES[-2]])
        return 0.0, TerrainState.BLOCKED, f"no safe stride: {hazard}"

    @staticmethod
    def _first_hazard(legs):
        bad = [(Foothold.SEVERITY[r.status], l, r) for l, r in legs.items() if r.unsafe]
        if not bad:
            return "front touchdown not mapped"
        _, leg, r = max(bad)
        return f"{LEG_NAMES[leg]} {r.status}"

    @staticmethod
    def _blocked_side(legs):
        left = any(legs[l].unsafe for l in FRONT_LEGS if l in LEFT_LEGS)
        right = any(legs[l].unsafe for l in FRONT_LEGS if l not in LEFT_LEGS)
        if left and right:
            return "both"
        return "left" if left else ("right" if right else None)

    def _rate_limit(self, target, now):
        if target < self._out_scale:
            self._out_scale = target
            self._last_drop_t = now
        elif target > self._out_scale and now - self._last_drop_t >= RISE_HOLD_S:
            self._out_scale = target
        return self._out_scale

    # -- diagnostics --------------------------------------------------------------

    def stats(self):
        return {"frames": self._frames, "map_cells_seen": int((self.map.weight > 0).sum()),
                "pose": self.odometry.pose(), "ground_z": self.ground_z}


def _rotate(xy, ang_rad):
    """Body-frame point rotated CCW about the body center."""
    c, s = math.cos(ang_rad), math.sin(ang_rad)
    return np.array([c * xy[0] - s * xy[1], s * xy[0] + c * xy[1]])


class TerrainLog:
    """One CSV per walk, for the experiment: every terrain decision change,
    plus one row every `every_s` while nothing changes. Columns are the
    decision (as_row) plus whatever the caller passes in `extra` (pose,
    attitude, condition label...)."""

    def __init__(self, directory, every_s=0.5, label=""):
        os.makedirs(directory, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S")
        name = f"terrain_{stamp}{'_' + label if label else ''}.csv"
        self.path = os.path.join(directory, name)
        self.every_s = every_s
        self._f = open(self.path, "w", newline="")
        self._w = None
        self._last = None
        self._last_t = -math.inf

    def write(self, decision, extra=None, applied=True):
        """applied: 1 if the decision was acted on, 0 in shadow mode (terrain
        check switched off -- a "blind" run still logs what it would have
        done)."""
        key = (decision.state, decision.stride_scale, decision.turn_ok,
               decision.reason, bool(applied))
        if key == self._last and decision.t - self._last_t < self.every_s:
            return
        row = dict(decision.as_row(), applied=int(bool(applied)), **(extra or {}))
        if self._w is None:
            self._w = csv.DictWriter(self._f, fieldnames=list(row.keys()),
                                     extrasaction="ignore")
            self._w.writeheader()
        self._w.writerow(row)
        self._f.flush()
        self._last, self._last_t = key, decision.t

    def close(self):
        if not self._f.closed:
            self._f.close()


# =============================================================================
# Synthetic terrain + camera (tests, --selftest, --coverage)
# =============================================================================

class HeightField:
    """Ground heights in the odometry frame, painted from boxes onto a fine
    grid. Positive boxes are blocks, negative ones holes and trenches."""

    def __init__(self, size_cm=600.0, res_cm=0.5):
        self.res = res_cm
        self.n = int(size_cm / res_cm)
        self.origin = -size_cm / 2.0
        self.z = np.zeros((self.n, self.n), dtype=np.float32)

    def add_box(self, x0, x1, y0, y1, height_cm):
        c0, c1 = self._idx(x0), self._idx(x1)
        r0, r1 = self._idx(y0), self._idx(y1)
        self.z[r0:r1, c0:c1] = height_cm
        return self

    def add_rubble(self, x0, x1, y0, y1, amplitude_cm, seed=0):
        rng = np.random.default_rng(seed)
        r0, r1, c0, c1 = self._idx(y0), self._idx(y1), self._idx(x0), self._idx(x1)
        cell = max(1, int(4.0 / self.res))          # 4 cm stones
        coarse = rng.uniform(-amplitude_cm, amplitude_cm,
                             ((r1 - r0) // cell + 1, (c1 - c0) // cell + 1))
        block = np.kron(coarse, np.ones((cell, cell)))[: r1 - r0, : c1 - c0]
        self.z[r0:r1, c0:c1] = block
        return self

    def add_ramp(self, y0, grade_deg, y1=None):
        """Ground rising at grade_deg from y0 (to y1, then level)."""
        r0 = self._idx(y0)
        r1 = self.n if y1 is None else self._idx(y1)
        ys = self.origin + np.arange(self.n) * self.res
        rise = (np.minimum(ys, ys[r1 - 1]) - y0) * math.tan(math.radians(grade_deg))
        self.z[r0:, :] = rise[r0:, None]
        return self

    def _idx(self, v):
        return int(np.clip(round((v - self.origin) / self.res), 0, self.n))

    def __call__(self, x, y):
        c = np.clip(((x - self.origin) / self.res).astype(np.int64), 0, self.n - 1)
        r = np.clip(((y - self.origin) / self.res).astype(np.int64), 0, self.n - 1)
        return self.z[r, c]


class SyntheticToFCamera:
    """Ray-casts a HeightField from wherever `pose_fn()` says the body is.
    Same read() interface as ToFCamera. The body rides at the mean terrain
    height under its four hips, so on a ramp it climbs with the ground."""

    def __init__(self, terrain, pose_fn, mount=None, attitude_fn=None,
                 scale=0.5, noise_cm=0.7, seed=0, clock=time.monotonic):
        self.terrain = terrain
        self.pose_fn = pose_fn
        self.attitude_fn = attitude_fn or (lambda: (0.0, 0.0))
        self.mount = mount or MountPose()
        self.full_intrinsics = CameraIntrinsics.from_fov()
        # Render at a lower resolution for speed but report full-size
        # intrinsics: the output is upsampled back to 240x180.
        self._render = self.full_intrinsics.scaled(scale)
        self._up = int(round(1 / scale))
        rays, _ = self._render.ray_grid(1)
        self._rays = rays.reshape(-1, 3).astype(np.float64)
        self.noise_cm = noise_cm
        self.rng = np.random.default_rng(seed)
        self.clock = clock
        self.intrinsics = self.full_intrinsics
        self.is_open = True

    def open(self):
        return self

    def close(self):
        pass

    def read(self):
        pose = self.pose_fn()
        roll, pitch = self.attitude_fn()
        # Camera in the level body frame, then the odometry frame.
        pivot = np.array([0.0, 0.0, STAND_HEIGHT_CM])
        att = attitude_rotation(roll, pitch)
        rot = att @ self.mount.rotation()
        origin_b = att @ (self.mount.position - pivot) + pivot
        dirs_b = self._rays @ rot.T
        c, s = math.cos(pose.yaw), math.sin(pose.yaw)
        r2 = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
        origin = r2 @ origin_b + np.array([pose.x, pose.y, self.ground_under(pose)])
        dirs = dirs_b @ r2.T

        depth = np.full(len(dirs), np.nan)
        prev_t = np.zeros(len(dirs))
        alive = np.ones(len(dirs), dtype=bool)
        for t in np.arange(2.0, MAX_RANGE_CM + 2.0, 1.0):
            idx = np.nonzero(alive)[0]
            if idx.size == 0:
                break
            p = origin + t * dirs[idx]
            hit = p[:, 2] <= self.terrain(p[:, 0], p[:, 1])
            if np.any(hit):
                hi = idx[hit]
                lo_t, hi_t = prev_t[hi], np.full(hi.size, t)
                for _ in range(6):                      # bisect to ~1.5 mm
                    mid = 0.5 * (lo_t + hi_t)
                    q = origin + mid[:, None] * dirs[hi]
                    below = q[:, 2] <= self.terrain(q[:, 0], q[:, 1])
                    hi_t = np.where(below, mid, hi_t)
                    lo_t = np.where(below, lo_t, mid)
                depth[hi] = hi_t
                alive[hi] = False
            prev_t[idx] = t
        depth += self.rng.normal(0.0, self.noise_cm, depth.shape)
        img = depth.reshape(self._render.height, self._render.width)
        img = np.kron(img, np.ones((self._up, self._up)))
        return DepthFrame(img.astype(np.float32), self.clock())

    def ground_under(self, pose):
        hips = pose.to_odom(np.array([HIP_POSITIONS[l] for l in LEG_ORDER]))
        return float(np.mean(self.terrain(hips[:, 0], hips[:, 1])))


class SimClock:
    def __init__(self, t=0.0):
        self.t = t

    def __call__(self):
        return self.t


class WalkSim:
    """Closed-loop simulation: a guard, a synthetic camera and the real crawl
    timing (lift_starts, one 90 ms tick at a time). Records where every foot
    actually touches down, so a test can check that no foot landed in a
    hazard -- the thing the experiment measures.

    The camera is rendered every `frame_every` ticks (3 -> ~3.7 fps, well
    below what the Pi does, so the sim is the pessimistic case).
    """

    def __init__(self, terrain, frame_every=3, attitude=(0.0, 0.0),
                 odom_error=0.0, noise_cm=0.7, seed=0, mount=None):
        from inverse_kinematics.ik_and_gait import lift_starts
        self.clock = SimClock(0.0)
        self.guard = TerrainGuard(logger=lambda m: None)
        self.guard.set_attitude(*attitude)
        # Truth moves (1 + odom_error) times as far as the odometry believes.
        self.true = Odometry()
        self.odom_error = odom_error
        self.camera = SyntheticToFCamera(
            terrain, lambda: self.true.pose(self.clock.t), mount=mount,
            attitude_fn=lambda: attitude, noise_cm=noise_cm, seed=seed,
            clock=self.clock)
        if mount is not None:
            self.guard.projector.mount = mount
        self.guard.camera = self.camera
        self.guard.projector.set_intrinsics(self.camera.intrinsics)
        self.frame_every = frame_every
        self.touch_tick = {leg: (start + SWING_STEPS - 1) % GAIT_STEPS
                           for leg, start in lift_starts(GAIT_STEPS, SWING_STEPS).items()}
        self.tick = 0
        self.stride = None
        self.touchdowns = []            # (t, leg, x, y) in the true ground frame
        self.decisions = []

    def run(self, seconds):
        for _ in range(int(round(seconds / STEP_TICK_S))):
            self.step()
        return self

    def step(self):
        t = self.clock.t
        if self.tick % self.frame_every == 0:
            self.guard.process_frame(self.camera.read())
        d = self.guard.plan(t)
        self.decisions.append(d)
        if self.stride is None or abs(d.stride_scale - self.stride) > 1e-9:
            fwd = NOMINAL_STRIDE_CM * d.stride_scale
            self.guard.set_motion(fwd, 0.0, t)
            self.true.set_motion(fwd * (1.0 + self.odom_error), 0.0, t)
            self.stride = d.stride_scale
        phase = self.tick % GAIT_STEPS
        pose = self.true.pose(t)
        for leg, tt in self.touch_tick.items():
            if phase == tt:
                hx, hy = HIP_POSITIONS[leg]
                y = hy + NOMINAL_STRIDE_CM * self.stride / 2.0
                x, y = pose.to_odom((hx, y))
                self.touchdowns.append((t, leg, float(x), float(y)))
        self.tick += 1
        self.clock.t += STEP_TICK_S

    def front_touchdowns(self):
        return [(t, leg, x, y) for t, leg, x, y in self.touchdowns if leg in FRONT_LEGS]

    def state_changes(self):
        out = []
        for d in self.decisions:
            if not out or out[-1].state != d.state or out[-1].stride_scale != d.stride_scale:
                out.append(d)
        return out


# =============================================================================
# Mount calibration
# =============================================================================

def _fit_floor(pts):
    """Plane z = a*x + b*y + c through floor points, refit once without
    outliers (a chair leg, a wall at the edge of view). (a, b, c, rms, inliers)."""
    a_mat = np.column_stack([pts[:, 0], pts[:, 1], np.ones(len(pts))])
    coef, *_ = np.linalg.lstsq(a_mat, pts[:, 2], rcond=None)
    resid = pts[:, 2] - a_mat @ coef
    keep = np.abs(resid) < max(2.0, 2.5 * float(np.std(resid)))
    if keep.sum() >= 3:
        coef, *_ = np.linalg.lstsq(a_mat[keep], pts[keep, 2], rcond=None)
        resid = pts[keep, 2] - a_mat[keep] @ coef
    return coef[0], coef[1], coef[2], float(np.sqrt(np.mean(resid ** 2))), keep


def fit_mount(depth_frames, intrinsics, mount=None, roll_deg=0.0, pitch_deg=0.0,
              search_deg=10.0, step_deg=0.1, min_points=200):
    """Mount pitch and height that make a flat floor read flat at 0.

    Pure function: depth frames (cm, NaN = invalid) taken with the robot
    standing on a flat floor, and the attitude the IMU reports meanwhile
    (pi5_main levels every frame with it, so it is part of what is being
    calibrated). Frames are combined with a per-pixel median, then the pitch
    is searched within +/- search_deg of mount.pitch_down_deg for the one that
    leaves no front-to-back slope.

    Returns {pitch_down_deg, z_cm, roll_deg, rms_cm, points}: roll_deg is the
    side-to-side slope left over (positive = floor reads higher on the right,
    as if the camera were rolled right side down); MountPose has no roll, so
    it is only reported. Raises ValueError if too little floor is visible.
    """
    import warnings
    mount = mount or MountPose()
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", RuntimeWarning)     # all-NaN pixels
        depth = np.nanmedian(np.stack([np.asarray(f, dtype=np.float64)
                                       for f in depth_frames]), axis=0)
    probe = MountPose(*mount.position, mount.pitch_down_deg)
    proj = DepthProjector(intrinsics, probe)
    best = None
    for p in mount.pitch_down_deg + np.arange(-search_deg, search_deg + step_deg / 2, step_deg):
        probe.pitch_down_deg = float(p)
        pts = proj.project(depth, roll_deg, pitch_deg)
        if len(pts) < min_points:
            continue
        a, b, c, rms, keep = _fit_floor(pts)
        if best is None or abs(b) < best[0]:
            best = (abs(b), float(p), a, pts[keep], rms)
    if best is None:
        raise ValueError("not enough floor in view to calibrate")
    _, pitch, a, floor, rms = best
    # Raising the camera by dz raises every point by dz, so the floor sits at
    # 0 once the camera is lowered by the height it reads at.
    z = float(mount.position[2] - np.median(floor[:, 2]))
    return {"pitch_down_deg": pitch, "z_cm": z,
            "roll_deg": math.degrees(math.atan(a)), "rms_cm": rms,
            "points": int(len(floor))}


# =============================================================================
# CLI
# =============================================================================

def _calibrate(frames=30, roll_deg=0.0, pitch_deg=0.0):
    """Robot standing level on a flat, clear floor: suggest the mount pitch
    and height. Pass the IMU roll/pitch shown on the dashboard meanwhile."""
    cam = ToFCamera().open()
    depths = []
    try:
        deadline = time.monotonic() + 10.0 + frames / 10.0
        while len(depths) < frames and time.monotonic() < deadline:
            f = cam.read()
            if f is not None:
                depths.append(f.depth_cm)
        intr = cam.intrinsics
    finally:
        cam.close()
    if len(depths) < max(5, frames // 3):
        print(f"Only {len(depths)} frames read -- check the camera.")
        return 1
    mount = MountPose()
    try:
        r = fit_mount(depths, intr, mount, roll_deg, pitch_deg)
    except ValueError as e:
        print(f"Calibration failed: {e}")
        return 1
    print(f"{len(depths)} frames, {r['points']} floor points, IMU roll {roll_deg:+.1f} "
          f"pitch {pitch_deg:+.1f} deg")
    print(f"  MOUNT_PITCH_DOWN_DEG = {r['pitch_down_deg']:.1f}   "
          f"(configured {mount.pitch_down_deg:.1f})")
    print(f"  MOUNT_Z_CM           = {r['z_cm']:.1f}   (configured {mount.position[2]:.1f})")
    print(f"  side-to-side slope {r['roll_deg']:+.2f} deg (camera roll; + = floor higher "
          f"on the right). Over ~1 deg: shim the mount or check the IMU roll zero.")
    print(f"  floor RMS {r['rms_cm']:.2f} cm after the fit. Over ~1 cm: floor not flat, "
          f"or something in view.")
    return 0


def _coverage(mount=None):
    """Which ground the camera sees at a standstill on flat ground."""
    mount = mount or MountPose()
    clock = SimClock(0.0)
    cam = SyntheticToFCamera(HeightField(), lambda: BodyPose(), mount=mount,
                             noise_cm=0.0, clock=clock)
    pts = DepthProjector(cam.intrinsics, mount).project(cam.read().depth_cm)
    print(f"Mount: x={mount.position[0]:.1f} y={mount.position[1]:.1f} "
          f"z={mount.position[2]:.1f} cm, pitched {mount.pitch_down_deg:.0f} deg down")
    for name, x in (("center line", 0.0), ("left feet", HIP_POSITIONS[0][0]),
                    ("right feet", HIP_POSITIONS[1][0])):
        band = pts[np.abs(pts[:, 0] - x) < FOOT_RADIUS_CM]
        if len(band):
            print(f"  {name:12s} x={x:+6.1f}: ground visible y = "
                  f"{band[:, 1].min():5.1f} .. {band[:, 1].max():5.1f} cm")
        else:
            print(f"  {name:12s} x={x:+6.1f}: NOT visible")
    hy = HIP_POSITIONS[0][1]
    lo = hy + NOMINAL_STRIDE_CM / 2
    hi = lo + body_cm_per_cycle(NOMINAL_STRIDE_CM)
    print(f"  front touchdowns at full stride fall at y = {lo:.1f} .. {hi:.1f} cm;")
    print("  ground nearer than the visible band is filled in by the map as the robot walks.")


def _selftest():
    """Walk a simulated robot at a 25 cm wide, 15 cm deep trench with 5%
    odometry error, and check no front foot ever touches down in it."""
    y0, y1 = 120.0, 145.0
    terrain = HeightField().add_box(-100, 100, y0, y1, -15.0)
    sim = WalkSim(terrain, odom_error=0.05).run(60.0)
    for d in sim.state_changes():
        print(f"  t={d.t:5.1f}s  {d.state:8s} stride x{d.stride_scale:.2f}  {d.reason}")
    front = sim.front_touchdowns()
    in_trench = [f for f in front if y0 - FOOT_RADIUS_CM < f[3] < y1 + FOOT_RADIUS_CM]
    nearest = max(f[3] for f in front)
    print(f"  {len(front)} front touchdowns, furthest at y={nearest:.1f} cm "
          f"(trench edge {y0:.0f} cm), {len(in_trench)} in the trench")
    ok = sim.decisions[-1].state == TerrainState.BLOCKED and not in_trench
    print("\n" + ("TOF TERRAIN OK" if ok else "SELF-TEST FAILED"))
    return 0 if ok else 1


def _live():
    """Robot standing still: print each leg's full-stride foothold status."""
    guard = TerrainGuard(ToFCamera())
    guard.start()
    try:
        while True:
            time.sleep(1.0)
            d = guard.plan()
            st = guard.stats()
            legs = "  ".join(f"{LEG_NAMES[l][:2]}:{r.status}" for l, r in d.legs.items())
            print(f"{d.state:8s} x{d.stride_scale:.2f}  frames={st['frames']}  "
                  f"cells={st['map_cells_seen']}  {legs}")
    except KeyboardInterrupt:
        pass
    finally:
        guard.stop()


if __name__ == "__main__":
    import sys
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[1])
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--coverage", action="store_true")
    ap.add_argument("--live", action="store_true")
    ap.add_argument("--calibrate", action="store_true",
                    help="robot standing level on a flat floor: fit mount pitch/height")
    ap.add_argument("--imu-roll", type=float, default=0.0,
                    help="IMU roll (deg) while calibrating, from the dashboard")
    ap.add_argument("--imu-pitch", type=float, default=0.0,
                    help="IMU pitch (deg) while calibrating, from the dashboard")
    args = ap.parse_args()
    if args.calibrate:
        sys.exit(_calibrate(30, args.imu_roll, args.imu_pitch))
    elif args.coverage:
        _coverage()
    elif args.live:
        _live()
    else:
        sys.exit(_selftest())
