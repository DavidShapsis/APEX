"""
Tests for tof_terrain.py. No hardware: depth frames come from the synthetic
ray-cast camera.

    cd Code/Pi5 && python -m unittest test_tof_terrain -v
"""

import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import tof_terrain as T                                         # noqa: E402
from inverse_kinematics.ik_and_gait import (                    # noqa: E402
    HIP_POSITIONS, LEG_FL, LEG_FR,
)


def fill_map(emap, height_fn, x0=-60, x1=60, y0=-60, y1=160, frames=3):
    """Write heights straight into a map, as if seen `frames` times."""
    xs = np.arange(x0, x1, emap.cell / 2)
    ys = np.arange(y0, y1, emap.cell / 2)
    xx, yy = np.meshgrid(xs, ys)
    pts = np.column_stack([xx.ravel(), yy.ravel(), height_fn(xx, yy).ravel()])
    for _ in range(frames):
        emap.fuse(pts)


class TestGeometry(unittest.TestCase):

    def test_intrinsics_from_fov(self):
        k = T.CameraIntrinsics.from_fov(240, 180, 70.0)
        self.assertAlmostEqual(k.fx, 150.0 / math.tan(math.radians(35)), places=3)
        self.assertEqual((k.cx, k.cy), (120.0, 90.0))

    def test_center_pixel_lands_where_trig_says(self):
        # Independent of the synthetic camera: 45 deg down from 40 cm up, the
        # optical axis meets the ground 40 cm ahead at a Z-depth of 40*sqrt(2).
        mount = T.MountPose(0.0, 47.5, 40.0, 45.0)
        proj = T.DepthProjector(T.CameraIntrinsics.from_fov(), mount, pixel_step=2)
        depth = np.full((180, 240), np.nan, dtype=np.float32)
        depth[90, 120] = 40.0 * math.sqrt(2.0)
        pts = proj.project(depth)
        self.assertEqual(len(pts), 1)
        np.testing.assert_allclose(pts[0], [0.0, 87.5, 0.0], atol=1e-6)

    def test_image_axes_map_to_body_axes(self):
        # Straight down: the top of the image is forward, the right is right.
        mount = T.MountPose(0.0, 47.5, 40.0, 90.0)
        proj = T.DepthProjector(T.CameraIntrinsics.from_fov(), mount, pixel_step=2)
        depth = np.full((180, 240), np.nan, dtype=np.float32)
        depth[20, 120] = 40.0       # top center
        depth[90, 230] = 40.0       # middle right
        pts = proj.project(depth)
        top = pts[np.argmax(pts[:, 1])]
        right = pts[np.argmax(pts[:, 0])]
        self.assertGreater(top[1], 47.5 + 5)
        self.assertGreater(right[0], 5)
        np.testing.assert_allclose(pts[:, 2], 0.0, atol=1e-6)

    def test_attitude_convention(self):
        # Nose up raises points ahead; right side down lowers points to the right.
        ahead = np.array([0.0, 50.0, 0.0])
        right = np.array([50.0, 0.0, 0.0])
        self.assertGreater((T.attitude_rotation(0, 10) @ ahead)[2], 0)
        self.assertLess((T.attitude_rotation(10, 0) @ right)[2], 0)

    def test_body_pose_to_odom(self):
        p = T.BodyPose(10.0, 20.0, math.radians(90))     # turned left 90 deg
        # Body forward now points along odom -X.
        np.testing.assert_allclose(p.to_odom((0.0, 10.0)), [0.0, 20.0], atol=1e-9)
        np.testing.assert_allclose(p.to_odom((10.0, 0.0)), [10.0, 30.0], atol=1e-9)


class TestOdometry(unittest.TestCase):

    def test_one_cycle_straight(self):
        o = T.Odometry()
        o.set_motion(10.0, 0.0, now=0.0)
        p = o.pose(T.cycle_seconds())
        self.assertAlmostEqual(p.y, 10.0 * 26 / 21, places=6)     # 12.38 cm
        self.assertAlmostEqual(p.x, 0.0, places=9)

    def test_spin_in_place(self):
        # Feet turn through the commanded yaw over the stance part only, so
        # the body turns 26/21 of it per cycle -- same factor as forward.
        o = T.Odometry()
        o.set_motion(0.0, 10.0, now=0.0)
        p = o.pose(T.cycle_seconds())
        self.assertAlmostEqual(math.degrees(p.yaw), 10.0 * 26 / 21, places=6)
        self.assertAlmostEqual(math.hypot(p.x, p.y), 0.0, places=9)

    def test_pose_advanced_matches_odometry(self):
        o = T.Odometry()
        o.set_motion(10.0, 8.0, now=0.0)
        expected = o.pose(T.cycle_seconds())
        p = T.BodyPose().advanced(T.body_cm_per_cycle(10.0),
                                  math.radians(T.body_yaw_per_cycle(8.0)))
        self.assertAlmostEqual(p.yaw, expected.yaw, places=9)
        # One chord vs. the odometry's many small steps: same arc.
        self.assertAlmostEqual(p.x, expected.x, delta=0.01)
        self.assertAlmostEqual(p.y, expected.y, delta=0.01)

    def test_adopts_callers_clock(self):
        o = T.Odometry()
        o.set_motion(10.0, 0.0, now=1000.0)      # any clock, first call
        self.assertAlmostEqual(o.pose(1000.0).y, 0.0)
        self.assertGreater(o.pose(1001.0).y, 0.0)


class TestElevationMap(unittest.TestCase):

    def test_fuse_and_sample(self):
        m = T.ElevationMap()
        m.fuse(np.array([[1.0, 1.0, 5.0], [1.2, 1.4, 7.0]]))   # same cell
        self.assertAlmostEqual(m.sample(np.array([1.5, 1.5])), 6.0, places=5)
        self.assertTrue(np.isnan(m.sample(np.array([50.0, 50.0]))))

    def test_running_mean_is_capped(self):
        m = T.ElevationMap(max_weight=4)
        for _ in range(20):
            m.fuse(np.array([[0.5, 0.5, 0.0]]))
        m.fuse(np.array([[0.5, 0.5, 10.0]]))
        self.assertAlmostEqual(float(m.sample(np.array([0.5, 0.5]))), 2.0, places=4)

    def test_height_offset(self):
        m = T.ElevationMap()
        fill_map(m, lambda x, y: 0 * x, frames=3)
        # The robot has climbed 4 cm: the same flat floor now reads 4 cm low.
        frame = np.array([[x, y, -4.0] for x in range(-20, 20, 2) for y in range(40, 80, 2)],
                         dtype=float)
        off = m.height_offset(*m.frame_cells(frame))
        self.assertAlmostEqual(off, -4.0, places=5)

    def test_height_offset_needs_overlap(self):
        m = T.ElevationMap()
        fill_map(m, lambda x, y: 0 * x, frames=2)    # seen, but not 3 times
        frame = np.array([[x, y, -4.0] for x in range(-20, 20, 2) for y in range(40, 80, 2)],
                         dtype=float)
        self.assertIsNone(m.height_offset(*m.frame_cells(frame)))
        fill_map(m, lambda x, y: 0 * x, frames=1)
        few = frame[:T.REGISTER_MIN_CELLS - 1]          # one cell each
        self.assertIsNone(m.height_offset(*m.frame_cells(few)))
        self.assertIsNotNone(m.height_offset(*m.frame_cells(frame)))

    def test_recenter_keeps_data(self):
        m = T.ElevationMap()
        m.fuse(np.array([[150.0, 150.0, 3.0]]))
        self.assertTrue(m.recenter((140.0, 140.0)))
        self.assertAlmostEqual(float(m.sample(np.array([150.0, 150.0]))), 3.0, places=5)
        self.assertTrue(np.isnan(m.sample(np.array([-150.0, -150.0]))))


class TestFoothold(unittest.TestCase):

    def evaluate(self, height_fn, at=(0.0, 50.0), region=None):
        m = T.ElevationMap()
        if region is None:
            fill_map(m, height_fn)
        else:
            fill_map(m, height_fn, *region)
        return T.FootholdEvaluator(m).touchdown(np.array(at)).status

    def test_flat_is_safe(self):
        self.assertEqual(self.evaluate(lambda x, y: 0 * x), T.Foothold.SAFE)

    def test_step_up(self):
        self.assertEqual(self.evaluate(lambda x, y: 0 * x + 6.0), T.Foothold.STEP_UP)

    def test_drop(self):
        self.assertEqual(self.evaluate(lambda x, y: 0 * x - 6.0), T.Foothold.DROP)

    def test_edge(self):
        # Block edge runs through the patch.
        self.assertEqual(self.evaluate(lambda x, y: np.where(x > 0, 6.0, 0.0)),
                         T.Foothold.EDGE)

    def test_slope(self):
        grade = math.tan(math.radians(30))
        self.assertEqual(self.evaluate(lambda x, y: (y - 50) * grade, at=(0, 50)),
                         T.Foothold.SLOPE)

    def test_rough(self):
        # 4 cm stones, +/-4.5 cm (std 2.6 cm): level on average, but bumpy.
        stones = np.random.default_rng(1).uniform(-1.0, 1.0, (200, 200))
        def rubble(x, y, amp):
            return amp * stones[(np.floor(y / 4).astype(int) + 100) % 200,
                                (np.floor(x / 4).astype(int) + 100) % 200]
        m = T.ElevationMap()
        fill_map(m, lambda x, y: rubble(x, y, 4.5))
        r = T.FootholdEvaluator(m).touchdown(np.array([0.0, 50.0]))
        self.assertEqual(r.status, T.Foothold.ROUGH)
        self.assertGreater(r.rough_cm, T.MAX_ROUGHNESS_CM)
        # The same stones at a third of the height are fine.
        m = T.ElevationMap()
        fill_map(m, lambda x, y: rubble(x, y, 1.5))
        self.assertEqual(T.FootholdEvaluator(m).touchdown(np.array([0.0, 50.0])).status,
                         T.Foothold.SAFE)

    def test_unknown(self):
        self.assertEqual(self.evaluate(lambda x, y: 0 * x, at=(0, 300)),
                         T.Foothold.UNKNOWN)

    def test_occluded_hole(self):
        # Everything around the touchdown seen, the touchdown itself not.
        m = T.ElevationMap()
        fill_map(m, lambda x, y: 0 * x)
        cx, cy = m._ij(np.array([0.0, 50.0]))
        m.weight[cy - 2:cy + 3, cx - 2:cx + 3] = 0
        self.assertEqual(T.FootholdEvaluator(m).touchdown(np.array([0.0, 50.0])).status,
                         T.Foothold.OCCLUDED)

    def test_swing_path(self):
        m = T.ElevationMap()
        fill_map(m, lambda x, y: np.where(np.abs(y - 45) < 2, 5.0, 0.0))
        ev = T.FootholdEvaluator(m)
        self.assertFalse(ev.swing_clear(np.array([0.0, 40.0]), np.array([0.0, 50.0])))
        self.assertTrue(ev.swing_clear(np.array([0.0, 50.0]), np.array([0.0, 60.0])))
        # Lifting from ground 3 cm higher, the toe clears the same ridge.
        self.assertTrue(ev.swing_clear(np.array([0.0, 40.0]), np.array([0.0, 50.0]), ref_z=3.0))

    def test_judged_against_current_ground(self):
        # Ground 6 cm up: a step from 0, level from a foot already up there.
        m = T.ElevationMap()
        fill_map(m, lambda x, y: 0 * x + 6.0)
        ev = T.FootholdEvaluator(m)
        self.assertEqual(ev.touchdown(np.array([0.0, 50.0])).status, T.Foothold.STEP_UP)
        r = ev.touchdown(np.array([0.0, 50.0]), ref_z=6.0)
        self.assertEqual(r.status, T.Foothold.SAFE)
        self.assertAlmostEqual(r.median_cm, 0.0, places=4)
        self.assertAlmostEqual(ev.ground(np.array([0.0, 50.0])), 6.0, places=4)
        self.assertIsNone(ev.ground(np.array([0.0, 300.0])))

    def test_slope_read_from_current_foot_is_safe(self):
        # 5 deg ramp under the robot: front touchdowns are ~1-2 cm above the
        # front feet, not ~4 cm above an absolute zero.
        grade = math.tan(math.radians(5))
        m = T.ElevationMap()
        fill_map(m, lambda x, y: y * grade)
        g = T.TerrainGuard(emap=m, logger=lambda msg: None)
        pose = T.BodyPose()
        refs = {l: g._ground_under(pose, HIP_POSITIONS[l]) for l in T.LEG_ORDER}
        checks = g._check_stride(pose, 1.0, 0.0, refs)
        self.assertTrue(all(r.status == T.Foothold.SAFE for r in checks.values()), checks)
        # The old absolute judgement would have called the front feet steps.
        old = g._check_stride(pose, 1.0, 0.0, {l: 0.0 for l in T.LEG_ORDER})
        self.assertEqual(old[LEG_FL].status, T.Foothold.STEP_UP)


class TestGuard(unittest.TestCase):

    def test_off_without_camera(self):
        d = T.TerrainGuard(logger=lambda m: None).plan(0.0)
        self.assertEqual((d.state, d.stride_scale, d.fresh), (T.TerrainState.OFF, 1.0, False))

    def test_off_when_frames_stop(self):
        sim = T.WalkSim(T.HeightField()).run(5.0)
        self.assertNotEqual(sim.decisions[-1].state, T.TerrainState.OFF)
        d = sim.guard.plan(sim.clock.t + 1.0)
        self.assertEqual(d.state, T.TerrainState.OFF)

    def test_rise_is_held_drop_is_not(self):
        g = T.TerrainGuard(logger=lambda m: None)
        self.assertEqual(g._rate_limit(0.25, 0.0), 0.25)
        self.assertEqual(g._rate_limit(1.0, 0.5), 0.25)
        self.assertEqual(g._rate_limit(1.0, 0.0 + T.RISE_HOLD_S), 1.0)
        self.assertEqual(g._rate_limit(0.5, 2.0), 0.5)

    def test_attitude_is_compensated(self):
        # Tilted robot on flat ground: told the tilt, the map reads flat.
        att = (5.0, -4.0)
        sim = T.WalkSim(T.HeightField(), attitude=att, noise_cm=0.0).run(1.0)
        h = sim.guard.map.height[sim.guard.map.weight > 0]
        self.assertLess(abs(float(np.median(h))), 0.3)
        self.assertLess(float(np.percentile(np.abs(h), 95)), 1.0)
        # Not told: the same frames read as a 4 deg ramp, which must show.
        g = T.TerrainGuard(logger=lambda m: None)
        g.process_frame(sim.camera.read())
        h2 = g.map.height[g.map.weight > 0]
        self.assertGreater(float(np.percentile(np.abs(h2), 95)), 3.0)


class _FakeCamera:
    """30 fps of empty frames, then stops the guard."""

    def __init__(self, guard, n):
        self.guard, self.n, self.reads = guard, n, 0
        self.intrinsics = T.CameraIntrinsics.from_fov()
        self.is_open = True

    def read(self):
        self.reads += 1
        if self.reads >= self.n:
            self.guard._running = False
        return T.DepthFrame(np.full((180, 240), np.nan, dtype=np.float32),
                            self.reads / 30.0)

    def close(self):
        pass


class TestTurning(unittest.TestCase):
    # A hole just left of and behind the front-left foot: where that foot
    # lands when the robot spins left (CCW) in place, nowhere near where it
    # lands spinning right or marching straight.
    HOLE = (-44.0, -32.0, 14.0, 27.0)

    def spin_checks(self, yaw_deg):
        x0, x1, y0, y1 = self.HOLE
        m = T.ElevationMap()
        fill_map(m, lambda x, y: np.where((x > x0) & (x < x1) & (y > y0) & (y < y1),
                                          -10.0, 0.0))
        g = T.TerrainGuard(emap=m, logger=lambda msg: None)
        pose = T.BodyPose()
        refs = {l: g._ground_under(pose, HIP_POSITIONS[l]) for l in T.LEG_ORDER}
        return g._check_stride(pose, 0.0, yaw_deg, refs)

    def test_turn_in_place_is_checked(self):
        self.assertTrue(all(r.status == T.Foothold.SAFE
                            for r in self.spin_checks(0.0).values()))
        self.assertTrue(self.spin_checks(10.0)[LEG_FL].unsafe)
        self.assertTrue(all(r.status == T.Foothold.SAFE
                            for r in self.spin_checks(-10.0).values()))

    def test_touchdown_follows_body_twist(self):
        # frac = 1 in body_twist_xy_path, body still at its start (k = 0).
        from inverse_kinematics.ik_and_gait import body_twist_xy_path
        hip = HIP_POSITIONS[LEG_FL]
        path = body_twist_xy_path(hip, 1, 1, num_steps=26, swing_fraction=5 / 26,
                                  fwd_cm=6.0, yaw_rad=math.radians(10.0))
        top = path[5]                                 # first stance tick: frac = 1
        self.assertFalse(top[3])
        expected = T._rotate(hip, math.radians(10.0) / 2) + np.array([0.0, 3.0])
        np.testing.assert_allclose([hip[0] + top[0], hip[1] + top[1]], expected, atol=0.02)

    def guard_with(self, spin_unsafe, checks_yaw):
        g = T.TerrainGuard(camera=object(), logger=lambda msg: None)
        step = {l: T.FootholdResult(T.Foothold.STEP_UP) for l in T.LEG_ORDER}
        spin = {l: T.FootholdResult(T.Foothold.SAFE) for l in T.LEG_ORDER}
        if spin_unsafe:
            spin[LEG_FL] = T.FootholdResult(T.Foothold.DROP)
        g._checks = {s: (spin if s == 0.0 else step) for s in T.STRIDE_CANDIDATES}
        g._checks_yaw = checks_yaw
        g._last_fuse_t = 0.0
        return g

    def test_turn_ok(self):
        d = self.guard_with(spin_unsafe=True, checks_yaw=10.0).plan(0.0, yaw_deg=0.0)
        self.assertEqual(d.state, T.TerrainState.BLOCKED)
        self.assertTrue(d.turn_ok)                    # not turning: nothing to stop
        self.assertFalse(self.guard_with(True, 10.0).plan(0.0, yaw_deg=10.0).turn_ok)
        self.assertTrue(self.guard_with(False, 10.0).plan(0.0, yaw_deg=10.0).turn_ok)
        # Checks made for another yaw do not vouch for this one.
        self.assertFalse(self.guard_with(False, 0.0).plan(0.0, yaw_deg=10.0).turn_ok)

    def test_turn_never_refused_outside_blocked(self):
        # A new, unchecked turn request while CLEAR, with an unsafe spin
        # check on file: only BLOCKED may refuse a turn.
        g = self.guard_with(spin_unsafe=True, checks_yaw=0.0)
        safe = {l: T.FootholdResult(T.Foothold.SAFE) for l in T.LEG_ORDER}
        for s in T.STRIDE_CANDIDATES:
            if s != 0.0:
                g._checks[s] = safe
        d = g.plan(0.0, yaw_deg=10.0)
        self.assertEqual(d.state, T.TerrainState.CLEAR)
        self.assertTrue(d.turn_ok)

    def test_plan_yaw_reaches_the_checks(self):
        sim = T.WalkSim(T.HeightField()).run(1.0)
        sim.guard.plan(sim.clock.t, yaw_deg=7.0)
        sim.guard.process_frame(sim.camera.read())
        self.assertEqual(sim.guard._checks_yaw, 7.0)


class TestWorker(unittest.TestCase):

    def test_processes_at_most_max_hz(self):
        g = T.TerrainGuard(logger=lambda msg: None)
        cam = _FakeCamera(g, 60)                      # 2 s of 30 fps
        g.camera = cam
        g._running = True
        g._worker()
        self.assertEqual(cam.reads, 60)               # every frame read...
        self.assertLessEqual(g._frames, int(2.0 * T.MAX_PROCESS_HZ) + 1)
        self.assertGreaterEqual(g._frames, int(2.0 * T.MAX_PROCESS_HZ) - 2)


class TestLog(unittest.TestCase):

    def test_applied_column(self):
        import csv
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            log = T.TerrainLog(d, label="blind")
            dec = T.TerrainDecision(0.5, T.TerrainState.SLOWED, "x", t=0.0)
            log.write(dec, {"x_cm": 1.0}, applied=False)
            log.write(T.TerrainDecision(0.5, T.TerrainState.SLOWED, "x", t=0.1),
                      {"x_cm": 1.0}, applied=True)      # toggled on: new row at once
            log.close()
            with open(log.path, newline="") as f:
                rows = list(csv.DictReader(f))
        self.assertEqual([r["applied"] for r in rows], ["0", "1"])
        self.assertEqual(rows[0]["turn_ok"], "1")


class TestCalibration(unittest.TestCase):

    def frames(self, true_mount, attitude=(0.0, 0.0), n=8):
        cam = T.SyntheticToFCamera(T.HeightField(), lambda: T.BodyPose(), mount=true_mount,
                                   attitude_fn=lambda: attitude, noise_cm=0.7,
                                   clock=T.SimClock())
        return [cam.read().depth_cm for _ in range(n)], cam.intrinsics

    def test_finds_3_deg_pitch_error(self):
        frames, intr = self.frames(T.MountPose(0.0, 47.5, 34.0, 48.0))
        r = T.fit_mount(frames, intr, T.MountPose(0.0, 47.5, 34.0, 45.0))
        self.assertAlmostEqual(r["pitch_down_deg"], 48.0, delta=0.2)
        self.assertAlmostEqual(r["z_cm"], 34.0, delta=0.5)
        self.assertAlmostEqual(r["roll_deg"], 0.0, delta=0.3)
        self.assertLess(r["rms_cm"], 1.0)

    def test_height_and_roll(self):
        # Camera 3 cm higher than configured, robot rolled 2 deg right side
        # down with the IMU saying 0: the floor reads 2 deg high on the right.
        frames, intr = self.frames(T.MountPose(0.0, 47.5, 37.0, 45.0), attitude=(2.0, 0.0))
        r = T.fit_mount(frames, intr, T.MountPose(0.0, 47.5, 34.0, 45.0))
        self.assertAlmostEqual(r["pitch_down_deg"], 45.0, delta=0.2)
        self.assertAlmostEqual(r["z_cm"], 37.0, delta=0.5)
        self.assertAlmostEqual(r["roll_deg"], 2.0, delta=0.3)

    def test_no_floor(self):
        empty = [np.full((180, 240), np.nan, dtype=np.float32)]
        with self.assertRaises(ValueError):
            T.fit_mount(empty, T.CameraIntrinsics.from_fov())


class TestPi5MainContract(unittest.TestCase):
    """pi5_main's terrain block lives in main(), which needs ROS and no test
    runs. This repeats its calls with the SAME names and keywords (see the
    TOF TERRAIN blocks in pi5_main.py), so renaming anything it uses breaks
    here instead of on the robot. Keep it in step with pi5_main."""

    def test_calls_pi5_main_makes(self):
        import csv
        import shutil
        import tempfile
        import time
        # The import line in pi5_main, name for name.
        from tof_terrain import (TerrainGuard, TerrainState, ToFCamera, Foothold,  # noqa: F401
                                 TerrainLog)
        from inverse_kinematics.ik_and_gait import LEG_ORDER

        camera = T.SyntheticToFCamera(T.HeightField(), lambda: T.BodyPose())
        terrain = TerrainGuard(camera)               # main(): TerrainGuard(ToFCamera())
        terrain.start()
        # Cleanups run last-in first-out: the worker stops, then the log is
        # closed, then its folder removed -- even if a call below fails
        # (Windows will not delete an open file).
        log_dir = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, log_dir, ignore_errors=True)
        self.addCleanup(terrain.stop)

        deadline = time.monotonic() + 20.0
        while terrain.stats()["frames"] == 0 and time.monotonic() < deadline:
            time.sleep(0.05)
        self.assertGreater(terrain.stats()["frames"], 0, "worker processed no frames")

        # Walk edge: reset() and a new log.
        terrain.reset()
        terrain_log = TerrainLog(log_dir, label="blind")
        self.addCleanup(terrain_log.close)
        self.assertTrue(terrain_log.path)
        # Every pass.
        terrain.set_motion(10.0, 0.0)
        terrain.set_attitude(0.5, -0.5)
        for enabled in (False, True):                # shadow pass, then applied
            tdec = terrain.plan(yaw_deg=-10.0)
            stride_scale = min(1.0, tdec.stride_scale)
            self.assertLessEqual(stride_scale, 1.0)
            self.assertIsInstance(tdec.state == TerrainState.BLOCKED and not tdec.turn_ok, bool)
            self.assertIn(tdec.state, TerrainState.CODES)
            TerrainState.SIDE_CODES.get(tdec.blocked_side, 0)
            leg_codes = [Foothold.CODES.get(tdec.legs[l].status, 0) if l in tdec.legs else 0
                         for l in LEG_ORDER]
            self.assertEqual(len(leg_codes), 4)
            self.assertIsInstance(tdec.overriding, bool)
            self.assertTrue(5.0 <= tdec.swing_height_cm <= 6.0)   # what pi5_main reads
            self.assertTrue(f"{tdec.state}: {tdec.reason} -> stride x{tdec.stride_scale:.2f}")
            pose = terrain.odometry.pose()
            terrain_log.write(tdec, {
                'x_cm': round(pose.x, 1), 'y_cm': round(pose.y, 1),
                'yaw_deg': round(math.degrees(pose.yaw), 1),
                'ground_z_cm': round(terrain.ground_z, 1),
                'roll_deg': 0.5, 'pitch_deg': -0.5,
                'sent_stride': 1.0},
                applied=enabled)
        terrain_log.close()
        with open(terrain_log.path, newline="") as f:
            rows = list(csv.DictReader(f))
        self.assertEqual([r["applied"] for r in rows], ["0", "1"])
        self.assertIn("ground_z_cm", rows[0])

        terrain.stop()                               # shutdown path
        self.assertIsNone(terrain._thread)


class TestClosedLoop(unittest.TestCase):
    """The robot walking at terrain, with the real crawl timing."""

    def assert_no_touchdown_in(self, sim, x0, x1, y0, y1):
        r = T.FOOT_RADIUS_CM
        bad = [f for f in sim.touchdowns
               if x0 - r < f[2] < x1 + r and y0 - r < f[3] < y1 + r]
        self.assertEqual(bad, [], f"feet landed in the hazard: {bad[:3]}")

    def test_flat_ground_reaches_full_speed(self):
        sim = T.WalkSim(T.HeightField()).run(40.0)
        states = {d.state for d in sim.decisions}
        self.assertNotIn(T.TerrainState.BLOCKED, states)
        self.assertNotIn(T.TerrainState.SLOWED, states)
        self.assertEqual(sim.decisions[-1].state, T.TerrainState.CLEAR)
        self.assertGreater(sim.true.pose(sim.clock.t).y, 100.0)

    def test_stops_before_trench_with_odometry_error(self):
        sim = T.WalkSim(T.HeightField().add_box(-100, 100, 120, 145, -15.0),
                        odom_error=0.05).run(60.0)
        self.assertEqual(sim.decisions[-1].state, T.TerrainState.BLOCKED)
        self.assert_no_touchdown_in(sim, -100, 100, 120, 145)

    def test_does_not_step_on_block(self):
        sim = T.WalkSim(T.HeightField().add_box(-100, 100, 110, 140, 10.0)).run(60.0)
        self.assertEqual(sim.decisions[-1].state, T.TerrainState.BLOCKED)
        self.assert_no_touchdown_in(sim, -100, 100, 110, 140)

    def test_small_hole_in_right_foot_line(self):
        x = HIP_POSITIONS[LEG_FR][0]
        hole = (x - 8, x + 8, 110, 126)
        sim = T.WalkSim(T.HeightField().add_box(*hole, -10.0)).run(60.0)
        self.assert_no_touchdown_in(sim, *hole)
        sides = {d.blocked_side for d in sim.decisions if d.blocked_side}
        self.assertIn("right", sides)
        self.assertNotIn("left", sides)

    def test_left_foot_line_clear_of_right_hole(self):
        # Sanity: the left foot line is nowhere near that hole.
        self.assertLess(HIP_POSITIONS[LEG_FL][0], 0)

    def test_walks_up_a_5_deg_ramp(self):
        # The synthetic body climbs with the ground. Without height
        # registration and per-foot references the ramp reads as STEP_UP.
        sim = T.WalkSim(T.HeightField().add_ramp(80.0, 5.0)).run(50.0)
        states = {d.state for d in sim.decisions}
        self.assertNotIn(T.TerrainState.BLOCKED, states)
        self.assertNotIn(T.TerrainState.SLOWED, states)
        pose = sim.true.pose(sim.clock.t)
        self.assertGreater(pose.y, 150.0)
        true_ground = sim.camera.ground_under(pose)
        self.assertGreater(true_ground, 5.0)             # really climbed
        self.assertAlmostEqual(sim.guard.ground_z, true_ground, delta=1.0)

    def test_low_rubble_is_walkable(self):
        # +/-1 cm stones: should not stop the robot (no false alarms).
        sim = T.WalkSim(T.HeightField().add_rubble(-100, 100, 60, 400, 1.0)).run(50.0)
        self.assertGreater(sim.true.pose(sim.clock.t).y, 80.0)
        self.assertNotEqual(sim.decisions[-1].state, T.TerrainState.BLOCKED)


class TestAdaptiveSwing(unittest.TestCase):
    """Swing height rises (never above MAX_SWING_HEIGHT_CM) when a front foot's
    swing path is blocked at the normal 5 cm, instead of shortening the stride."""

    def ridge_checks(self, ridge_cm):
        """_check_stride at full stride over ground with a thin ridge across the
        front feet's swing path (the touchdown itself is level, so SAFE)."""
        g = T.TerrainGuard(camera=object(), logger=lambda msg: None)
        fill_map(g.map, lambda x, y: np.where(np.abs(y - 33.0) < 2.0, ridge_cm, 0.0))
        pose = T.BodyPose()
        refs = {l: 0.0 for l in T.LEG_ORDER}
        return g._check_stride(pose, 1.0, 0.0, refs)

    def test_swing_clear_takes_the_apex(self):
        m = T.ElevationMap()
        fill_map(m, lambda x, y: np.where(np.abs(y - 45) < 2, 4.0, 0.0))
        ev = T.FootholdEvaluator(m)
        a, b = np.array([0.0, 40.0]), np.array([0.0, 50.0])
        self.assertFalse(ev.swing_clear(a, b))                      # 5 cm apex: 3.5 cm
        self.assertFalse(ev.swing_clear(a, b, swing_cm=5.0))        # same as the default
        self.assertTrue(ev.swing_clear(a, b, swing_cm=6.0))         # 6 cm apex: 4.5 cm

    def test_ladder_is_capped_at_the_knee_limit(self):
        self.assertEqual(T.SWING_LADDER[0], T.SWING_HEIGHT_CM)
        self.assertEqual(T.SWING_LADDER[-1], T.MAX_SWING_HEIGHT_CM)
        self.assertLessEqual(T.MAX_SWING_HEIGHT_CM, 6.0)
        self.assertEqual(list(T.SWING_LADDER), sorted(T.SWING_LADDER))

    def test_flat_ground_asks_for_nothing_extra(self):
        legs = self.ridge_checks(0.0)
        for r in legs.values():
            self.assertEqual(r.status, T.Foothold.SAFE)
            self.assertEqual(r.swing_cm, T.SWING_HEIGHT_CM)

    def test_low_ridge_raises_the_swing_instead_of_blocking(self):
        legs = self.ridge_checks(4.0)
        for leg in T.FRONT_LEGS:
            self.assertEqual(legs[leg].status, T.Foothold.SAFE, legs[leg])
            self.assertGreater(legs[leg].swing_cm, T.SWING_HEIGHT_CM)
            self.assertLessEqual(legs[leg].swing_cm, T.MAX_SWING_HEIGHT_CM)

    def test_ridge_above_the_cap_is_still_swing_blocked(self):
        # 6 cm apex clears 4.5 cm: a 5 cm ridge is beyond what the knee allows.
        for leg in T.FRONT_LEGS:
            self.assertEqual(self.ridge_checks(5.0)[leg].status, T.Foothold.SWING_BLOCKED)

    def test_ridge_the_old_gait_blocked_is_now_clear(self):
        # 4 cm: blocked at the 5 cm swing (3.5 cm clearance) before this change.
        g = T.TerrainGuard(camera=object(), logger=lambda msg: None)
        fill_map(g.map, lambda x, y: np.where(np.abs(y - 33.0) < 2.0, 4.0, 0.0))
        pose = T.BodyPose()
        lift = pose.to_odom(np.array([-26.5, 28.75]))
        touch = pose.to_odom(np.array([-26.5, 38.75]))
        self.assertFalse(g.evaluator.swing_clear(lift, touch, 0.0))
        self.assertEqual(g._swing_needed(lift, touch, 0.0), 5.5)

    def guard_with_swing(self, swing_cm):
        g = T.TerrainGuard(camera=object(), logger=lambda msg: None)
        checks = {}
        for s in T.STRIDE_CANDIDATES:
            checks[s] = {l: T.FootholdResult(T.Foothold.SAFE, swing_cm=swing_cm)
                         for l in T.LEG_ORDER}
        g._checks = checks
        g._checks_yaw = 0.0
        return g

    def test_plan_reports_the_swing_and_holds_it_for_the_rear_feet(self):
        g = self.guard_with_swing(6.0)
        g._last_fuse_t = 0.0
        d = g.plan(0.0)
        self.assertEqual(d.swing_height_cm, 6.0)
        self.assertEqual(d.stride_scale, 1.0)           # raised swing, not a shorter stride
        # The hazard leaves the front feet's view: the swing stays up while the
        # body has not walked on...
        g._checks = self.guard_with_swing(T.SWING_HEIGHT_CM)._checks
        g.set_motion(10.0, 0.0, now=0.0)
        g._last_fuse_t = 1.0
        self.assertEqual(g.plan(1.0).swing_height_cm, 6.0)
        # ...and comes down once it has walked SWING_HOLD_CM (5.3 cm/s).
        g._last_fuse_t = 10.0
        self.assertEqual(g.plan(10.0).swing_height_cm, 6.0)     # ~48 cm
        g._last_fuse_t = 25.0
        self.assertEqual(g.plan(25.0).swing_height_cm, T.SWING_HEIGHT_CM)   # ~127 cm

    def test_swing_never_exceeds_the_cap(self):
        g = self.guard_with_swing(9.0)                  # a bogus check
        g._last_fuse_t = 0.0
        self.assertEqual(g.plan(0.0).swing_height_cm, T.MAX_SWING_HEIGHT_CM)

    def test_no_frames_means_the_plain_gait(self):
        g = self.guard_with_swing(6.0)
        g._last_fuse_t = 0.0
        self.assertEqual(g.plan(0.0).swing_height_cm, 6.0)
        d = g.plan(10.0)                                 # frames went stale
        self.assertEqual(d.state, T.TerrainState.OFF)
        self.assertEqual(d.swing_height_cm, T.SWING_HEIGHT_CM)
        g._last_fuse_t = 10.0
        self.assertEqual(g.plan(10.0).swing_height_cm, 6.0)     # live again, new hazard

    def test_reset_forgets_the_swing(self):
        g = self.guard_with_swing(6.0)
        g._last_fuse_t = 0.0
        g.plan(0.0)
        g.reset()
        self.assertEqual(g._swing_out, T.SWING_HEIGHT_CM)

    def test_log_row_has_the_swing(self):
        g = self.guard_with_swing(5.5)
        g._last_fuse_t = 0.0
        self.assertEqual(g.plan(0.0).as_row()["swing_cm"], 5.5)

    def test_knee_rate_at_the_cap_stays_in_the_walking_envelope(self):
        # The reason for the cap: the 188:1 knee free speed is 180 deg/s, i.e.
        # 16.2 deg per 90 ms tick. At the cap the worst walking case (turning,
        # +-2 cm levelling offsets, 4 cm body shift) must stay under 80%.
        from inverse_kinematics.ik_and_gait import (
            InverseKinematics, GaitIK, body_twist_xy_path, body_shift_profile,
            apply_body_shift, phase_offsets, LEG_SIGN_X, LEG_SIGN_Y, GAIT_STEPS,
            SWING_STEPS, LEG_ORDER)
        eng = InverseKinematics({'a': 9.65, 'b': 26.84, 'c': 24.37})
        offs = phase_offsets(GAIT_STEPS, SWING_STEPS)
        worst = 0.0
        for fwd, yaw, shift, dz in ((10.0, 0.0, 2.0, (0, 0, 0, 0)),
                                    (10.0, 0.0, 2.0, (4, -4, 4, -4)),
                                    (5.0, -10.0, 4.0, (0, 0, 0, 0)),
                                    (5.0, 10.0, 4.0, (2, -2, 2, -2))):
            xy = {l: body_twist_xy_path(
                HIP_POSITIONS[l], LEG_SIGN_X[l], LEG_SIGN_Y[l], num_steps=GAIT_STEPS,
                swing_fraction=SWING_STEPS / GAIT_STEPS, fwd_cm=fwd,
                yaw_rad=math.radians(yaw), center_height_z=36.0 + dz[l],
                swing_height=T.MAX_SWING_HEIGHT_CM, stance_push=0.0) for l in LEG_ORDER}
            sw = [i for i, s in enumerate(xy[LEG_FL]) if s[3]]
            sh = body_shift_profile(sw, offs, GAIT_STEPS, shift)
            for l in LEG_ORDER:
                a = GaitIK(eng, apply_body_shift(xy[l], l, offs, sh, GAIT_STEPS)).get_gait_ik()
                for i in range(len(a)):
                    worst = max(worst, abs(a[(i + 1) % len(a)][2] - a[i][2]))
        self.assertLess(worst / 16.2, 0.80)


if __name__ == "__main__":
    unittest.main()
