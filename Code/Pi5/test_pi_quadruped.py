import sys
import time
import unittest
import link_frame
from unittest.mock import MagicMock, patch

# --- 1. Universal Hardware Mocks ---
# These prevent scripts from crashing when looking for real I2C buses or serial ports
sys.modules['serial'] = MagicMock()
sys.modules['smbus2'] = MagicMock()
sys.modules['cv2'] = MagicMock()
sys.modules['power_monitor'] = MagicMock()
sys.modules['audio'] = MagicMock()
sys.modules['webcam'] = MagicMock()
sys.modules['stream_server'] = MagicMock()
sys.modules['navigation'] = MagicMock()
sys.modules['imu'] = MagicMock()

# Now we can safely import the targets without triggering physical hardware checks
import rclpy
try:
    from Code.Pi5.pi5_main import (PiQuadrupedController, RobotMode, RobotActivity,
                                   main)
except:
    from pi5_main import (PiQuadrupedController, RobotMode, RobotActivity,
                               main)

def _put_at_stand(controller):
    """Fresh position reports with every leg at the stand pose."""
    for leg in controller.homed:
        controller.leg_pose[leg] = (time.monotonic(), tuple(controller.stand_pose[:3]))


class TestPi5QuadrupedSoftware(unittest.TestCase):
    
    @classmethod
    def setUpClass(cls):
        """Initialize ROS 2 context once for the test suite context."""
        if not rclpy.ok():
            rclpy.init()

    @classmethod
    def tearDownClass(cls):
        """Shutdown ROS 2 context gracefully."""
        if rclpy.ok():
            rclpy.shutdown()

    @patch('serial.Serial')
    def test_controller_initialization(self, mock_serial):
        """Verifies that the controller node initializes, sets up kinematic engines, and creates global variables."""
        # Setup mock serial instances
        mock_instance = MagicMock()
        mock_serial.return_value = mock_instance
        
        # Instantiate node
        controller = PiQuadrupedController()
        
        # Two 16-byte terminators: 0xFF tells the Pico to cycle the buffer,
        # 0xFE tells it to hold on the final step (used for recovery paths).
        self.assertTrue(hasattr(controller, 'end_marker'), "Missing 'end_marker' attribute in controller setup!")
        self.assertEqual(controller.end_marker, b'\xFF' * 16, "The cycling end_marker is not the 16-byte 0xFF block.")
        self.assertEqual(controller.oneshot_end_marker, b'\xFE' * 16, "The one-shot end marker is not the 16-byte 0xFE block.")
        
        # Verify initial state engine allocation. Mode (what the operator asked
        # for) and activity (what the robot is transiently doing) are separate
        # fields -- they used to be one, which stranded staged recoveries.
        self.assertEqual(controller.current_mode, RobotMode.MANUAL)
        self.assertEqual(controller.current_activity, RobotActivity.NORMAL)
        self.assertIsNotNone(controller.ik_engine)
        self.assertIsNotNone(controller.path_gen)
        
        # Clean up background threads spawned by init
        controller.close_hardware()

    @patch('serial.Serial')
    def test_recovery_state_transition_and_framing(self, mock_serial):
        """Verifies that handle_recovery locks state threads, parses metrics, and streams correct NaN termination blocks."""
        mock_port = MagicMock()
        mock_serial.return_value = mock_port
        
        controller = PiQuadrupedController()
        
        # Bypass forward kinematics lookup calculations for pure logic parsing verification
        # The internal calculation yields raw motor joint values [roll, pitch, knee]
        controller.ik_engine.calculate = MagicMock(return_value=[0.0, 0.0, 0.0])
        
        # --- FIXED FOR TRUNCATION CRASH: Provide exact 4-value elements containing [X, Y, Z, is_swing] ---
        # The background gait serial worker processes frames expecting a swing flag at index 3.
        valid_recovery_coordinates = [
            [0.0, 0.0, 30.0, False],
            [0.0, 0.0, 33.0, False],
            [0.0, 0.0, 36.0, False]
        ]
        controller.recovery_engine.get_recovery_gait = MagicMock(return_value=valid_recovery_coordinates)
        
        # A standing robot whose leg on this port is homed: that is when a
        # recovery is allowed to move anything.
        from pi5_main import EXPECTED_PICO_FW
        controller.port_by_leg = {0: mock_port}
        controller.homed = {leg: True for leg in controller.homed}
        controller.leg_fw[0] = EXPECTED_PICO_FW
        controller.standing = True

        # Formulate a structured abort string matching what the Pico transmits on touchdown
        sample_abort_msg = "ABORTED,4.5,-2.1,12.8"
        
        # Execute recovery procedure
        controller.handle_recovery(sample_abort_msg, mock_port)
        
        # Allow the background worker thread a brief tick to process the step queue and clear the state
        timeout = 1.0
        start_time = time.time()
        while controller.current_activity == RobotActivity.RECOVERY and (time.time() - start_time) < timeout:
            time.sleep(0.01)

        # Recovery clears the ACTIVITY. It must leave the operating mode alone --
        # a stumble should not silently drop the robot out of GPS navigation.
        self.assertEqual(controller.current_activity, RobotActivity.NORMAL,
                         "The recovery routine failed to release the activity back to NORMAL.")
        self.assertEqual(controller.current_mode, RobotMode.MANUAL,
                         "Recovery must not change the operating mode.")
        
        # Expected: START marker, 16-byte float packs, then the one-shot
        # terminator -- a recovery path must not be cycled by the Pico.
        mock_port.write.assert_any_call(b'\xAA\xAA')
        mock_port.write.assert_any_call(b'\xFE' * 16)
        self.assertTrue(controller.standing)
        
        controller.close_hardware()

    @patch('serial.Serial')
    def test_pack_voltage_parsing(self, mock_serial):
        """VBAT,<leg>,<mV> lines are consumed and stored; -1, stale or
        malformed data reads back as -1; other lines are left alone."""
        mock_serial.return_value = MagicMock()
        controller = PiQuadrupedController()
        try:
            self.assertEqual(controller.pack_voltage_mv(), -1, "No report yet should read -1.")

            self.assertTrue(controller.record_pack_voltage("VBAT,0,11840"))
            self.assertEqual(controller.pack_voltage_mv(), 11840)

            self.assertTrue(controller.record_pack_voltage("VBAT,0,-1"))
            self.assertEqual(controller.pack_voltage_mv(), -1)

            # Malformed or unknown-leg lines are consumed but change nothing.
            controller.record_pack_voltage("VBAT,0,12000")
            self.assertTrue(controller.record_pack_voltage("VBAT,0,abc"))
            self.assertTrue(controller.record_pack_voltage("VBAT,9,9000"))
            self.assertTrue(controller.record_pack_voltage("VBAT,0"))
            self.assertEqual(controller.pack_voltage_mv(), 12000)

            # A second board's reading is averaged in; an invalid one is not.
            self.assertTrue(controller.record_pack_voltage("VBAT,2,12200"))
            self.assertEqual(controller.pack_voltage_mv(), 12100)
            controller.record_pack_voltage("VBAT,3,-1")
            self.assertEqual(controller.pack_voltage_mv(), 12100)

            # A stale leg drops out; all stale reads as -1.
            t, mv = controller.pack_voltage[0]
            controller.pack_voltage[0] = (t - 10.0, mv)
            self.assertEqual(controller.pack_voltage_mv(), 12200)
            t, mv = controller.pack_voltage[2]
            controller.pack_voltage[2] = (t - 10.0, mv)
            self.assertEqual(controller.pack_voltage_mv(), -1)

            # CUR lines are not VBAT's to consume, and CUR parsing still works.
            cur = "CUR,0,1,2,3,4,5,6"
            self.assertFalse(controller.record_pack_voltage(cur))
            self.assertTrue(controller.record_motor_currents(cur))
            self.assertFalse(controller.record_motor_currents("VBAT,0,12000"))
        finally:
            controller.close_hardware()

    @patch('serial.Serial')
    def test_home_refused_while_up(self, mock_serial):
        """Homing zeroes a leg's encoders where it is, so it is refused while
        the robot is standing or walking and accepted once it is stopped."""
        port = MagicMock()
        mock_serial.return_value = port
        controller = PiQuadrupedController()
        try:
            controller.port_by_leg[0] = port
            controller.standing = True
            controller.request_home_leg(0)
            time.sleep(0.1)
            self.assertNotIn((link_frame.HOME_CMD,), [c.args for c in port.write.call_args_list],
                             "Home must be refused while the robot is standing.")
            controller.standing = False
            controller.request_home_leg(0)
            time.sleep(0.1)
            port.write.assert_any_call(link_frame.HOME_CMD)
        finally:
            controller.close_hardware()

    @patch('serial.Serial')
    def test_go_uses_live_command_and_stop_cancels_it(self, mock_serial):
        """Go returns at once (no sleep inside a ROS callback), starts from the
        control loop's current command rather than a gait built at boot, and
        a Stop during its ramp cancels the walk before it starts."""
        mock_serial.return_value = MagicMock()
        controller = PiQuadrupedController()
        try:
            from pi5_main import EXPECTED_PICO_FW
            for leg in controller.homed:
                controller.homed[leg] = True
                controller.leg_fw[leg] = EXPECTED_PICO_FW   # Go needs every leg's firmware confirmed
            controller.standing = True
            self.assertFalse(controller.engage_walking(), "no position reports: Go refused")
            _put_at_stand(controller)
            controller.cmd_direction = 0
            controller.cmd_stride_scale = 0.0          # e.g. avoidance BLOCKED
            t0 = time.monotonic()
            self.assertTrue(controller.engage_walking())
            self.assertLess(time.monotonic() - t0, 1.0, "Go must not block for its ramp.")
            self.assertIsNotNone(controller.walk_pending)
            self.assertFalse(controller.walking_enabled)
            self.assertEqual(controller.last_sent_stride_scale, 0.0,
                             "Go must start from the live command, not full stride.")
            controller.request_stop()
            self.assertIsNone(controller.walk_pending)
            self.assertFalse(controller.walking_enabled)
        finally:
            controller.close_hardware()

    @patch('serial.Serial')
    def test_pos_line_diagnostics(self, mock_serial):
        """POS lines carry the firmware version and tracking error; older
        firmware without them still parses; the status block reports them."""
        mock_serial.return_value = MagicMock()
        controller = PiQuadrupedController()
        try:
            from pi5_main import EXPECTED_PICO_FW
            self.assertTrue(controller.record_leg_pose(
                f"POS,0,-15.55,44.44,85.11,0,1,{EXPECTED_PICO_FW},0.4,-1.2,2.0"))
            self.assertEqual(controller.leg_fw[0], EXPECTED_PICO_FW)
            self.assertEqual(controller.leg_track_err[0], (0.4, -1.2, 2.0))
            self.assertTrue(controller.record_leg_pose("POS,2,1.0,2.0,3.0,3,1"))
            self.assertEqual(controller.leg_fw[2], -1)
            self.assertIsNone(controller.leg_track_err[2])

            block = controller.diagnostics_block()
            self.assertEqual(len(block), 4 + 4 * 10)
            self.assertEqual(block[3], EXPECTED_PICO_FW)
            fl = block[4:14]
            self.assertEqual(fl[1], EXPECTED_PICO_FW)
            self.assertEqual(fl[2], 3, "fresh pose and tracking error")
            self.assertEqual(fl[3:6], [-156, 444, 851])
            self.assertEqual(fl[6:9], [4, -12, 20])
            rr = block[24:34]
            self.assertEqual(rr[1], -1)
            self.assertEqual(rr[2], 1, "fresh pose, no tracking error")
            self.assertEqual(rr[9], 3)

            # The <homed> flag is still reconciled, with the current firmware
            # version (no version warning involved): a Pico that reset ...
            controller.homed[1] = True
            controller.record_leg_pose(f"POS,1,0,0,0,0,0,{EXPECTED_PICO_FW},0,0,0")
            self.assertFalse(controller.homed[1], "a reset Pico must be un-homed")
            # ... and one that kept its zero across a Pi restart.
            controller.homed[3] = False
            controller.record_leg_pose(f"POS,3,0,0,0,0,1,{EXPECTED_PICO_FW},0,0,0")
            self.assertTrue(controller.homed[3], "a still-homed Pico keeps its zero")
        finally:
            controller.close_hardware()

    @patch('serial.Serial')
    def test_event_log_and_extras(self, mock_serial):
        """STALL / CONTACT / ABORTED lines land in the event log (newest
        first, ABORTED's leg taken from its port) and the status message
        carries the extras and the log at fixed positions."""
        port = MagicMock()
        mock_serial.return_value = port
        controller = PiQuadrupedController()
        try:
            controller.port_by_leg[2] = port
            controller.record_event_line(port, "STALL,2,knee")
            controller.record_event_line(port, "ABORTED,1.0,2.0,3.0")
            controller.record_event_line(port, "CONTACT,9,pitch")     # unknown leg
            controller.record_event_line(port, "POS,2,0,0,0,0,1")     # not an event
            block = controller.events_block()
            self.assertEqual(len(block), 1 + 4 * 20)
            self.assertEqual(block[0], 3)
            self.assertEqual(block[1 + 1:1 + 4], [2, -1, 1])       # CONTACT, leg ?, pitch
            self.assertEqual(block[5 + 1:5 + 4], [3, 2, -1])       # ABORTED, RR from port
            self.assertEqual(block[9 + 1:9 + 4], [1, 2, 2])        # STALL, RR, knee
            for _ in range(25):
                controller.record_event_line(port, "STALL,0,roll")
            self.assertEqual(controller.events_block()[0], 20, "log keeps the last 20")

            controller.extra_readout = [427, 110, 410, 615, 0x50000]
            captured = {}
            controller.homing_status_pub = MagicMock()
            controller.homing_status_pub.publish = lambda m: captured.setdefault('d', list(m.data))
            controller.publish_homing_status()
            d = captured['d']
            self.assertEqual(len(d), 195)        # + manual hold, re-identify, client age
            self.assertEqual(d[97:102], [427, 110, 410, 615, 0x50000])
            self.assertEqual(d[102], 20)
        finally:
            controller.close_hardware()

    @patch('serial.Serial')
    def test_reidentify_and_client_watchdog(self, mock_serial):
        """Re-identify: refused while walking; fresh announcements win; a leg
        that did not announce keeps its port unless another leg claimed it.
        Client watchdog: stops a MANUAL walk with no client, not an autonomous one."""
        import pi5_main as P
        mock_serial.return_value = MagicMock()
        controller = PiQuadrupedController()
        try:
            ports = [MagicMock(port=f'/dev/p{i}') for i in range(4)]
            controller.port_by_leg = {0: ports[0], 1: ports[1], 2: ports[2], 3: ports[3]}
            controller.walking_enabled = True
            self.assertFalse(controller.request_reidentify(), "refused while walking")
            controller.walking_enabled = False
            self.assertTrue(controller.request_reidentify())
            # Boards on ports 0 and 2 now announce each other's ids; leg 3 is silent.
            controller.register_leg_announcement(ports[0], "LEG,2,1")
            controller.register_leg_announcement(ports[2], "LEG,0,1")
            controller.register_leg_announcement(ports[1], "LEG,1,1")
            self.assertIs(controller.port_by_leg[0], ports[0], "old map stays until the swap")
            controller.reid_started -= P.REID_WINDOW_S + 0.1
            new = controller.service_reidentify()
            self.assertIs(new[0], ports[2])
            self.assertIs(new[2], ports[0])
            self.assertIs(new[1], ports[1])
            self.assertIs(new[3], ports[3], "silent leg keeps its unclaimed port")
            self.assertIsNone(controller.reid_started)

            # Client watchdog.
            controller.walking_enabled = True
            controller.client_seen_t = time.monotonic()
            self.assertFalse(controller.check_client_link(), "client is fresh")
            controller.client_seen_t = time.monotonic() - P.CLIENT_TIMEOUT_S - 0.5
            controller.current_mode = RobotMode.AUTONOMOUS
            self.assertFalse(controller.check_client_link(), "autonomous runs are exempt")
            controller.current_mode = RobotMode.MANUAL
            self.assertTrue(controller.check_client_link(), "manual walk with no client stops")
            self.assertFalse(controller.walking_enabled)
        finally:
            controller.close_hardware()

class TestSafetyFixes(unittest.TestCase):
    """Logic behind the 2026-12-21 review fixes. system_sim.py runs the same
    failures against the real Pico firmware."""

    @classmethod
    def setUpClass(cls):
        if not rclpy.ok():
            rclpy.init()

    def setUp(self):
        import pi5_main
        self.P = pi5_main
        with patch('serial.Serial', side_effect=lambda *a, **k: MagicMock()):
            self.c = PiQuadrupedController()
        c = self.c
        c.port_by_leg = {leg: MagicMock(port=f'p{leg}') for leg in c.homed}
        for leg in c.homed:
            c.homed[leg] = True
            c.leg_fw[leg] = pi5_main.EXPECTED_PICO_FW
        _put_at_stand(c)

    def tearDown(self):
        self.c.close_hardware()

    def writes(self, leg):
        return [w.args[0] for w in self.c.port_by_leg[leg].write.call_args_list]

    def test_go_needs_every_leg_at_the_stand_pose(self):
        c = self.c
        c.standing = True
        self.assertIsNone(c.stand_ready())
        c.leg_pose[1] = (time.monotonic(), (90.0, 0.0, 180.0))      # never left home
        self.assertIn('Front-Right', c.stand_ready())
        self.assertFalse(c.engage_walking())
        _put_at_stand(c)
        c.motion_until = time.monotonic() + 1.0
        self.assertFalse(c.engage_walking(), "still on the Stand ramp")

    def test_abort_while_not_standing_moves_nothing(self):
        c = self.c
        c.homed[3] = False
        c.handle_recovery("ABORTED,0,0,-6", c.port_by_leg[3])
        time.sleep(0.1)
        self.assertFalse(c.standing)
        for leg in range(4):
            self.assertNotIn(b'\xAA\xAA', self.writes(leg))

    def test_leg_that_keeps_aborting_is_given_up(self):
        c = self.c
        for _ in range(self.P.RECOVERY_MAX + 1):
            self.assertEqual(c.faulted_legs, set())
            c.standing = True
            c.handle_recovery("ABORTED,-15,44,85", c.port_by_leg[2])
            time.sleep(0.05)
        self.assertEqual(c.faulted_legs, {2})
        self.assertFalse(c.standing)
        self.assertFalse(c.request_stand())
        c.request_stop()
        self.assertEqual(c.faulted_legs, set())

    def test_stop_is_repeated_until_confirmed(self):
        c = self.c
        c.request_stop()
        for leg in (0, 1, 2):
            c.record_frame_reply(f"RELAXED,{leg}")
        time.sleep(0.35)
        n = [self.writes(leg).count(link_frame.RELAX_CMD) for leg in range(4)]
        self.assertGreaterEqual(n[3], 3, n)
        self.assertLessEqual(max(n[:3]), 2, n)
        c.record_frame_reply("RELAXED,3")
        self.assertEqual(c.stop_pending, {})

    def test_frame_is_resent_until_acknowledged(self):
        c = self.c
        self.assertTrue(c.request_stand())
        time.sleep(0.12)
        seq = {leg: c.unacked[leg]['seq'] for leg in c.unacked}
        for leg in (0, 2, 3):
            c.record_frame_reply(f"ACK,{leg},{seq[leg]}")
        time.sleep(0.4)
        frames = [self.writes(leg).count(b'\xAA\xAA') for leg in range(4)]
        self.assertGreaterEqual(frames[1], 3, frames)
        self.assertLessEqual(max(frames[0], frames[2], frames[3]), 2, frames)

    def test_nothing_is_sent_after_a_stop(self):
        c = self.c
        gen = c.stop_gen
        c.request_stop()
        hold = [[list(c.stand_pose) + [0.0]] * 4] * 2
        self.assertFalse(c.send_entire_gait(hold, cycle=False, gen=gen),
                         "a move decided before the Stop must be dropped")
        self.assertFalse(c.send_entire_gait(hold, steer=True),
                         "a steering update needs a walk to steer")
        self.assertFalse(c.settle_to_stand())

    def test_home_discards_the_old_position(self):
        c = self.c
        c.record_homed("HOMED,1")
        self.assertNotIn(1, c.leg_pose)
        self.assertEqual(c.stand_start_poses()[0][1], self.P.HOME_POSE)

    def test_runaway_unhomes_the_leg(self):
        c = self.c
        c.standing = True
        self.assertTrue(c.record_frame_reply("RUNAWAY,0,pitch"))
        self.assertFalse(c.homed[0])
        self.assertFalse(c.standing)

    def test_leaving_a_route_stands_still(self):
        c = self.c
        c.current_mode = RobotMode.AUTONOMOUS
        c.walking_enabled = True
        c.target_direction = 45
        c.nav_cmd_callback(MagicMock(data=3))
        self.assertEqual(c.current_mode, RobotMode.MANUAL)
        self.assertFalse(c.walking_enabled)
        self.assertTrue(c.standing)
        self.assertEqual(c.target_direction, 0)
        self.assertTrue(c.hold_cancel)
        c.walking_enabled = True                # already manual: keep walking
        c.nav_mode_callback(MagicMock(data=False))
        self.assertTrue(c.walking_enabled)

    def test_serial_worker_survives_an_error(self):
        c = self.c
        c.command_queue.append(None)            # makes the worker raise
        time.sleep(0.2)
        c.request_stop()
        time.sleep(0.2)
        self.assertTrue(c.gait_worker_thread.is_alive())
        for leg in range(4):
            self.assertIn(link_frame.RELAX_CMD, self.writes(leg))

    def test_error_during_a_recovery_does_not_block_the_next_one(self):
        c = self.c
        with c.serial_lock:
            c.current_activity = RobotActivity.RECOVERY
            c.emergency_queue = ()              # makes the worker raise
        time.sleep(0.2)
        self.assertEqual(c.current_activity, RobotActivity.NORMAL)

    def test_damaged_line_is_dropped(self):
        c = self.c
        port = MagicMock(port='p9')
        good = b"VBAT,0,12000"
        check = 0
        for b in good:
            check ^= b
        port.in_waiting = 1
        port.read.side_effect = [good + b"*%02X\nVBAT,0,2000*%02X\nVBAT,0,2000\n" % (check, check)]
        c.ser_list, c.rx_buffers = [port], [b'']
        self.assertEqual([line for _, line in c.read_pico_lines()], ["VBAT,0,12000"])
        port.in_waiting = 0
        c.ser_list, c.rx_buffers = [], []

    def test_silent_leg_stops_the_walk_but_not_a_deactivated_one(self):
        c = self.c
        for off, walking in (({1}, True), (set(), False)):
            c.standing = c.walking_enabled = True
            c.deactivated_legs = off
            _put_at_stand(c)
            t, pose = c.leg_pose[1]
            c.leg_pose[1] = (t - 2 * self.P.LEG_SILENT_S, pose)
            c.check_legs()
            self.assertEqual(c.walking_enabled, walking)

    def test_leg_that_missed_a_stop_is_stopped_again(self):
        c = self.c
        c.request_stop()
        for leg in range(4):
            c.record_frame_reply(f"RELAXED,{leg}")
        time.sleep(0.1)
        n = self.writes(2).count(link_frame.RELAX_CMD)
        c.leg_state = {0: 0, 1: 0, 2: 2 | 4, 3: 0}
        c.check_legs()
        time.sleep(self.P.LEG_MISMATCH_S + 0.05)
        c.check_legs()
        time.sleep(0.1)
        self.assertGreater(self.writes(2).count(link_frame.RELAX_CMD), n)
        self.assertNotIn(b'\xAA\xAA', self.writes(2))

    def test_steering_is_slewed(self):
        step = PiQuadrupedController.slew_command
        d, s, n = 0.0, 1.0, 0
        while (d, s) != (-90.0, 0.0):
            d2, s2 = step(-500, 0.0, d, s)
            self.assertLessEqual(abs(d2 - d), self.P.SLEW_DIRECTION_DEG + 1e-9)
            self.assertLessEqual(abs(s2 - s), self.P.SLEW_STRIDE + 1e-9)
            d, s, n = d2, s2, n + 1
            self.assertLess(n, 10)

    def test_stand_ramp_is_within_motor_speed(self):
        c = self.c
        ramp = c.build_ramp(self.P.HOME_POSE, {leg: c.stand_pose for leg in range(4)})
        self.assertEqual(len(ramp), self.P.RAMP_STEPS + 1)
        for j, free in enumerate((360.0, 360.0, 180.0)):
            worst = max(abs(b[0][j] - a[0][j]) for a, b in zip(ramp, ramp[1:]))
            self.assertLess(worst / self.P.STEP_TICK_S, 0.5 * free, f"joint {j}")
        for got, want in ((ramp[0][0], self.P.HOME_POSE), (ramp[-1][0], c.stand_pose)):
            for a, b in zip(got, want):
                self.assertAlmostEqual(a, b, places=1)


if __name__ == '__main__':
    print("Executing standalone headless validation suite...")
    unittest.main()