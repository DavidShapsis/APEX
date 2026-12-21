"""Runs the real pi5_main.main() for about 10 s against four fake legs.

system_sim.py runs its own copy of the control loop, so this is the check on the
loop main() really uses. The fake legs acknowledge frames and Stops as the
firmware does, but they do not move. No hardware or ROS needed:

    python test_main_loop.py
"""
import sys
import threading
import time
import types
import unittest
from unittest.mock import MagicMock

ports = []              # the fake UARTs, index = leg
ros_ok = [False]


class FakeLeg:
    def __init__(self, port, *_, **__):
        self.port = port
        self.is_open = True
        self.tx = []
        self.rx = b''
        self.seq = 0
        self.leg = None
        if 'AMA' in port and len(ports) < 4:
            self.leg = len(ports)
            self.rx = b'LEG,%d,0\n' % self.leg
            ports.append(self)

    @property
    def in_waiting(self):
        return len(self.rx)

    def read(self, n=1):
        out, self.rx = self.rx[:n], self.rx[n:]
        return out

    def write(self, data):
        data = bytes(data)
        if self.tx and self.tx[-1] == b'\xaa\xaa':
            self.seq = data[0]
        self.tx.append(data)
        if self.leg is None:
            return
        if data in (b'\xff' * 16, b'\xfe' * 16):
            self.rx += b'ACK,%d,%d\n' % (self.leg, self.seq)
        elif data[:2] == b'\xac\xac':
            self.rx += b'RELAXED,%d\n' % self.leg

    def flush(self):
        time.sleep(0.02)

    def reset_output_buffer(self):
        pass

    def close(self):
        self.is_open = False


class Node:
    def __init__(self, *_, **__):
        self.log = MagicMock()

    def get_logger(self):
        return self.log

    def create_publisher(self, *_, **__):
        return MagicMock()

    create_subscription = create_timer = create_publisher

    def destroy_node(self):
        pass


def stub(name, **attrs):
    module = types.ModuleType(name)
    module.__dict__.update(attrs)
    sys.modules[name] = module
    return module


def message(name):
    return type(name, (), {'__init__': lambda self, data=None: setattr(self, 'data', data)})


stub('rclpy', init=lambda *a, **k: ros_ok.__setitem__(0, True), ok=lambda: ros_ok[0],
     shutdown=lambda *a, **k: ros_ok.__setitem__(0, False),
     node=stub('rclpy.node', Node=Node),
     executors=stub('rclpy.executors', MultiThreadedExecutor=MagicMock))
stub('std_msgs', msg=stub('std_msgs.msg', **{n: message(n) for n in (
    'Float32MultiArray', 'Float64MultiArray', 'Int32', 'Int32MultiArray', 'Bool', 'String')}))
stub('serial', Serial=FakeLeg)
for _name in ('smbus2', 'power_monitor', 'audio', 'webcam', 'boot_display', 'imu',
              'busio', 'cv2', 'stream_server'):
    sys.modules[_name] = MagicMock()

import pi5_main                                                         # noqa: E402


class FakeHub:
    """Sensors that always work, until `fail` makes every loop pass raise."""
    fail = False
    roll = 0.0

    def __init__(self, *_, **__):
        pass

    def start(self):
        pass

    def stop(self):
        pass

    def nav_snapshot(self):
        if FakeHub.fail:
            raise RuntimeError('forced by the test')
        now = time.monotonic()
        return dict(heading=10.0, heading_t=now, heading_age=0, has_fix=False,
                    satellites=0, lat=0, lon=0, fix_age=float('inf'), hdop=None, age=0, t=0)

    def imu_snapshot(self):
        return dict(roll=FakeHub.roll, pitch=0.0)

    def power_snapshot(self):
        return None

    def health(self, timeout=2):
        return {}


def until(condition, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if condition():
            return True
        time.sleep(0.02)
    return False


class TestMainLoop(unittest.TestCase):
    def test_main_loop(self):
        made = []
        real = pi5_main.PiQuadrupedController

        class Controller(real):
            def __init__(self):
                super().__init__()
                made.append(self)

        pi5_main.signal.signal = lambda *a: None        # main() is not in the main thread
        pi5_main.SensorHub = FakeHub
        pi5_main.PiQuadrupedController = Controller
        thread = threading.Thread(target=pi5_main.main, daemon=True)
        thread.start()
        self.assertTrue(until(lambda: made and made[0].control_loop_t, 10), 'main() started')
        robot = made[0]
        silent = set()

        def reports():
            while ros_ok[0]:
                robot.client_seen_t = time.monotonic()
                for leg in set(range(4)) - silent:
                    ports[leg].rx += b'POS,%d,%.2f,%.2f,%.2f,0,%d,%d,0,0,0\n' % (
                        leg, *robot.stand_pose[:3], robot.homed[leg], pi5_main.EXPECTED_PICO_FW)
                time.sleep(0.1)

        try:
            for leg in range(4):
                ports[leg].rx += b'HOMED,%d\n' % leg
            self.assertTrue(until(lambda: all(robot.homed.values()), 2), 'HOMED handled')
            threading.Thread(target=reports, daemon=True).start()
            time.sleep(0.4)

            robot.standing = robot.walking_enabled = True
            robot.target_direction = 90
            self.assertTrue(until(lambda: robot.last_sent_direction == 90, 3), 'steering arrives')

            FakeHub.fail = True
            time.sleep(0.3)
            self.assertTrue(robot.walking_enabled, 'a brief loop failure does not stop the walk')
            ports[1].rx += b'ABORTED,-15,44,85\n'
            self.assertTrue(until(lambda: not robot.walking_enabled, 0.4),
                            'an abort is answered while the loop is failing')
            time.sleep(0.5)
            robot.standing = robot.walking_enabled = True
            self.assertTrue(until(lambda: not robot.walking_enabled, 2),
                            'the walk stops when the loop keeps failing')
            self.assertTrue(robot.standing)
            FakeHub.fail = False
            time.sleep(0.2)

            robot.walking_enabled = robot.manual_hold = True
            self.assertTrue(until(lambda: not robot.walking_enabled, 5), 'hold stands still')
            robot.motion_until = 0
            robot.manual_hold = False
            self.assertTrue(until(lambda: robot.walk_pending is not None, 3), 'hold release walks')

            robot.walk_pending = None
            time.sleep(0.2)
            robot.standing = robot.walking_enabled = True
            FakeHub.roll = 80.0
            time.sleep(0.5)
            self.assertTrue(robot.walking_enabled, 'a brief lean does not stop the walk')
            self.assertTrue(until(lambda: not robot.walking_enabled, 2), 'fallen over: walk stops')
            robot.motion_until = 0
            self.assertFalse(robot.engage_walking(), 'Go refused while on its side')
            FakeHub.roll = 0.0
            self.assertTrue(until(lambda: not robot.tipped, 1), 'upright again')

            robot.standing = robot.walking_enabled = True
            silent.add(3)
            self.assertTrue(until(lambda: not robot.walking_enabled, 2), 'a silent leg stops the walk')
            silent.discard(3)

            silent.add(2)
            time.sleep(0.15)
            ports[2].rx += b'RUNAWAY,2,knee\n'
            self.assertTrue(until(lambda: not robot.homed[2], 1), 'RUNAWAY un-homes the leg')
        finally:
            FakeHub.fail = False
            ros_ok[0] = False
            thread.join(5)
            pi5_main.PiQuadrupedController = real
        self.assertFalse(thread.is_alive(), 'main() exits')


if __name__ == '__main__':
    unittest.main()
