import math
import time
from collections import deque
from adafruit_bno08x.i2c import BNO08X_I2C

# The report-id constants moved from class attributes (BNO08X.REPORT_*) to
# module-level names (BNO_REPORT_*) across Adafruit library versions. Accept
# either, so which version is installed on the Pi stops mattering -- this was
# a documented 'the robot won't boot' hazard when the names did not line up.
try:
    from adafruit_bno08x import (
        BNO_REPORT_LINEAR_ACCELERATION as _REPORT_LINEAR_ACCEL,
        BNO_REPORT_ROTATION_VECTOR as _REPORT_ROTATION,
    )
except ImportError:  # older layout
    from adafruit_bno08x import BNO08X as _BNO
    _REPORT_LINEAR_ACCEL = _BNO.REPORT_LINEAR_ACCELERATION
    _REPORT_ROTATION = _BNO.REPORT_ROTATION_VECTOR
import busio
from adafruit_blinka.microcontroller.generic_linux.i2c import I2C as BlinkaI2C

# Which way the board is mounted. Everything that uses the tilt -- levelling, the
# ToF terrain map and the compass -- expects
#     RIGHT SIDE DOWN = positive roll,   NOSE UP = positive pitch.
# If bench_imu_signs.py says one of them is backwards, set it to -1.0 HERE and
# nowhere else. Flipping it further along (in attitude_height_offsets, as older
# notes said) would fix the levelling and leave the other two wrong.
ROLL_SIGN = 1.0
PITCH_SIGN = 1.0

# The Adafruit driver keeps returning its last reading when the chip sends
# nothing new, so a chip that has reset or hung looks like a robot that is
# perfectly still. No new orientation report for SILENT_S counts as a failed
# read (they normally come every 50 ms); the reports are then asked for again
# every RESTART_EVERY_S, which is what brings back a chip that lost its settings
# in a power dip.
SILENT_S = 0.3
RESTART_EVERY_S = 3.0


class IMU:
    def __init__(self, sda_pin, scl_pin, bus_id=13, window_size=10):
        """CPython IMU Handler explicitly routing through hardware bus overrides."""
        self.sda_pin = sda_pin
        self.scl_pin = scl_pin
        
        # Route through Blinka Linux I2C bus if a specialized overlay id is assigned
        if bus_id is not None:
            self.i2c = BlinkaI2C(bus_id)
            
            # --- FIX: Inject the missing CircuitPython locking API methods ---
            self.i2c.try_lock = lambda: True
            self.i2c.unlock = lambda: None
            # -----------------------------------------------------------------
        else:
            self.i2c = busio.I2C(scl_pin, sda_pin, frequency=400000)
            
        # 0x4A normally, 0x4B when the board's address pad is set.
        try:
            self.bno = BNO08X_I2C(self.i2c)
        except Exception as first:
            try:
                self.bno = BNO08X_I2C(self.i2c, address=0x4B)
            except Exception:
                raise first

        self.bno.enable_feature(_REPORT_ROTATION)
        try:
            self.bno.enable_feature(_REPORT_LINEAR_ACCEL)
        except Exception as e:      # nothing on the robot needs it
            print(f"[IMU] no linear acceleration reports: {e}")
        self._last_quat = None      # the driver's reading object, see SILENT_S
        self._last_new_t = time.monotonic()
        self._last_restart_t = self._last_new_t

        # Roll/pitch are held as (sin, cos) pairs so the moving average survives
        # the +/-180 wrap; averaging the degree values directly does not.
        self.history_roll = deque(maxlen=window_size)
        self.history_pitch = deque(maxlen=window_size)
        self.history_accel_x = deque(maxlen=window_size)
        self.history_accel_y = deque(maxlen=window_size)
        self.history_accel_z = deque(maxlen=window_size)
        
        self.current_roll = 0.0
        self.current_pitch = 0.0

    @staticmethod
    def _circular_mean(history):
        """Mean of angles stored as (sin, cos) pairs, returned in degrees."""
        sin_sum = sum(v[0] for v in history)
        cos_sum = sum(v[1] for v in history)
        return math.degrees(math.atan2(sin_sum, cos_sum))

    def _quat_to_pitch_roll(self, i, j, k, real):
        """Calculates precise pitch and roll conversions from input quaternion structures."""
        sinr_cosp = 2 * (real * i + j * k)
        cosr_cosp = 1 - 2 * (i * i + j * j)
        roll = math.degrees(math.atan2(sinr_cosp, cosr_cosp))

        sinp = 2 * (real * j - k * i)
        pitch = math.degrees(math.asin(sinp)) if abs(sinp) < 1 else math.degrees(math.copysign(math.pi / 2, sinp))
        return ROLL_SIGN * roll, PITCH_SIGN * pitch

    def _is_silent(self, quat):
        """True when the chip has stopped sending orientation reports. Each
        report the driver parses is a new object, even with equal numbers."""
        now = time.monotonic()
        if quat is not None and quat is not self._last_quat:
            self._last_quat = quat
            self._last_new_t = now
            return False
        if now - self._last_new_t <= SILENT_S:
            return False
        # Averages of old readings must not mix with the next good one.
        self.history_roll.clear()
        self.history_pitch.clear()
        if now - self._last_restart_t >= RESTART_EVERY_S:
            self._last_restart_t = now
            print("[IMU] no new reports from the BNO085, asking for them again")
            self.bno.enable_feature(_REPORT_ROTATION)   # raises if it is not answering
        return True

    def update(self):
        try:
            quat = self.bno.quaternion 
            if self._is_silent(quat) or quat is None:
                return None
            try:
                accel = self.bno.linear_acceleration
            except Exception:
                accel = None
            accel = accel or (0.0, 0.0, 0.0)

            r, p = self._quat_to_pitch_roll(quat[0], quat[1], quat[2], quat[3])
            ax, ay, az = accel

            r_rad, p_rad = math.radians(r), math.radians(p)
            self.history_roll.append((math.sin(r_rad), math.cos(r_rad)))
            self.history_pitch.append((math.sin(p_rad), math.cos(p_rad)))
            self.history_accel_x.append(ax)
            self.history_accel_y.append(ay)
            self.history_accel_z.append(az)

            self.current_roll = self._circular_mean(self.history_roll)
            self.current_pitch = self._circular_mean(self.history_pitch)

            return {
                "roll": self.current_roll,
                "pitch": self.current_pitch,
                "accel": (sum(self.history_accel_x)/len(self.history_accel_x), 
                          sum(self.history_accel_y)/len(self.history_accel_y), 
                          sum(self.history_accel_z)/len(self.history_accel_z))
            }
        except Exception:
            return None
    
    def get_roll(self):
        return self.current_roll

    def get_pitch(self):
        return self.current_pitch

if __name__ == "__main__":
    print("IMU.py standalone import test passed successfully.")