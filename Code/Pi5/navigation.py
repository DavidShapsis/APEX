import math
import threading
import time

import serial
from smbus2 import SMBus

try:
    from compass_cal import DEFAULT_PATH as _CAL_DEFAULT, load_calibration
except ImportError:          # compass_cal.py missing: run on raw readings
    _CAL_DEFAULT, load_calibration = None, None

class GPSReader:
    def __init__(self, uart_path, baudrate=115200):
        """
        :param uart_path: The Linux device path (e.g. /dev/ttyAMA4)
        """
        self.ser = serial.Serial(uart_path, baudrate, timeout=0.1)
        self.lat, self.lon = 0.0, 0.0
        self.has_fix = False
        self.satellites = 0
        # Horizontal dilution of precision from GGA field 8 (lower is better;
        # under ~2 is good). None when the receiver has not reported one.
        self.hdop = None
        self._rx = b''
        # monotonic time of the last GGA that carried a usable position. A GPS
        # that goes silent (unplugged, lost power) leaves has_fix / lat / lon
        # frozen at their last values -- this is how a caller tells the fix is
        # stale rather than current.
        self.fix_t = 0.0

    def update(self):
        """Drains the GPS UART without blocking. True if a fresh position parsed.

        readline() is unusable here: in_waiting > 0 does not mean a whole NMEA
        sentence has arrived, so a partial one blocks for the full timeout inside
        the 100Hz control loop.
        """
        updated = False
        try:
            pending = self.ser.in_waiting
            if pending:
                self._rx += self.ser.read(pending)
        except Exception:
            return False

        while b'\n' in self._rx:
            raw, self._rx = self._rx.split(b'\n', 1)
            line = raw.decode('ascii', errors='replace')
            if 'GGA' not in line:
                continue
            if not self.nmea_checksum_ok(line):
                # A dropped or corrupted byte on the UART can still leave a
                # plausible-looking GGA -- a truncated latitude, or two
                # sentences spliced together. Without the check that parsed
                # as a real position.
                continue
            try:
                parts = line.split(',')
                if len(parts) > 7:
                    # Fix quality (part 6) is read even when lat/lon are blank,
                    # so a lost fix clears the flag instead of leaving it stale.
                    self.has_fix = bool(parts[6]) and int(parts[6]) > 0
                    self.satellites = int(parts[7]) if parts[7] else 0
                    try:
                        self.hdop = float(parts[8]) if len(parts) > 8 and parts[8] else None
                    except ValueError:
                        self.hdop = None

                    # Latitude is part 2 / direction 3, longitude 4 / direction 5
                    if self.has_fix and parts[2] and parts[4]:
                        self.lat = self.convert_to_decimal(parts[2], parts[3])
                        self.lon = self.convert_to_decimal(parts[4], parts[5])
                        self.fix_t = time.monotonic()
                        updated = True
            except Exception:
                pass
        return updated

    @staticmethod
    def nmea_checksum_ok(line):
        """True if `line` is '$<body>*<hh>' and hh is the XOR of every
        character of <body>, as every NMEA 0183 sentence carries. Leading
        noise before the '$' and trailing whitespace are ignored."""
        start = line.find('$')
        star = line.rfind('*')
        if start == -1 or star <= start:
            return False
        given = line[star + 1:star + 3]
        if len(given) != 2:
            return False
        try:
            expected = int(given, 16)
        except ValueError:
            return False
        calc = 0
        for ch in line[start + 1:star]:
            calc ^= ord(ch)
        return calc == expected

    def convert_to_decimal(self, raw_value, direction):
        if not raw_value or not direction:
            return 0.0
        
        # NMEA format is DDMM.MMMMM for Lat and DDDMM.MMMMM for Lon
        # Find the decimal point to separate degrees from minutes
        dot_index = raw_value.find('.')
        if dot_index == -1:
            return 0.0
        
        # The two digits immediately before the decimal are always the start of 'Minutes'
        degrees = float(raw_value[:dot_index-2])
        minutes = float(raw_value[dot_index-2:])
        
        decimal_degrees = degrees + (minutes / 60.0)
        
        # West and South must be negative for Google Maps
        if direction in ['W', 'S']:
            decimal_degrees *= -1
            
        return round(decimal_degrees, 8)

class CompassReader:
    # Status register bits (0x06 on the QMC5883L, 0x09 on the QMC5883P).
    _STATUS_DRDY = 0x01
    _STATUS_OVL = 0x02      # any axis saturated -> the reading is pinned garbage
    _ADDR_L = 0x0D          # QMC5883L
    _ADDR_P = 0x2C          # QMC5883P
    _P_CHIP_ID = 0x80       # QMC5883P register 0x00

    def __init__(self, sda_pin, scl_pin, explicit_bus_id=None, declination_deg=0.0,
                 cal_path="auto"):
        """
        Determines Bus ID with explicit override support for custom Linux I2C buses.

        declination_deg: magnetic declination at the operating area, EAST
        positive. The chip measures magnetic north; GPS waypoint bearings (and
        coordinates copied from Google Maps) are true north. get_heading() adds
        this so everything downstream is in true north. See MAGNETIC_DECLINATION_DEG
        in pi5_main.

        cal_path: hard/soft-iron calibration file written by compass_cal.py.
        "auto" loads compass_cal.json next to this file if it exists (raw
        readings if not); None never applies one (compass_cal.py itself needs
        the raw counts).
        """
        self.cal = None
        if cal_path == "auto":
            cal_path = _CAL_DEFAULT
        if cal_path is not None and load_calibration is not None:
            self.cal = load_calibration(cal_path)
        if explicit_bus_id is not None:
            self.bus_id = explicit_bus_id
        else:
            self.bus_id = 1 if sda_pin == 2 else 0

        self.bus = SMBus(self.bus_id)
        self.declination_deg = declination_deg
        self.configured = False
        # Two different chips are sold as "QMC5883" and both turn up inside
        # GPS modules: the QMC5883L (address 0x0D) and the QMC5883P (address
        # 0x2C, chip ID 0x80 in register 0x00). Their register maps differ, so
        # probe for the P first and fall back to the L.
        self.chip = 'L'
        self.addr = self._ADDR_L
        try:
            if self.bus.read_byte_data(self._ADDR_P, 0x00) == self._P_CHIP_ID:
                self.chip, self.addr = 'P', self._ADDR_P
        except OSError:
            pass
        try:
            if self.chip == 'P':
                self.bus.write_byte_data(self.addr, 0x0B, 0x80)   # soft reset
                time.sleep(0.05)
                # The reset bit does not clear itself: the chip stays in reset
                # and drops every other write until it is cleared. Without
                # this the range and axis-sign writes below were silently lost.
                self.bus.write_byte_data(self.addr, 0x0B, 0x00)
                time.sleep(0.05)
                self.bus.write_byte_data(self.addr, 0x29, 0x06)   # axis sign definition
                # 0x08 = range +/-8 G (3750 counts per gauss)
                self.bus.write_byte_data(self.addr, 0x0B, 0x08)
                # 0x0F = OSR2 1 | OSR1 8 | ODR 200 Hz | continuous
                self.bus.write_byte_data(self.addr, 0x0A, 0x0F)
            else:
                self.bus.write_byte_data(self.addr, 0x0A, 0x80)   # soft reset
                time.sleep(0.01)
                self.bus.write_byte_data(self.addr, 0x0B, 0x01)   # SET/RESET period (recommended)
                # 0x1D = OSR 512 | RNG 8G | ODR 200Hz | continuous
                self.bus.write_byte_data(self.addr, 0x09, 0x1D)
            self.configured = True
        except OSError as e:
            # Raise, don't just print: pi5_main's _bring_up() turns this into
            # Compass FAIL and a 'down' subsystem. Swallowing it reported OK.
            self.bus.close()
            raise OSError(f"compass not found on bus {self.bus_id}") from e

    def get_heading(self, roll_deg=0.0, pitch_deg=0.0):
        """True-north heading in degrees, or None if the read failed or the
        sample is unusable. None (not 0.0) so a wedged bus is distinguishable
        from a genuine due-north reading -- SensorHub holds the last good
        heading across a None, and the control loop stops driving on a run of
        them.

        roll_deg / pitch_deg (from the IMU) tilt-compensate the reading. The
        body pitches and rolls every gait step; without this the heading
        oscillates with the stride. When both are 0 the result is identical to
        the old flat-mount atan2(y, x). Signs are the robot's usual ones: right
        side down is positive roll, nose up is positive pitch (see imu.ROLL_SIGN).
        """
        sample = self._read_xyz()
        if sample is None:
            return None
        x, y, z = sample
        if (x, y, z) in ((0, 0, 0), (-1, -1, -1)):
            # all 0x0000 or all 0xFFFF -> chip not really answering
            return None
        if self.cal is not None:
            # Remove hard-iron offset and soft-iron squash (and apply any axis
            # remap) BEFORE tilt compensation, which assumes a clean field.
            x, y, z = self.cal.apply(x, y, z)

        # Tilt compensation, Honeywell AN3192 form. De-rotates the field into
        # the horizontal plane before the atan2. At roll = pitch = 0 this
        # reduces exactly to atan2(y, x) -- identical to the old flat-mount code.
        roll = math.radians(roll_deg)
        # In the plain-calibration frame (x forward, y LEFT, z UP) a positive
        # rotation about y is nose DOWN, so the robot's pitch changes sign there.
        # In the --auto-mount frame (x forward, y right, z down) it is nose up.
        frd = self.cal is not None and self.cal.frame == "frd"
        pitch = math.radians(pitch_deg if frd else -pitch_deg)
        cr, sr = math.cos(roll), math.sin(roll)
        cp, sp = math.cos(pitch), math.sin(pitch)
        xh = x * cp + y * sr * sp + z * cr * sp
        yh = y * cr - z * sr
        # Calibrations made with --auto-mount are in x forward / y right / z down,
        # where heading is atan2(-y, x). Plain ones keep the original atan2(y, x).
        sgn = -1.0 if frd else 1.0
        heading = math.degrees(math.atan2(sgn * yh, xh))
        return (heading + self.declination_deg + 360.0) % 360.0

    def _read_xyz(self):
        """Raw (x, y, z) counts, or None on an I2C error or an overflowed
        sample. The two chips keep their data and status registers in
        different places; both report overflow in status bit 1."""
        try:
            if self.chip == 'P':
                data = self.bus.read_i2c_block_data(self.addr, 0x01, 6)
                status = self.bus.read_byte_data(self.addr, 0x09)
            else:
                block = self.bus.read_i2c_block_data(self.addr, 0x00, 7)
                data, status = block[:6], block[6]
        except OSError:
            return None
        if status & self._STATUS_OVL:
            return None
        return (self._convert(data[0], data[1]),
                self._convert(data[2], data[3]),
                self._convert(data[4], data[5]))

    def _convert(self, lsb, msb):
        val = lsb | (msb << 8)
        return val if val < 32768 else val - 65536

class Navigator:
    """Waypoint follower. The list can be replaced at runtime from the
    dashboard, so every access is under a lock -- the control loop reads it at
    ~100 Hz while a ROS executor thread may be rewriting it."""

    # How close counts as "arrived", meters.
    ARRIVE_RADIUS_M = 4.0

    def __init__(self, waypoints=None):
        self._lock = threading.Lock()
        self.waypoints = list(waypoints or [])
        self.wp_idx = 0

    # -- runtime editing --------------------------------------------------

    def set_waypoints(self, waypoints):
        """Replace the whole route and restart it. Returns the accepted list.

        Rejects anything outside real lat/lon range rather than trusting the
        dashboard: a bad pair here becomes a confident bearing to nowhere.
        """
        clean = []
        for pair in waypoints or []:
            try:
                lat, lon = float(pair[0]), float(pair[1])
            except (TypeError, ValueError, IndexError):
                continue
            if -90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0:
                clean.append((lat, lon))
        with self._lock:
            self.waypoints = clean
            self.wp_idx = 0
        return clean

    def get_waypoints(self):
        with self._lock:
            return list(self.waypoints)

    def reset_progress(self):
        """Rewind to the first waypoint without changing the list. Used by the
        dashboard's Start and Stop so a route can be replayed from the top."""
        with self._lock:
            self.wp_idx = 0

    def progress(self):
        """(index of the waypoint being driven to, total). index == total means
        the route is finished."""
        with self._lock:
            return min(self.wp_idx, len(self.waypoints)), len(self.waypoints)

    @property
    def mission_complete(self):
        """True when there is nothing left to drive to -- either the route ran
        out or none was ever set. The caller must stop; see pi5_main."""
        with self._lock:
            return self.wp_idx >= len(self.waypoints)

    # -- guidance ---------------------------------------------------------

    def distance_to_active(self, curr_lat, curr_lon):
        """Meters to the waypoint currently being driven to, or None when there
        is none. Read-only, for display: unlike calculate_nav it never advances
        the route, so it is safe to call in manual mode too."""
        with self._lock:
            if self.wp_idx >= len(self.waypoints):
                return None
            target_lat, target_lon = self.waypoints[self.wp_idx]
        rad_lat1, rad_lat2 = math.radians(curr_lat), math.radians(target_lat)
        d_lon = math.radians(target_lon - curr_lon)
        acos_arg = (math.sin(rad_lat1) * math.sin(rad_lat2)
                    + math.cos(rad_lat1) * math.cos(rad_lat2) * math.cos(d_lon))
        return math.acos(max(-1.0, min(1.0, acos_arg))) * 6371000

    def calculate_nav(self, curr_lat, curr_lon, curr_head):
        """Bearing error and distance to the active waypoint, or None once the
        route is finished. None means STOP, not "carry on as you were" -- see
        the mission-end handling in pi5_main's control loop."""
        with self._lock:
            if self.wp_idx >= len(self.waypoints):
                return None
            target_lat, target_lon = self.waypoints[self.wp_idx]

        rad_lat1, rad_lat2 = math.radians(curr_lat), math.radians(target_lat)
        d_lon = math.radians(target_lon - curr_lon)
        y = math.sin(d_lon) * math.cos(rad_lat2)
        x = math.cos(rad_lat1) * math.sin(rad_lat2) - math.sin(rad_lat1) * math.cos(rad_lat2) * math.cos(d_lon)
        target_bearing = (math.degrees(math.atan2(y, x)) + 360) % 360

        turn_error = target_bearing - curr_head
        if turn_error > 180:
            turn_error -= 360
        if turn_error < -180:
            turn_error += 360

        acos_arg = (math.sin(rad_lat1)*math.sin(rad_lat2) + math.cos(rad_lat1)*math.cos(rad_lat2) * math.cos(d_lon))
        dist = math.acos(max(-1.0, min(1.0, acos_arg))) * 6371000
        if dist < self.ARRIVE_RADIUS_M:
            with self._lock:
                self.wp_idx += 1
        return {"turn": turn_error, "dist": dist}