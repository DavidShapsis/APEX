#!/usr/bin/env python3
"""APEX deep diagnostic: a menu-driven terminal tool for checking the robot's hardware.

Run it by hand on the Pi (or inside the ROS container, which has the same buses):

    python3 apex_diag.py            interactive menu
    python3 apex_diag.py --all      run every non-interactive check, print a report
    python3 apex_diag.py --check 3 4 6    run only those numbers
    python3 apex_diag.py --list     list the checks

The summary table is always at the top. Type a check's number to run it and see its
full detail underneath. Type `a` to run everything, `v 5` to view a stored detail
again, `s` to save a full text report, `h` for help, `q` to quit.

Safety:
  * It never sends anything to the leg Picos and never moves a motor. The Pico check
    only listens.
  * Most checks need exclusive use of a bus, serial port or camera. If pi5_main.py is
    running it owns them, so those checks are skipped unless you pass --force (which
    can disturb a running robot, so do not use it with the legs powered).
  * Stdlib only. Each check imports its own library and reports a clear FAIL if it is
    missing, so the tool still starts on a bare Python.
"""
import argparse
import asyncio
import datetime
import glob
import importlib.util
import json
import math
import os
import platform
import re
import shutil
import socket
import statistics
import subprocess
import sys
import time
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import link_frame  # noqa: E402


def _load_env_file(path):
    """Same rule as pi5_main.py: KEY=VALUE lines, variables already set win."""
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


_load_env_file(os.path.join(HERE, '.env'))

# ---------------------------------------------------------------------------
# Hardware map. Keep in step with main() in pi5_main.py.
# ---------------------------------------------------------------------------
IMU_BUS = 0                      # BNO085, header pins 27/28
COMPASS_BUS = 3                  # QMC5883 inside the GPS module, pins 15/16
POWER_BUS = 3                    # INA226 on the 5 V rail, shares the compass bus
POWER_ADDR = 0x40
OLED_BUS = 1                     # SH1106 status panel on I2C1
GPS_PORT = '/dev/ttyUSB0'
GPS_BAUD = 115200
PICO_PORTS = ['/dev/ttyAMA0', '/dev/ttyAMA2', '/dev/ttyAMA3', '/dev/ttyAMA4']
PICO_BAUD = 115200
DASHBOARD_URL = 'http://127.0.0.1:5000'
PACK_LOW_V = 10.5                # PACK_LOW_MV in pi5_main.py
PACK_CUTOFF_V = 9.9              # PACK_CUTOFF_MV in pi5_main.py
RAIL_MIN_V, RAIL_WARN_V, RAIL_MAX_V = 4.5, 4.75, 5.5
OUT_DIR = os.path.join(HERE, 'diag_out')

LEG_NAMES = {0: 'FL', 1: 'FR', 2: 'RR', 3: 'RL'}


def _expected_pico_fw():
    """EXPECTED_PICO_FW read from pi5_main.py's source (importing it would need ROS)."""
    try:
        with open(os.path.join(HERE, 'pi5_main.py'), encoding='utf-8', errors='ignore') as f:
            m = re.search(r'^EXPECTED_PICO_FW\s*=\s*(\d+)', f.read(), re.M)
        if m:
            return int(m.group(1))
    except OSError:
        pass
    return None


EXPECTED_PICO_FW = _expected_pico_fw()

# ---------------------------------------------------------------------------
# Results, colors
# ---------------------------------------------------------------------------
PASS, WARN, FAIL, SKIP, NONE = 'PASS', 'WARN', 'FAIL', 'SKIP', '--'
_RANK = {PASS: 0, NONE: 0, SKIP: 1, WARN: 2, FAIL: 3}
USE_COLOR = sys.stdout.isatty()
_CODES = {PASS: '32', WARN: '33', FAIL: '31', SKIP: '36', NONE: '90'}


def paint(text, code):
    return f"\033[{code}m{text}\033[0m" if USE_COLOR else text


def status_text(status, width=4):
    return paint(f"{status:<{width}}", _CODES.get(status, '0'))


class Result:
    def __init__(self, status, summary, details=None):
        self.status = status
        self.summary = summary
        self.details = list(details or [])
        self.when = time.time()


def worst(statuses):
    return max(statuses, key=lambda s: _RANK[s], default=PASS)


class Skip(Exception):
    """Raised inside a check to report SKIP with a reason."""


class Abort(Exception):
    """Raised inside a check to report FAIL with a reason."""


# ---------------------------------------------------------------------------
# Shared helpers
# ---------------------------------------------------------------------------
def fmt(v, places=2, unit=''):
    if v is None or (isinstance(v, float) and not math.isfinite(v)):
        return 'n/a'
    return f"{v:.{places}f}{unit}"


def mean(xs):
    return sum(xs) / len(xs) if xs else float('nan')


def stdev(xs):
    return statistics.pstdev(xs) if len(xs) > 1 else 0.0


def run_cmd(cmd, timeout=4):
    try:
        p = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout)
        return p.returncode, (p.stdout or '') + (p.stderr or '')
    except (OSError, subprocess.SubprocessError) as e:
        return -1, str(e)


def have_module(name):
    try:
        return importlib.util.find_spec(name) is not None
    except (ImportError, ValueError):
        return False


def need_module(name, pip=None):
    if not have_module(name):
        raise Abort(f"python module '{name}' is not installed (pip install {pip or name})")


def find_processes(needle):
    """PIDs of processes whose command line contains `needle` (never this one)."""
    pids = []
    me = os.getpid()
    for path in glob.glob('/proc/[0-9]*/cmdline'):
        try:
            pid = int(path.split('/')[2])
            if pid == me:
                continue
            with open(path, 'rb') as f:
                cmd = f.read().replace(b'\0', b' ').decode('utf-8', 'ignore')
        except (OSError, ValueError):
            continue
        if needle in cmd and 'apex_diag' not in cmd:
            pids.append(pid)
    return pids


def dashboard_state(timeout=1.5):
    """The robot's /api/state JSON, or None if the dashboard is not answering.
    Note: asking counts as a client heartbeat, which is harmless."""
    try:
        with urllib.request.urlopen(DASHBOARD_URL + '/api/state', timeout=timeout) as r:
            return json.loads(r.read().decode('utf-8', 'ignore'))
    except Exception:
        return None


_robot_cache = {'t': -100.0, 'v': False}


def robot_running():
    now = time.monotonic()
    if now - _robot_cache['t'] > 3.0:
        _robot_cache['v'] = bool(find_processes('pi5_main.py')) or dashboard_state(0.6) is not None
        _robot_cache['t'] = now
    return _robot_cache['v']


FORCE = False


def need_exclusive(what):
    if robot_running() and not FORCE:
        raise Skip(f"pi5_main.py is running and owns the {what}. Stop it first "
                   "(or run with --force, which can disturb the robot).")


def wait_enter(prompt):
    try:
        return input(prompt)
    except EOFError:
        raise Skip("needs a keyboard (interactive check)")


def sample(read, secs, idle=0.002):
    """Poll `read()` for `secs`, keeping every NEW value. Returns [(t, value)]."""
    out, last = [], None
    t0 = time.monotonic()
    while time.monotonic() - t0 < secs:
        try:
            v = read()
        except (OSError, RuntimeError, ValueError, TypeError, KeyError, IndexError):
            v = None
        if v is not None and v != last:
            out.append((time.monotonic() - t0, v))
            last = v
        time.sleep(idle)
    return out


# ---------------------------------------------------------------------------
# 1. System
# ---------------------------------------------------------------------------
THROTTLE_NOW = {0: 'under-voltage', 1: 'frequency capped', 2: 'throttled', 3: 'soft temp limit'}
THROTTLE_PAST = {16: 'under-voltage', 17: 'frequency capped', 18: 'throttled', 19: 'soft temp limit'}


def _read_throttled():
    rc, out = run_cmd(['vcgencmd', 'get_throttled'], 2)
    if rc == 0 and '=' in out:
        try:
            return int(out.strip().split('=', 1)[1], 16)
        except ValueError:
            pass
    for p in ('/sys/devices/platform/soc/soc:firmware/get_throttled',):
        try:
            with open(p) as f:
                return int(f.read().strip(), 16)
        except (OSError, ValueError):
            continue
    return None


def check_system():
    d, st = [], []
    try:
        with open('/proc/device-tree/model', 'rb') as f:
            model = f.read().decode('utf-8', 'ignore').strip('\0')
    except OSError:
        model = platform.machine()
    d.append(f"Model          {model}")
    d.append(f"OS / kernel    {platform.system()} {platform.release()}  python {platform.python_version()}")
    try:
        with open('/proc/uptime') as f:
            up = float(f.read().split()[0])
        d.append(f"Uptime         {int(up // 3600)} h {int(up % 3600 // 60)} min")
    except OSError:
        pass
    temp = None
    try:
        with open('/sys/class/thermal/thermal_zone0/temp') as f:
            temp = int(f.read().strip()) / 1000.0
    except (OSError, ValueError):
        pass
    if temp is None:
        d.append("CPU temp       not readable")
        st.append(WARN)
    else:
        s = FAIL if temp >= 80 else WARN if temp >= 70 else PASS
        st.append(s)
        d.append(f"CPU temp       {temp:.1f} C  [{s}]  (warn 70, fail 80; the Pi throttles near 80-85)")
    thr = _read_throttled()
    thr_txt = 'no throttling'
    if thr is None:
        d.append("Throttle flags not readable (no vcgencmd / firmware sysfs here)")
        thr_txt = 'throttle flags unreadable'
    else:
        now = [n for b, n in THROTTLE_NOW.items() if thr & (1 << b)]
        past = [n for b, n in THROTTLE_PAST.items() if thr & (1 << b)]
        d.append(f"Throttle flags 0x{thr:X}  now: {', '.join(now) or 'none'}  since boot: {', '.join(past) or 'none'}")
        if now:
            st.append(FAIL)
            thr_txt = 'THROTTLED NOW: ' + ', '.join(now)
        elif past:
            st.append(WARN)
            thr_txt = 'since boot: ' + ', '.join(past)
        if 'under-voltage' in now + past:
            d.append("  Under-voltage means the 5 V supply sagged. Check the regulator and wiring.")
    try:
        mem = {}
        with open('/proc/meminfo') as f:
            for line in f:
                k, v = line.split(':')
                mem[k] = int(v.split()[0])
        used = (mem['MemTotal'] - mem['MemAvailable']) / 1048576
        tot = mem['MemTotal'] / 1048576
        s = WARN if used / tot > 0.9 else PASS
        st.append(s)
        d.append(f"Memory         {used:.1f} / {tot:.1f} GB used  [{s}]")
    except (OSError, KeyError, ValueError):
        pass
    try:
        du = shutil.disk_usage('/')
        pct = du.used / du.total * 100
        s = FAIL if pct > 95 else WARN if pct > 85 else PASS
        st.append(s)
        d.append(f"Disk /         {du.used / 1e9:.1f} / {du.total / 1e9:.1f} GB ({pct:.0f}%)  [{s}]")
    except OSError:
        pass
    try:
        l1, l5, l15 = os.getloadavg()
        d.append(f"Load average   {l1:.2f} {l5:.2f} {l15:.2f}  ({os.cpu_count()} cores)")
    except (OSError, AttributeError):
        pass
    summary = f"CPU {fmt(temp, 1, ' C')}, {thr_txt}"
    return Result(worst(st), summary, d)


# ---------------------------------------------------------------------------
# 2. I2C buses
# ---------------------------------------------------------------------------
I2C_EXPECTED = [
    # (bus, [addresses], name, required)
    (IMU_BUS, [0x4A, 0x4B], 'BNO085 IMU', True),
    (COMPASS_BUS, [0x0D, 0x2C], 'QMC5883 compass (L=0x0D, P=0x2C)', True),
    (POWER_BUS, [POWER_ADDR], 'INA226 power monitor', True),
    (OLED_BUS, [0x3C, 0x3D], 'SH1106 status OLED', False),
]


def _probe(bus, addr):
    from smbus2 import SMBus
    try:
        with SMBus(bus) as b:
            b.read_byte(addr)
        return True
    except OSError:
        return False


def check_i2c():
    need_exclusive('I2C buses')
    need_module('smbus2')
    buses = sorted(glob.glob('/dev/i2c-*'))
    d = [f"I2C device nodes: {', '.join(os.path.basename(b) for b in buses) or 'none'}"]
    st, missing = [], []
    for bus, addrs, name, required in I2C_EXPECTED:
        node = f'/dev/i2c-{bus}'
        if not os.path.exists(node):
            d.append(f"  bus {bus}  {name:<36} NO BUS ({node} missing; check dtparam / dtoverlay)")
            st.append(FAIL if required else WARN)
            missing.append(name)
            continue
        found = [a for a in addrs if _probe(bus, a)]
        if found:
            d.append(f"  bus {bus}  {name:<36} found at {', '.join(f'0x{a:02X}' for a in found)}")
            st.append(PASS)
        else:
            d.append(f"  bus {bus}  {name:<36} NOT FOUND (tried {', '.join(f'0x{a:02X}' for a in addrs)})")
            st.append(FAIL if required else WARN)
            missing.append(name)
    if shutil.which('i2cdetect'):
        for bus in sorted({b for b, _, _, _ in I2C_EXPECTED if os.path.exists(f'/dev/i2c-{b}')}):
            rc, out = run_cmd(['i2cdetect', '-y', '-r', str(bus)], 6)
            d.append('')
            d.append(f"i2cdetect -y -r {bus}:")
            d.extend('  ' + ln for ln in out.rstrip().splitlines())
    else:
        d.append('(i2cdetect not installed: sudo apt install i2c-tools for the full address grid)')
    summary = 'all expected devices answer' if not missing else 'missing: ' + ', '.join(missing)
    return Result(worst(st), summary, d)


# ---------------------------------------------------------------------------
# 3-6. BNO085 IMU (one shared session)
# ---------------------------------------------------------------------------
_bno = {'obj': None, 'enabled': set()}
BNO_FEATURES = {
    'accel': 'BNO_REPORT_ACCELEROMETER',
    'gyro': 'BNO_REPORT_GYROSCOPE',
    'mag': 'BNO_REPORT_MAGNETOMETER',
    'rot': 'BNO_REPORT_ROTATION_VECTOR',
    'lin': 'BNO_REPORT_LINEAR_ACCELERATION',
}


def get_bno(*features):
    """Open the BNO085 once and enable the requested reports."""
    need_exclusive('IMU bus')
    need_module('adafruit_bno08x', 'adafruit-circuitpython-bno08x')
    need_module('adafruit_blinka', 'adafruit-blinka')
    import adafruit_bno08x as lib
    if _bno['obj'] is None:
        from adafruit_bno08x.i2c import BNO08X_I2C
        from adafruit_blinka.microcontroller.generic_linux.i2c import I2C as BlinkaI2C
        if not os.path.exists(f'/dev/i2c-{IMU_BUS}'):
            raise Abort(f"/dev/i2c-{IMU_BUS} does not exist (enable it with dtparam=i2c0=on)")
        i2c = BlinkaI2C(IMU_BUS)
        i2c.try_lock = lambda: True       # same shim imu.py uses
        i2c.unlock = lambda: None
        last = None
        for addr in (0x4A, 0x4B):
            try:
                _bno['obj'] = BNO08X_I2C(i2c, address=addr)
                _bno['addr'] = addr
                break
            except Exception as e:
                last = e
        if _bno['obj'] is None:
            raise Abort(f"BNO085 did not answer on bus {IMU_BUS} at 0x4A or 0x4B: {last}")
    bno = _bno['obj']
    for f in features:
        if f in _bno['enabled']:
            continue
        const = getattr(lib, BNO_FEATURES[f], None)
        if const is None:
            raise Abort(f"adafruit_bno08x has no {BNO_FEATURES[f]} (library too old)")
        try:
            bno.enable_feature(const)
        except Exception as e:
            raise Abort(f"could not enable the {f} report: {e}")
        _bno['enabled'].add(f)
        time.sleep(0.05)
    return bno


def _quat_rpy(q):
    i, j, k, real = q
    roll = math.degrees(math.atan2(2 * (real * i + j * k), 1 - 2 * (i * i + j * j)))
    sinp = 2 * (real * j - k * i)
    pitch = math.degrees(math.asin(max(-1.0, min(1.0, sinp))))
    yaw = math.degrees(math.atan2(2 * (real * k + i * j), 1 - 2 * (j * j + k * k)))
    return roll, pitch, yaw


ACC_TXT = {0: 'unreliable', 1: 'low', 2: 'medium', 3: 'high'}


def _bno_accuracy(bno):
    try:
        return int(bno.calibration_status)
    except Exception:
        return None


def _rate_line(label, n, secs):
    return f"{label:<15}{n} samples in {secs:.1f} s = {n / secs:.0f} Hz"


def check_imu():
    bno = get_bno('rot', 'lin')
    secs = 2.5
    rot = sample(lambda: bno.quaternion, secs)
    lin = sample(lambda: bno.linear_acceleration, 0.5)
    d = [f"BNO085 answers on bus {IMU_BUS} at 0x{_bno.get('addr', 0):02X}"]
    if not rot:
        return Result(FAIL, "chip opened but no orientation reports arrived", d + [
            "No rotation-vector reports in 2.5 s. Check power, the reset/INT wiring and I2C pull-ups."])
    rpy = [_quat_rpy(v) for _, v in rot]
    rolls, pitches, yaws = [r[0] for r in rpy], [r[1] for r in rpy], [r[2] for r in rpy]
    d.append(_rate_line('Orientation', len(rot), secs))
    d.append(f"Roll   {fmt(mean(rolls), 1, ' deg')}   noise (std) {fmt(stdev(rolls), 2, ' deg')}")
    d.append(f"Pitch  {fmt(mean(pitches), 1, ' deg')}   noise (std) {fmt(stdev(pitches), 2, ' deg')}")
    d.append(f"Yaw    {fmt(mean(yaws), 1, ' deg')}   noise (std) {fmt(stdev(yaws), 2, ' deg')}")
    acc = _bno_accuracy(bno)
    d.append(f"Calibration    {ACC_TXT.get(acc, 'unknown')} ({acc})")
    d.append(f"Linear accel   {len(lin)} samples in 0.5 s")
    d.append("Roll/pitch signs matter: use the tilt sign test (menu) to confirm right-side-down is + roll and nose-up is + pitch.")
    st = PASS
    notes = []
    rate = len(rot) / secs
    if rate < 20:
        st = WARN
        notes.append(f"low report rate {rate:.0f} Hz")
    if max(stdev(rolls), stdev(pitches)) > 1.0:
        st = WARN
        notes.append("orientation is noisy (is the robot being moved?)")
    summary = f"roll {fmt(mean(rolls), 1)} pitch {fmt(mean(pitches), 1)} deg, {rate:.0f} Hz"
    if notes:
        summary += ' (' + '; '.join(notes) + ')'
    return Result(st, summary, d)


def check_accel():
    bno = get_bno('accel')
    secs = 2.5
    data = sample(lambda: bno.acceleration, secs)
    if not data:
        raise Abort("no accelerometer reports in 2.5 s")
    xs, ys, zs = ([v[i] for _, v in data] for i in range(3))
    mx, my, mz = mean(xs), mean(ys), mean(zs)
    mag = math.sqrt(mx * mx + my * my + mz * mz)
    noise = max(stdev(xs), stdev(ys), stdev(zs))
    dom = max((abs(mx), 'X'), (abs(my), 'Y'), (abs(mz), 'Z'))[1]
    d = [_rate_line('Accelerometer', len(data), secs),
         f"Mean   x {fmt(mx)}  y {fmt(my)}  z {fmt(mz)} m/s^2",
         f"Noise  x {fmt(stdev(xs), 3)}  y {fmt(stdev(ys), 3)}  z {fmt(stdev(zs), 3)} m/s^2 (std)",
         f"|g|    {fmt(mag)} m/s^2  (expected 9.81 at rest)",
         f"Gravity is mostly on the {dom} axis"]
    err = abs(mag - 9.81)
    st = PASS if err < 0.6 else WARN if err < 1.2 else FAIL
    if noise > 0.3:
        st = worst([st, WARN])
        d.append("High noise: the robot may be moving or vibrating. Re-run with it still.")
    if st != PASS:
        d.append("A gravity magnitude far from 9.81 points at a scaling or sensor fault, or the robot is accelerating.")
    return Result(st, f"|g| {fmt(mag)} m/s^2, noise {fmt(noise, 3)}, gravity on {dom}", d)


def check_gyro():
    bno = get_bno('gyro')
    secs = 3.0
    data = sample(lambda: bno.gyro, secs)
    if not data:
        raise Abort("no gyroscope reports in 3 s")
    cols = [[math.degrees(v[i]) for _, v in data] for i in range(3)]
    means = [mean(c) for c in cols]
    stds = [stdev(c) for c in cols]
    d = [_rate_line('Gyroscope', len(data), secs),
         "Rest bias (mean, deg/s)  x {}  y {}  z {}".format(*(fmt(m, 3) for m in means)),
         "Noise (std, deg/s)       x {}  y {}  z {}".format(*(fmt(s, 3) for s in stds)),
         "Keep the robot completely still for this check."]
    big = max(abs(m) for m in means)
    st = PASS if big < 1.5 else WARN if big < 5 else FAIL
    if st != PASS:
        d.append("A large rest bias means the robot was moving, or the gyro is not calibrated. Re-run still.")
    return Result(st, f"rest bias {fmt(big, 2)} deg/s max, rate {len(data) / secs:.0f} Hz", d)


def check_mag():
    bno = get_bno('mag')
    secs = 2.5
    data = sample(lambda: bno.magnetic, secs)
    if not data:
        raise Abort("no magnetometer reports in 2.5 s")
    cols = [[v[i] for _, v in data] for i in range(3)]
    m = [mean(c) for c in cols]
    mag = math.sqrt(sum(x * x for x in m))
    acc = _bno_accuracy(bno)
    d = [_rate_line('Magnetometer', len(data), secs),
         "Mean   x {}  y {}  z {} uT".format(*(fmt(x, 1) for x in m)),
         f"|B|    {fmt(mag, 1)} uT  (Earth's field is about 25 to 65 uT)",
         "Noise  x {}  y {}  z {} uT (std)".format(*(fmt(stdev(c), 2) for c in cols)),
         f"Calibration {ACC_TXT.get(acc, 'unknown')} ({acc})"]
    st = PASS if 20 <= mag <= 70 else WARN if 10 <= mag <= 100 else FAIL
    if st != PASS:
        d.append("Field strength outside Earth's range: magnets, motors or steel nearby are disturbing it.")
    if acc is not None and acc <= 1 and st == PASS:
        st = WARN
        d.append("Magnetometer calibration is low. Wave the IMU in a figure 8 and re-run.")
    return Result(st, f"|B| {fmt(mag, 1)} uT, calibration {ACC_TXT.get(acc, '?')}", d)


def check_tilt_signs():
    bno = get_bno('rot')

    def now():
        vals = []
        t0 = time.monotonic()
        while time.monotonic() - t0 < 0.8:
            try:
                q = bno.quaternion
                if q is not None:
                    vals.append(_quat_rpy(q))
            except Exception:
                pass
            time.sleep(0.01)
        if not vals:
            raise Abort("no orientation reports")
        return (mean([v[0] for v in vals]), mean([v[1] for v in vals]))

    print("\nTilt sign test. Hold the robot (legs unpowered).")
    wait_enter("1) Hold it LEVEL, then press Enter: ")
    r0, p0 = now()
    wait_enter("2) Tilt the NOSE UP about 20 degrees, hold, press Enter: ")
    r1, p1 = now()
    wait_enter("3) Level again, then tilt the RIGHT side DOWN about 20 degrees, hold, press Enter: ")
    r2, p2 = now()
    dp, dr = p1 - p0, r2 - r0
    d = [f"Level       roll {fmt(r0, 1)}  pitch {fmt(p0, 1)}",
         f"Nose up     roll {fmt(r1, 1)}  pitch {fmt(p1, 1)}   (pitch change {dp:+.1f})",
         f"Right down  roll {fmt(r2, 1)}  pitch {fmt(p2, 1)}   (roll change {dr:+.1f})",
         "Expected by the stabilizer: nose up gives + pitch, right side down gives + roll."]
    pitch_ok, roll_ok = dp > 8, dr > 8
    pitch_flip, roll_flip = dp < -8, dr < -8
    d.append(f"Pitch sign: {'correct' if pitch_ok else 'REVERSED' if pitch_flip else 'unclear (tilt more)'}")
    d.append(f"Roll sign:  {'correct' if roll_ok else 'REVERSED' if roll_flip else 'unclear (tilt more)'}")
    if pitch_ok and roll_ok:
        return Result(PASS, "pitch and roll signs are correct", d)
    if pitch_flip or roll_flip:
        d.append("Fix: change ROLL_SIGN / PITCH_SIGN in imu.py, then check with bench_imu_signs.py. "
                 "This test reads the raw chip and ignores those two settings.")
        return Result(FAIL, "a sign is reversed: stabilization would push the wrong way "
                            "(unless imu.py already corrects it)", d)
    return Result(WARN, "tilt was too small to tell; repeat with about 20 degrees", d)


# ---------------------------------------------------------------------------
# 7-8. Compass
# ---------------------------------------------------------------------------
_compass = {'obj': None}


def get_compass():
    need_exclusive('compass I2C bus')
    need_module('smbus2')
    if _compass['obj'] is None:
        try:
            from navigation import CompassReader
        except Exception as e:
            raise Abort(f"cannot import navigation.CompassReader: {e}")
        try:
            _compass['obj'] = CompassReader(None, None, explicit_bus_id=COMPASS_BUS)
        except Exception as e:
            raise Abort(f"compass init failed on bus {COMPASS_BUS}: {e}")
    return _compass['obj']


def _ut(c, counts):
    per_gauss = 3750.0 if c.chip == 'P' else 12000.0
    return counts / per_gauss * 100.0


def check_compass():
    c = get_compass()
    secs, good, bad = 2.5, [], 0
    t0 = time.monotonic()
    while time.monotonic() - t0 < secs:
        v = c._read_xyz()
        if v is None:
            bad += 1
        else:
            good.append(v)
        time.sleep(0.01)
    if not good:
        raise Abort(f"QMC5883{c.chip} at 0x{c.addr:02X}: no valid samples ({bad} failed or overflowed reads)")
    cols = [[v[i] for v in good] for i in range(3)]
    m = [mean(x) for x in cols]
    mag = _ut(c, math.sqrt(sum(x * x for x in m)))
    try:
        heading = c.get_heading(0.0, 0.0)
    except Exception:
        heading = None
    d = [f"Chip QMC5883{c.chip} at 0x{c.addr:02X} on bus {c.bus_id}",
         _rate_line('Samples', len(good), secs) + f"  ({bad} bad/overflow)",
         "Mean (raw counts)  x {}  y {}  z {}".format(*(fmt(x, 0) for x in m)),
         "Noise (counts, std)  x {}  y {}  z {}".format(*(fmt(stdev(x), 1) for x in cols)),
         f"|B| about {fmt(mag, 1)} uT (assumes the 8 gauss range the driver configures)",
         f"Heading (level, true north with declination) {fmt(heading, 1, ' deg')}"]
    st = PASS if 20 <= mag <= 70 else WARN if 10 <= mag <= 100 else FAIL
    if st != PASS:
        d.append("Field strength outside Earth's range: motors, magnets or steel near the GPS mast.")
    if bad > len(good) * 0.2:
        st = worst([st, WARN])
        d.append("Many failed reads: check the bus, shared-bus noise or the module's pull-ups.")
    return Result(st, f"QMC5883{c.chip}, |B| {fmt(mag, 1)} uT, heading {fmt(heading, 0, ' deg')}", d)


def check_compass_spin():
    c = get_compass()
    print("\nCompass rotation test. Slowly turn the robot through one full circle")
    print("(about 15 seconds, keep it roughly level).")
    wait_enter("Press Enter, then start turning: ")
    pts, t0 = [], time.monotonic()
    while time.monotonic() - t0 < 15:
        v = c._read_xyz()
        if v:
            pts.append(v)
        left = 15 - (time.monotonic() - t0)
        print(f"\r  {left:4.1f} s left, {len(pts)} samples ", end='', flush=True)
        time.sleep(0.02)
    print()
    if len(pts) < 50:
        raise Abort("too few valid samples")
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    rx, ry = max(xs) - min(xs), max(ys) - min(ys)
    cx, cy = (max(xs) + min(xs)) / 2, (max(ys) + min(ys)) / 2
    bins = {int(((math.degrees(math.atan2(y - cy, x - cx)) + 360) % 360) // 30) for x, y in pts}
    ratio = min(rx, ry) / max(rx, ry) if max(rx, ry) else 0
    d = [f"{len(pts)} samples",
         f"X range {rx:.0f} counts, Y range {ry:.0f} counts, ratio {ratio:.2f} (1.00 is a perfect circle)",
         f"Hard-iron offset (counts)  x {cx:.0f}  y {cy:.0f}",
         f"Heading coverage {len(bins)} of 12 sectors",
         "A big offset or a low ratio means interference near the sensor. Run compass_cal.py "
         "to save a correction; CompassReader applies it automatically (these numbers are raw)."]
    if len(bins) < 10:
        return Result(WARN, f"only {len(bins)}/12 sectors covered; turn through a full circle", d)
    st = PASS if ratio > 0.8 else WARN if ratio > 0.6 else FAIL
    off = math.hypot(cx, cy) / max(rx, ry, 1)
    if off > 0.25 and st == PASS:
        st = WARN
    return Result(st, f"circle ratio {ratio:.2f}, offset {off * 100:.0f}% of range", d)


# ---------------------------------------------------------------------------
# 9. GPS
# ---------------------------------------------------------------------------
def nmea_ok(line):
    s, e = line.find('$'), line.rfind('*')
    if s == -1 or e <= s or len(line[e + 1:e + 3]) != 2:
        return False
    try:
        want = int(line[e + 1:e + 3], 16)
    except ValueError:
        return False
    c = 0
    for ch in line[s + 1:e]:
        c ^= ord(ch)
    return c == want


def _ddmm(raw, hemi):
    if not raw:
        return None
    try:
        dot = raw.index('.')
        deg = float(raw[:dot - 2])
        v = deg + float(raw[dot - 2:]) / 60.0
        return -v if hemi in ('S', 'W') else v
    except ValueError:
        return None


def _gps_listen(port, baud, secs):
    import serial
    ser = serial.Serial(port, baud, timeout=0.1)
    raw = b''
    t0 = time.monotonic()
    try:
        ser.reset_input_buffer()
        while time.monotonic() - t0 < secs:
            raw += ser.read(512)
    finally:
        ser.close()
    return raw, time.monotonic() - t0


def check_gps():
    need_exclusive('GPS serial port')
    need_module('serial', 'pyserial')
    if not os.path.exists(GPS_PORT):
        raise Abort(f"{GPS_PORT} does not exist (is the GPS plugged in? ls /dev/ttyUSB*)")
    best = None
    tried = []
    for baud in (GPS_BAUD, 9600, 38400):
        try:
            raw, el = _gps_listen(GPS_PORT, baud, 4.0 if baud == GPS_BAUD else 2.5)
        except Exception as e:
            raise Abort(f"cannot open {GPS_PORT}: {e}")
        lines = [ln.decode('ascii', 'ignore').strip() for ln in raw.split(b'\n')]
        good = [ln for ln in lines if ln.startswith('$') and nmea_ok(ln)]
        tried.append((baud, len(raw), len(good)))
        if good:
            best = (baud, raw, el, lines, good)
            break
    d = ["Listened at: " + ', '.join(f"{b} baud ({n} bytes, {g} valid sentences)" for b, n, g in tried)]
    if best is None:
        if all(n == 0 for _, n, _ in tried):
            return Result(FAIL, f"{GPS_PORT} opened but sent no bytes", d + [
                "No data at any baud rate. Check power to the module, TX/RX wiring and the USB cable."])
        return Result(FAIL, "bytes arrive but no valid NMEA sentences", d + [
            "Check the baud rate and the wiring (noise or swapped lines produce garbage)."])
    baud, raw, el, lines, good = best
    bad = len([ln for ln in lines if ln.startswith('$') and not nmea_ok(ln)])
    types, info, in_view = {}, {}, {}
    for ln in good:
        body = ln[1:ln.rfind('*')]
        f = body.split(',')
        t = f[0]
        types[t] = types.get(t, 0) + 1
        k = t[2:]
        try:
            if k == 'GGA' and len(f) > 9:
                info['quality'] = int(f[6] or 0)
                info['sats'] = int(f[7] or 0)
                info['hdop'] = float(f[8]) if f[8] else None
                info['alt'] = float(f[9]) if f[9] else None
                info['lat'], info['lon'] = _ddmm(f[2], f[3]), _ddmm(f[4], f[5])
                info['utc'] = f[1]
            elif k == 'RMC' and len(f) > 8:
                info['speed_kn'] = float(f[7]) if f[7] else None
                info['course'] = float(f[8]) if f[8] else None
            elif k == 'GSV' and len(f) > 3:
                in_view[t[:2]] = max(in_view.get(t[:2], 0), int(f[3] or 0))
            elif k == 'GSA' and len(f) > 2:
                info['fix_type'] = int(f[2] or 0)
        except ValueError:
            pass
    sat_view = sum(in_view.values()) if in_view else None
    d.append(f"Receiver talks at {baud} baud: {len(good)} valid sentences in {el:.1f} s "
             f"({len(good) / el:.1f}/s), {bad} bad checksums")
    d.append("Sentence types: " + ', '.join(f"{k}x{v}" for k, v in sorted(types.items())))
    d.append(f"Fix quality    {info.get('quality', 'n/a')} (0 = none, 1 = GPS, 2 = DGPS)   fix type {info.get('fix_type', 'n/a')} (1 none, 2 2D, 3 3D)")
    d.append(f"Satellites     {info.get('sats', 'n/a')} used, {sat_view if sat_view is not None else 'n/a'} in view")
    d.append(f"HDOP           {fmt(info.get('hdop'), 2)}  (under about 2 is good)")
    d.append(f"Position       {fmt(info.get('lat'), 6)}, {fmt(info.get('lon'), 6)}   altitude {fmt(info.get('alt'), 1, ' m')}")
    d.append(f"UTC time       {info.get('utc', 'n/a')}   speed {fmt(info.get('speed_kn'), 1, ' kn')}   course {fmt(info.get('course'), 0, ' deg')}")
    if baud != GPS_BAUD:
        d.append(f"NOTE: pi5_main.py opens this port at {GPS_BAUD}, but the module talks at {baud}.")
    fixed = info.get('quality', 0) > 0 and info.get('lat') is not None
    sats = info.get('sats', 0)
    hdop = info.get('hdop')
    if not fixed:
        return Result(WARN, f"receiver alive, no fix ({sats} used, {sat_view if sat_view is not None else '?'} in view); needs open sky", d)
    st = PASS if sats >= 6 and (hdop is None or hdop <= 2.0) else WARN
    note = '' if st == PASS else ' (weak: want 6+ sats and HDOP under 2)'
    return Result(st, f"fix, {sats} sats, HDOP {fmt(hdop, 1)}{note}", d)


# ---------------------------------------------------------------------------
# 10. Power monitor (INA226)
# ---------------------------------------------------------------------------
def check_power():
    need_exclusive('power monitor I2C bus')
    need_module('smbus2')
    try:
        from power_monitor import INA226
    except Exception as e:
        raise Abort(f"cannot import power_monitor: {e}")
    try:
        ina = INA226(bus_id=POWER_BUS, addr=POWER_ADDR)
    except Exception as e:
        raise Abort(str(e))
    v, i, sh, p = [], [], [], []
    for _ in range(25):
        try:
            v.append(ina.get_voltage())
            sh.append(ina.get_shunt_mv())
            i.append(ina.get_current())
            p.append(ina.get_power())
        except OSError:
            pass
        time.sleep(0.04)
    try:
        ina.bus.close()
    except Exception:
        pass
    if not v:
        raise Abort("INA226 found but every read failed")
    mv = mean(v)
    d = [f"INA226 verified (TI manufacturer and die ID) on bus {POWER_BUS} at 0x{POWER_ADDR:02X}, {len(v)} reads",
         f"Bus voltage  {fmt(mv, 3, ' V')}  (min {fmt(min(v), 3)}, max {fmt(max(v), 3)}, std {fmt(stdev(v), 4)})",
         f"Shunt        {fmt(mean(sh), 3, ' mV')}",
         f"Current      {fmt(mean(i), 3, ' A')}",
         f"Power        {fmt(mean(p), 3, ' W')}",
         f"Thresholds: fail under {RAIL_MIN_V} V, warn under {RAIL_WARN_V} V or over {RAIL_MAX_V} V (this monitor sits on the 5 V rail)"]
    if mv < RAIL_MIN_V:
        return Result(FAIL, f"5 V rail at {mv:.2f} V is too low", d)
    if mv < RAIL_WARN_V:
        return Result(WARN, f"5 V rail sagging: {mv:.2f} V", d)
    if mv > RAIL_MAX_V:
        return Result(WARN, f"5 V rail high: {mv:.2f} V", d)
    return Result(PASS, f"5 V rail {mv:.2f} V, {fmt(mean(i), 2)} A, {fmt(mean(p), 1)} W", d)


# ---------------------------------------------------------------------------
# 11. Leg Picos (listen only)
# ---------------------------------------------------------------------------
def check_picos():
    need_exclusive('leg UART ports')
    need_module('serial', 'pyserial')
    import serial
    secs = 4.0
    ports = {}
    d = ["Listen only: nothing is ever sent to the Picos by this tool.",
         f"Expected firmware version: {EXPECTED_PICO_FW if EXPECTED_PICO_FW else 'unknown (could not read pi5_main.py)'}"]
    st, parts = [], []
    for p in PICO_PORTS:
        if not os.path.exists(p):
            ports[p] = None
            continue
        try:
            ports[p] = {'ser': serial.Serial(p, PICO_BAUD, timeout=0.02), 'buf': b''}
        except Exception as e:
            ports[p] = {'err': str(e)}
    t0 = time.monotonic()
    while time.monotonic() - t0 < secs:
        for p, s in ports.items():
            if s and 'ser' in s:
                s['buf'] += s['ser'].read(512)
        time.sleep(0.01)
    leg_ids = []
    for p, s in ports.items():
        short = os.path.basename(p)
        if s is None:
            d.append(f"{p}: port missing (enable the UART overlay for it in /boot/firmware/config.txt)")
            st.append(FAIL)
            parts.append(f"{short} missing")
            continue
        if 'err' in s:
            d.append(f"{p}: cannot open: {s['err']}")
            st.append(FAIL)
            parts.append(f"{short} busy")
            continue
        s['ser'].close()
        lines = [ln.decode('utf-8', 'ignore').strip() for ln in s['buf'].split(b'\n')[:-1]]
        lines = [link_frame.check_line(ln)[0] for ln in lines if ln]
        kinds = {}
        for ln in lines:
            k = ln.split(',')[0]
            kinds[k] = kinds.get(k, 0) + 1
        d.append('')
        d.append(f"{p}: {len(s['buf'])} bytes, {len(lines)} lines in {secs:.0f} s   types: "
                 + (', '.join(f"{k}x{v}" for k, v in sorted(kinds.items())) or 'none'))
        if not lines:
            d.append("  Silent. The Pico may only report while the Pi sends heartbeats (this tool does not),")
            d.append("  or it is unpowered, not flashed, or the TX/RX wires are loose.")
            st.append(WARN)
            parts.append(f"{short} silent")
            continue
        leg, port_st = None, PASS
        pos = [ln for ln in lines if ln.startswith('POS,')]
        for ln in lines:
            if ln.startswith('LEG,'):
                try:
                    leg = int(ln.split(',')[1])
                except (IndexError, ValueError):
                    pass
        if pos:
            f = pos[-1].split(',')
            try:
                if leg is None:
                    leg = int(f[1])
                d.append(f"  Pose  roll {fmt(float(f[2]), 1)}  pitch {fmt(float(f[3]), 1)}  knee {fmt(float(f[4]), 1)} deg")
                errs = int(f[5]) if len(f) > 5 else None
                homed = int(f[6]) if len(f) > 6 else None
                fw = int(f[7]) if len(f) > 7 else -1
                d.append(f"  Encoder decode errors {errs}   Pico thinks it is homed: {bool(homed) if homed is not None else 'n/a'}   firmware {fw if fw >= 0 else 'not reported'}")
                if errs:
                    port_st = WARN
                    d.append("  Encoder errors mean lost counts: that leg's angles will drift.")
                if EXPECTED_PICO_FW and fw != EXPECTED_PICO_FW:
                    port_st = WARN
                    d.append(f"  FIRMWARE MISMATCH (expected {EXPECTED_PICO_FW}): reflash this Pico.")
            except (IndexError, ValueError):
                d.append(f"  Unparsed POS line: {pos[-1]}")
        vbat = [ln for ln in lines if ln.startswith('VBAT,')]
        if vbat:
            try:
                volts = int(vbat[-1].split(',')[2]) / 1000.0
                d.append(f"  Pack voltage {volts:.2f} V")
                if volts < PACK_CUTOFF_V:
                    port_st = FAIL
                    d.append(f"  Below the {PACK_CUTOFF_V} V cutoff: charge the battery.")
                elif volts < PACK_LOW_V:
                    port_st = worst([port_st, WARN])
                    d.append(f"  Below {PACK_LOW_V} V: battery is low.")
            except (IndexError, ValueError):
                pass
        bad = [ln for ln in lines if ln.split(',')[0] in ('FAULT', 'ADCFAULT', 'PILOST')]
        if bad:
            port_st = FAIL if any(b.startswith(('FAULT', 'ADCFAULT')) for b in bad) else worst([port_st, WARN])
            d.append(f"  Fault lines: {bad[-1]}")
        d.append(f"  Leg id {leg} ({LEG_NAMES.get(leg, '?')})")
        if leg is not None:
            leg_ids.append(leg)
        st.append(port_st)
        parts.append(f"{LEG_NAMES.get(leg, short)} {port_st}")
    dupes = {x for x in leg_ids if leg_ids.count(x) > 1}
    if dupes:
        st.append(WARN)
        d.append('')
        d.append(f"Duplicate LEG_ID {sorted(dupes)}: set a unique LEG_ID in each Pico's pico_main.py.")
    return Result(worst(st), ', '.join(parts), d)


# ---------------------------------------------------------------------------
# 12. USB camera
# ---------------------------------------------------------------------------
def check_camera():
    need_exclusive('USB camera')
    need_module('cv2', 'opencv-python')
    import cv2
    try:
        from webcam import find_usb_camera
        dev = find_usb_camera()
    except Exception:
        dev = None
    nodes = sorted(glob.glob('/dev/video*'))
    d = [f"{len(nodes)} /dev/video* nodes; USB camera node: {dev or 'none found'}"]
    if dev is None:
        raise Abort("no USB camera found (check the cable and `ls /sys/class/video4linux`)")
    cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
    if not cap.isOpened():
        cap.release()
        raise Abort(f"could not open {dev} (another process may hold it)")
    for _ in range(5):
        cap.read()
    frames, fails, t0 = [], 0, time.monotonic()
    last = None
    while len(frames) < 30 and time.monotonic() - t0 < 6:
        ok, fr = cap.read()
        if ok:
            frames.append(time.monotonic())
            last = fr
        else:
            fails += 1
    cap.release()
    if last is None:
        raise Abort(f"{dev} opened but delivered no frames")
    fps = (len(frames) - 1) / (frames[-1] - frames[0]) if len(frames) > 1 and frames[-1] > frames[0] else 0
    gray = cv2.cvtColor(last, cv2.COLOR_BGR2GRAY)
    bright, sharp = float(gray.mean()), float(cv2.Laplacian(gray, cv2.CV_64F).var())
    h, w = last.shape[:2]
    os.makedirs(OUT_DIR, exist_ok=True)
    snap = os.path.join(OUT_DIR, 'camera.jpg')
    cv2.imwrite(snap, last)
    d += [f"Opened {dev} at {w}x{h}; {len(frames)} frames, {fails} failed reads",
          f"Frame rate    {fps:.1f} fps",
          f"Brightness    {bright:.0f} / 255",
          f"Sharpness     {sharp:.0f} (Laplacian variance; very low means blurred or covered)",
          f"Snapshot saved to {snap}"]
    st, notes = PASS, []
    if fps < 10:
        st = WARN
        notes.append(f"slow ({fps:.0f} fps)")
    if bright < 15:
        st = WARN
        notes.append("image is nearly black (lens cap or no light?)")
    if bright > 245:
        st = WARN
        notes.append("image is blown out")
    if sharp < 15:
        st = WARN
        notes.append("image is blurred or blank")
    if fails > 5:
        st = WARN
        notes.append(f"{fails} failed reads")
    return Result(st, f"{w}x{h} at {fps:.0f} fps, brightness {bright:.0f}" + (' (' + '; '.join(notes) + ')' if notes else ''), d)


# ---------------------------------------------------------------------------
# 13. ToF camera
# ---------------------------------------------------------------------------
def check_tof():
    need_exclusive('ToF camera')
    need_module('numpy')
    need_module('ArducamDepthCamera')
    try:
        from tof_terrain import ToFCamera
    except Exception as e:
        raise Abort(f"cannot import tof_terrain: {e}")
    import numpy as np
    cam = ToFCamera()
    try:
        cam.open()
    except Exception as e:
        raise Abort(str(e))
    try:
        t0, frames = time.monotonic(), []
        while len(frames) < 15 and time.monotonic() - t0 < 6:
            fr = cam.read()
            if fr is not None:
                frames.append(fr)
        if not frames:
            raise Abort("camera opened but no depth frames arrived in 6 s (check the 5 V lead and ribbon)")
        el = frames[-1].t - frames[0].t
        fps = (len(frames) - 1) / el if el > 0 else 0
        z = frames[-1].depth_cm
        valid = np.isfinite(z)
        pct = float(valid.mean() * 100)
        d = [f"Depth frame {z.shape[1]}x{z.shape[0]}, {len(frames)} frames, about {fps:.0f} fps",
             f"Valid pixels  {pct:.0f}%  (confidence at least {cam.min_confidence}, range {cam.range_mm} mm)"]
        if valid.any():
            d.append(f"Depth         min {np.nanmin(z):.0f}  median {np.nanmedian(z):.0f}  max {np.nanmax(z):.0f} cm")
        st = PASS if pct > 20 and fps >= 5 else WARN
        if pct <= 20:
            d.append("Few valid pixels: aim it at a surface 20 cm to 2 m away, away from direct sun.")
        return Result(st, f"{fps:.0f} fps, {pct:.0f}% valid pixels", d)
    finally:
        cam.close()


# ---------------------------------------------------------------------------
# 14. Audio
# ---------------------------------------------------------------------------
def check_audio():
    mac = os.environ.get('APEX_SPEAKER_MAC', '')
    d = [f"APEX_SPEAKER_MAC: {mac or 'not set (see .env.example)'}"]
    if not mac:
        raise Abort("APEX_SPEAKER_MAC is not set in Code/Pi5/.env")
    if not shutil.which('pactl'):
        raise Abort("pactl not found (apt install pulseaudio-utils); needed to see the default speaker")
    rc, sink = run_cmd(['pactl', 'get-default-sink'], 4)
    sink = sink.strip()
    d.append(f"Default sink: {sink or 'none'}")
    rc, sinks = run_cmd(['pactl', 'list', 'short', 'sinks'], 4)
    d.extend('  ' + ln for ln in sinks.strip().splitlines())
    if shutil.which('bluetoothctl'):
        rc, info = run_cmd(['bluetoothctl', 'info', mac], 5)
        conn = re.search(r'Connected:\s*(\w+)', info)
        d.append(f"bluetoothctl: connected = {conn.group(1) if conn else 'unknown'}")
    match = mac.replace(':', '_').upper() in sink.upper()
    if not match:
        return Result(FAIL, f"speaker is not the default output (default: {sink or 'none'})", d)
    st, summary = PASS, "speaker is the default output"
    ans = ''
    try:
        ans = input("Play a test bark through the speaker? [y/N]: ").strip().lower()
    except EOFError:
        pass
    if ans == 'y':
        try:
            need_module('pygame')
            from audio import QuadrupedAudio
            a = QuadrupedAudio(mac)
            a.play(os.path.join(HERE, 'woof1.wav'))
            time.sleep(2.0)
            heard = input("Did you hear it? [y/N]: ").strip().lower() == 'y'
            d.append(f"Playback test: {'heard' if heard else 'NOT heard'}")
            if not heard:
                st, summary = WARN, "speaker selected but the test bark was not heard"
        except Exception as e:
            st, summary = FAIL, f"playback failed: {e}"
            d.append(f"Playback error: {e}")
    return Result(st, summary, d)


# ---------------------------------------------------------------------------
# 15. Game controller
# ---------------------------------------------------------------------------
def check_gamepad():
    mac = os.environ.get('APEX_GAMEPAD_MAC', '')
    d = [f"APEX_GAMEPAD_MAC: {mac or 'not set (see .env.example)'}"]
    state = dashboard_state(1.0)
    if state:
        sub = (state.get('health') or {}).get('subsystems') or {}
        if 'gamepad' in sub:
            d.append(f"Robot health reports gamepad = {sub['gamepad']}")
            if sub['gamepad']:
                return Result(PASS, "connected (reported by the running robot)", d)
    if find_processes('gamepad_node.py'):
        d.append("gamepad_node.py is running, so it holds the Bluetooth link; a scan would not see the pad advertising.")
        return Result(WARN, "gamepad_node is running but the controller is not connected", d)
    if not mac:
        raise Abort("APEX_GAMEPAD_MAC is not set in Code/Pi5/.env")
    need_module('bleak')
    from bleak import BleakScanner

    async def scan():
        return await BleakScanner.find_device_by_address(mac, timeout=8.0)

    print("  (scanning for the controller for up to 8 s: press a button or its pair button to wake it)")
    try:
        dev = asyncio.run(scan())
    except Exception as e:
        raise Abort(f"Bluetooth scan failed: {e} (is Bluetooth on? sudo rfkill unblock bluetooth)")
    if dev is None:
        return Result(WARN, "controller not seen (asleep, off or out of range)", d + [
            "Not advertising. Wake it and re-run. It is optional hardware, so this is a warning, not a fault."])
    d.append(f"Found {getattr(dev, 'name', None) or 'device'} at {dev.address}")
    return Result(PASS, "controller is advertising and in range", d)


# ---------------------------------------------------------------------------
# 16. Robot software and dashboard
# ---------------------------------------------------------------------------
def check_software():
    d = []
    pm, gn = find_processes('pi5_main.py'), find_processes('gamepad_node.py')
    d.append(f"pi5_main.py process:     {'running (pid ' + ', '.join(map(str, pm)) + ')' if pm else 'not seen on this machine'}")
    d.append(f"gamepad_node.py process: {'running (pid ' + ', '.join(map(str, gn)) + ')' if gn else 'not seen'}")
    d.append(f"rclpy importable:        {'yes' if have_module('rclpy') else 'no (ROS is not set up in this shell)'}")
    d.append(f"ros2 on PATH:            {'yes' if shutil.which('ros2') else 'no'}")
    if shutil.which('docker'):
        rc, out = run_cmd(['docker', 'ps', '--format', '{{.Names}}  {{.Status}}'], 5)
        d.append("docker ps: " + (out.strip().replace('\n', '; ') if rc == 0 else 'not allowed or not running'))
    state = dashboard_state(2.0)
    if state is None:
        d.append(f"Dashboard {DASHBOARD_URL}/api/state: not answering")
        return Result(WARN, "robot software not running (dashboard not answering)", d)
    d.append(f"Dashboard {DASHBOARD_URL}/api/state: answering")
    h = state.get('health') or {}
    subs = h.get('subsystems') or {}
    d.append("Subsystem health: " + ', '.join(f"{k}={'up' if v else 'DOWN'}" for k, v in subs.items()))
    off = h.get('offline') or []
    for key in ('robot', 'power'):
        block = state.get(key) or {}
        for k, v in block.items():
            if not isinstance(v, (dict, list)):
                d.append(f"{key}.{k} = {v}")
    if off:
        return Result(WARN, 'running degraded: ' + ', '.join(off) + ' offline', d)
    return Result(PASS, f"robot running, {len(subs)} subsystems reported, all required ones up", d)


# ---------------------------------------------------------------------------
# 17. Python packages and config
# ---------------------------------------------------------------------------
PY_REQUIRED = [('serial', 'pyserial'), ('smbus2', 'smbus2'), ('numpy', 'numpy'), ('cv2', 'opencv-python'),
               ('flask', 'flask'), ('adafruit_bno08x', 'adafruit-circuitpython-bno08x'),
               ('adafruit_blinka', 'adafruit-blinka'), ('pygame', 'pygame')]
PY_OPTIONAL = [('onnxruntime', 'onnxruntime (obstacle avoidance)'), ('luma.oled', 'luma.oled (status OLED)'),
               ('bleak', 'bleak (game controller)'), ('ArducamDepthCamera', 'Arducam SDK (ToF camera)'),
               ('rclpy', 'ROS 2 (only inside the ROS environment)')]


def check_config():
    d = ["Required Python modules:"]
    missing = []
    for mod, pipname in PY_REQUIRED:
        ok = have_module(mod)
        d.append(f"  {'ok     ' if ok else 'MISSING'}  {mod:<20} (pip install {pipname})")
        if not ok:
            missing.append(mod)
    d.append("Optional modules:")
    opt_missing = []
    for mod, label in PY_OPTIONAL:
        ok = have_module(mod)
        d.append(f"  {'ok     ' if ok else 'absent '}  {mod:<20} {label}")
        if not ok:
            opt_missing.append(mod)
    d.append("Files:")
    for name, req in (('.env', True), ('pi5_main.py', True), ('woof1.wav', False)):
        ok = os.path.exists(os.path.join(HERE, name))
        d.append(f"  {'ok     ' if ok else 'MISSING' if req else 'absent '}  {name}")
        if not ok and req:
            missing.append(name)
    cands = [os.path.join(HERE, 'models', 'depth_anything_v2_s.onnx'),
             os.path.join(HERE, 'vision_test', 'models', 'depth_anything_v2_s.onnx'),
             os.path.join(HERE, 'vision_test', 'models', 'depth_anything_v2_s_int8.onnx')]
    model = next((c for c in cands if os.path.exists(c)), None)
    d.append(f"  {'ok     ' if model else 'absent '}  depth model {model or '(run vision_obstacle.py --download)'}")
    d.append("Environment (.env) keys:")
    for key in ('APEX_SPEAKER_MAC', 'APEX_GAMEPAD_MAC'):
        d.append(f"  {key:<20} {'set' if os.environ.get(key) else 'not set'}")
    if missing:
        return Result(FAIL, 'missing: ' + ', '.join(missing), d)
    if opt_missing:
        return Result(WARN, 'optional absent: ' + ', '.join(opt_missing), d)
    return Result(PASS, 'all packages and files present', d)


# ---------------------------------------------------------------------------
# Check table
# ---------------------------------------------------------------------------
# (title, group, function, interactive)
CHECKS = [
    ('System (Pi)', 'Platform', check_system, False),
    ('Python packages and config', 'Platform', check_config, False),
    ('I2C bus scan', 'Sensors', check_i2c, False),
    ('IMU (BNO085) link and orientation', 'Sensors', check_imu, False),
    ('Accelerometer', 'Sensors', check_accel, False),
    ('Gyroscope', 'Sensors', check_gyro, False),
    ('Magnetometer (IMU)', 'Sensors', check_mag, False),
    ('IMU tilt sign test (interactive)', 'Sensors', check_tilt_signs, True),
    ('Compass (QMC5883)', 'Sensors', check_compass, False),
    ('Compass rotation test (interactive)', 'Sensors', check_compass_spin, True),
    ('GPS', 'Sensors', check_gps, False),
    ('Power monitor (INA226, 5 V rail)', 'Power', check_power, False),
    ('Leg Picos (listen only)', 'Actuators', check_picos, False),
    ('USB camera', 'Vision', check_camera, False),
    ('ToF depth camera', 'Vision', check_tof, False),
    ('Speaker / audio', 'Peripherals', check_audio, True),
    ('Game controller', 'Peripherals', check_gamepad, False),
    ('Robot software and dashboard', 'Software', check_software, False),
]
results = {}


def run_check(n):
    title, group, fn, interactive = CHECKS[n - 1]
    t0 = time.monotonic()
    try:
        res = fn()
    except Skip as e:
        res = Result(SKIP, str(e), [str(e)])
    except Abort as e:
        res = Result(FAIL, str(e), [str(e)])
    except KeyboardInterrupt:
        res = Result(SKIP, 'interrupted', ['interrupted by Ctrl+C'])
    except Exception as e:
        res = Result(FAIL, f"unexpected error: {type(e).__name__}: {e}", [f"{type(e).__name__}: {e}"])
    res.details.append('')
    res.details.append(f"(took {time.monotonic() - t0:.1f} s)")
    results[n] = res
    return res


# ---------------------------------------------------------------------------
# Rendering
# ---------------------------------------------------------------------------
def term_width():
    return max(60, shutil.get_terminal_size((100, 30)).columns)


def clip(s, w):
    return s if len(s) <= w else s[:max(0, w - 3)] + '...'


def render_summary():
    w = term_width()
    host = socket.gethostname()
    running = robot_running()
    robot = 'pi5_main RUNNING' if running else 'pi5_main stopped'
    lines = [paint('APEX DIAGNOSTICS', '1') + f"   {host}   {datetime.datetime.now():%Y-%m-%d %H:%M:%S}   "
             + paint(robot, '33' if running else '32'), '-' * min(w, 100)]
    last_group = None
    for i, (title, group, fn, inter) in enumerate(CHECKS, 1):
        if group != last_group:
            lines.append(paint(f" {group}", '1;90'))
            last_group = group
        r = results.get(i)
        stat = r.status if r else NONE
        summ = r.summary if r else ('not run' + (' (interactive)' if inter else ''))
        left = f" {i:>2}  {title:<38} "
        room = w - len(left) - 7
        lines.append(f"{left}{status_text(stat)}  {paint(clip(summ, room), '0' if r else '90')}")
    counts = {s: sum(1 for r in results.values() if r.status == s) for s in (PASS, WARN, FAIL, SKIP)}
    lines.append('-' * min(w, 100))
    lines.append(f" {paint(str(counts[PASS]) + ' pass', '32')}   {paint(str(counts[WARN]) + ' warn', '33')}   "
                 f"{paint(str(counts[FAIL]) + ' fail', '31')}   {paint(str(counts[SKIP]) + ' skipped', '36')}   "
                 f"{len(CHECKS) - len(results)} not run")
    return '\n'.join(lines)


def render_detail(n):
    title = CHECKS[n - 1][0]
    r = results.get(n)
    lines = [paint(f"Detail {n}: {title}", '1')]
    if not r:
        lines.append("  Not run yet. Type its number to run it.")
    else:
        lines.append(f"  {status_text(r.status)} {r.summary}")
        lines.append('')
        lines.extend('  ' + ln for ln in r.details)
    return '\n'.join(lines)


HELP = """Commands
  N            run check N and show its detail (example: 4)
  N M ...      run several (example: 4 5 6)       N-M  a range (example: 4-7)
  a            run every non-interactive check
  v N          view the stored detail of check N again (does not re-run)
  s            save a full text report to diag_out/
  r            redraw
  h            this help
  q            quit
Interactive checks (tilt sign, compass rotation, speaker) ask you to do something.
Hardware checks are skipped while pi5_main.py is running, because it owns the buses."""


def clear():
    if USE_COLOR:
        print("\033[2J\033[H", end='')
    else:
        print('\n' * 2)


def save_report():
    global USE_COLOR
    os.makedirs(OUT_DIR, exist_ok=True)
    path = os.path.join(OUT_DIR, f"apex_diag_{datetime.datetime.now():%Y%m%d_%H%M%S}.txt")
    old, USE_COLOR = USE_COLOR, False
    try:
        out = [render_summary(), '']
        for n in sorted(results):
            out.append(render_detail(n))
            out.append('')
    finally:
        USE_COLOR = old
    with open(path, 'w', encoding='utf-8') as f:
        f.write('\n'.join(out))
    return path


def parse_numbers(tokens):
    nums = []
    for t in tokens:
        m = re.fullmatch(r'(\d+)-(\d+)', t)
        if m:
            nums.extend(range(int(m.group(1)), int(m.group(2)) + 1))
        elif t.isdigit():
            nums.append(int(t))
        else:
            return None
    return nums


def interactive():
    shown = None
    default_note = "Type a number to run a check, or h for help."
    note = default_note
    while True:
        clear()
        print(render_summary())
        if shown:
            print()
            print(render_detail(shown))
        print()
        print(paint(note, '90'))
        note = default_note
        try:
            cmd = input(paint("diag> ", '1')).strip().lower()
        except (EOFError, KeyboardInterrupt):
            print()
            return
        if not cmd:
            continue
        tok = cmd.replace(',', ' ').split()
        if tok[0] in ('q', 'quit', 'exit'):
            return
        if tok[0] in ('h', '?', 'help'):
            clear()
            print(HELP)
            try:
                input("\nPress Enter to go back. ")
            except (EOFError, KeyboardInterrupt):
                return
            continue
        if tok[0] == 'r':
            continue
        if tok[0] == 's':
            note = "Saved: " + save_report()
            continue
        if tok[0] == 'a':
            for n in range(1, len(CHECKS) + 1):
                if CHECKS[n - 1][3]:
                    continue
                print(f"Running {n}: {CHECKS[n - 1][0]} ...")
                run_check(n)
            shown = None
            note = "Ran all non-interactive checks. Type v N to see a detail."
            continue
        if tok[0] in ('v', 'd') and len(tok) >= 2 and tok[1].isdigit():
            n = int(tok[1])
            if 1 <= n <= len(CHECKS):
                shown = n
            else:
                note = f"No check {n}."
            continue
        nums = parse_numbers(tok)
        if not nums or any(not 1 <= n <= len(CHECKS) for n in nums):
            note = f"Unknown command '{cmd}'. Type h for help."
            continue
        for n in nums:
            print(f"Running {n}: {CHECKS[n - 1][0]} ...")
            run_check(n)
            shown = n


def main():
    global FORCE, USE_COLOR
    ap = argparse.ArgumentParser(description="APEX deep diagnostic (menu-driven)")
    ap.add_argument('--all', action='store_true', help="run every non-interactive check and print a report")
    ap.add_argument('--check', nargs='+', type=int, metavar='N', help="run only these check numbers and print them")
    ap.add_argument('--list', action='store_true', help="list the checks")
    ap.add_argument('--force', action='store_true', help="run hardware checks even if pi5_main.py is running (can disturb it)")
    ap.add_argument('--no-color', action='store_true')
    args = ap.parse_args()
    FORCE = args.force
    if args.no_color:
        USE_COLOR = False
    if os.name == 'nt':
        os.system('')          # enable ANSI on Windows 10+
    if args.list:
        for i, (t, g, _, inter) in enumerate(CHECKS, 1):
            print(f"{i:>2}  {g:<12} {t}{'  [interactive]' if inter else ''}")
        return 0
    if args.all or args.check:
        nums = args.check if args.check else [i for i, c in enumerate(CHECKS, 1) if not c[3]]
        bad = [n for n in nums if not 1 <= n <= len(CHECKS)]
        if bad:
            print(f"No such check: {bad}")
            return 2
        for n in nums:
            print(f"Running {n}: {CHECKS[n - 1][0]} ...", file=sys.stderr)
            run_check(n)
        print(render_summary())
        for n in nums:
            print()
            print(render_detail(n))
        return 1 if any(results[n].status == FAIL for n in nums) else 0
    interactive()
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        print()
