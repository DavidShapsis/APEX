"""Pi 5 CPU temperature and throttling status, for the dashboard.

Polled on its own thread every few seconds, so a slow `vcgencmd` can never
stall the control loop. Everything degrades to None ("--" on the dashboard)
when a source is missing -- for example `vcgencmd` not being installed inside
the container -- and nothing here affects how the robot moves.

    python3 pi_health.py      # print one reading
"""

import subprocess
import threading
import time

TEMP_PATH = "/sys/class/thermal/thermal_zone0/temp"   # millidegrees C
# Firmware throttle flags as a sysfs file, on kernels that expose it.
THROTTLE_SYSFS_PATHS = ("/sys/devices/platform/soc/soc:firmware/get_throttled",)
POLL_S = 5.0

# Bits of the `vcgencmd get_throttled` value (Raspberry Pi firmware docs).
UNDER_VOLTAGE_NOW = 1 << 0
FREQ_CAPPED_NOW = 1 << 1
THROTTLED_NOW = 1 << 2
SOFT_TEMP_LIMIT_NOW = 1 << 3
UNDER_VOLTAGE_SINCE_BOOT = 1 << 16
FREQ_CAPPED_SINCE_BOOT = 1 << 17
THROTTLED_SINCE_BOOT = 1 << 18
SOFT_TEMP_LIMIT_SINCE_BOOT = 1 << 19


def read_cpu_temp_c():
    """CPU temperature in deg C, or None."""
    try:
        with open(TEMP_PATH) as f:
            return int(f.read().strip()) / 1000.0
    except (OSError, ValueError):
        return None


def read_throttled():
    """The firmware's throttle flags as an int, or None if no source works."""
    try:
        out = subprocess.run(["vcgencmd", "get_throttled"], capture_output=True,
                             text=True, timeout=2.0).stdout
        if "=" in out:
            return int(out.strip().split("=", 1)[1], 16)
    except (OSError, ValueError, subprocess.SubprocessError):
        pass
    for path in THROTTLE_SYSFS_PATHS:
        try:
            with open(path) as f:
                return int(f.read().strip(), 16)
        except (OSError, ValueError):
            continue
    return None


class PiHealth:
    """Background poller. snapshot() -> (temp_c or None, flags or None)."""

    def __init__(self, poll_s=POLL_S):
        self.poll_s = poll_s
        self._lock = threading.Lock()
        self._temp = None
        self._flags = None
        self._running = False

    def start(self):
        self._running = True
        threading.Thread(target=self._run, name="pi-health", daemon=True).start()
        return self

    def stop(self):
        self._running = False

    def _run(self):
        while self._running:
            temp, flags = read_cpu_temp_c(), read_throttled()
            with self._lock:
                self._temp, self._flags = temp, flags
            time.sleep(self.poll_s)

    def snapshot(self):
        with self._lock:
            return self._temp, self._flags


if __name__ == "__main__":
    t, f = read_cpu_temp_c(), read_throttled()
    print(f"CPU temperature: {t if t is not None else 'unavailable'} C")
    print(f"Throttle flags:  {hex(f) if f is not None else 'unavailable'}")
