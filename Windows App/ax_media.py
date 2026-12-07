"""Snapshot and video capture of the live feed, this laptop's location, and the
session log. No GUI code."""

import datetime
import json
import os
import subprocess
import sys
import threading
import time

from ax_net import NO_WINDOW


def app_dir():
    """Folder the .exe is in (or this source folder). Settings and logs live here."""
    launcher = sys.modules.get("apex_launcher")
    if launcher is not None:          # same place whether the code is built in or downloaded
        return launcher.APP_DIR
    if getattr(sys, "frozen", False):
        return os.path.dirname(sys.executable)
    return os.path.dirname(os.path.abspath(__file__))


def pictures_dir():
    """Pictures\\APEX, following OneDrive redirection on Windows."""
    base = None
    if sys.platform == "win32":
        try:
            import ctypes
            import uuid

            class GUID(ctypes.Structure):
                _fields_ = [("bytes", ctypes.c_ubyte * 16)]
            guid = GUID.from_buffer_copy(uuid.UUID("33E28130-4E1E-4676-835A-98395C3BC3BB").bytes_le)
            path = ctypes.c_wchar_p()
            if ctypes.windll.shell32.SHGetKnownFolderPath(ctypes.byref(guid), 0, None, ctypes.byref(path)) == 0:
                base = path.value
                ctypes.windll.ole32.CoTaskMemFree(path)
        except Exception:
            base = None
    folder = os.path.join(base or os.path.join(os.path.expanduser("~"), "Pictures"), "APEX")
    os.makedirs(folder, exist_ok=True)
    return folder


def _stamp():
    return datetime.datetime.now().strftime("%Y%m%d-%H%M%S-%f")[:-4]


def save_snapshot(jpeg):
    """Writes the exact JPEG the robot sent, with no recompression."""
    path = os.path.join(pictures_dir(), "APEX-{}.jpg".format(_stamp()))
    with open(path, "wb") as f:
        f.write(jpeg)
    return path


class Recorder:
    """H.264 .mp4 of the live feed, encoded by ffmpeg (bundled by the
    imageio-ffmpeg package).

    The file is written at a steady 30 frames per second from the computer's clock:
    each tick takes the newest camera frame, repeating it if no new one has
    arrived. So playback speed and length match real time whatever the camera or
    the Wi-Fi does."""

    FPS = 30

    def __init__(self):
        import imageio_ffmpeg
        self.path = os.path.join(pictures_dir(), "APEX-{}.mp4".format(_stamp()))
        self.frames = 0                    # distinct camera frames received
        self.started = datetime.datetime.now()
        cmd = [imageio_ffmpeg.get_ffmpeg_exe(), "-y", "-hide_banner", "-loglevel", "error",
               "-f", "mjpeg", "-framerate", str(self.FPS), "-i", "pipe:0",
               "-vf", "scale=trunc(iw/2)*2:trunc(ih/2)*2,format=yuv420p",
               "-c:v", "libx264", "-preset", "veryfast", "-crf", "20", "-movflags", "+faststart", self.path]
        self.proc = subprocess.Popen(cmd, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL,
                                     stderr=subprocess.DEVNULL, creationflags=NO_WINDOW)
        self.latest = None
        self.stopping = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def add(self, jpeg):
        self.latest = jpeg
        self.frames += 1

    def _run(self):
        start, written = None, 0
        while True:
            last = self.stopping.is_set()
            if self.latest is not None:
                if start is None:
                    start = time.monotonic()
                due = int((time.monotonic() - start) * self.FPS) + 1
                try:
                    while written < due:
                        self.proc.stdin.write(self.latest)
                        written += 1
                except (OSError, ValueError):
                    return
            if last:
                return
            self.stopping.wait(1.0 / self.FPS)

    def finish(self):
        """Blocks while the file is finalised. Returns its path, or None."""
        self.stopping.set()
        self.thread.join(timeout=15)
        try:
            self.proc.stdin.close()
        except OSError:
            pass
        try:
            self.proc.wait(timeout=60)
        except subprocess.TimeoutExpired:
            self.proc.kill()
        if self.frames and self.proc.returncode == 0 and os.path.getsize(self.path) > 0:
            return self.path
        try:
            os.remove(self.path)
        except OSError:
            pass
        return None


_LOCATE = r"""
Add-Type -AssemblyName System.Device
$w = New-Object System.Device.Location.GeoCoordinateWatcher([System.Device.Location.GeoPositionAccuracy]::High)
$ok = $w.TryStart($false, [TimeSpan]::FromSeconds(8))
for ($i = 0; $i -lt 50 -and $w.Position.Location.IsUnknown; $i++) { Start-Sleep -Milliseconds 200 }
$p = $w.Position.Location
if ($w.Permission -eq 'Denied') { 'DENIED' }
elseif ($p.IsUnknown) { 'UNKNOWN' }
else { [string]::Format([Globalization.CultureInfo]::InvariantCulture, '{0} {1} {2}', $p.Latitude, $p.Longitude, $p.HorizontalAccuracy) }
$w.Stop()
"""


def laptop_location():
    """(lat, lon, accuracy in metres) from Windows location services. Raises
    RuntimeError with a readable message."""
    if sys.platform != "win32":
        raise RuntimeError("Laptop location is only available on Windows.")
    try:
        run = subprocess.run(["powershell.exe", "-NoProfile", "-NonInteractive", "-Command", _LOCATE],
                             capture_output=True, text=True, timeout=30, creationflags=NO_WINDOW)
    except (OSError, subprocess.SubprocessError):
        raise RuntimeError("Could not get your location.")
    out = run.stdout.strip()
    if out == "DENIED":
        raise RuntimeError("Location is off. Turn it on in Windows Settings, Privacy and security, Location.")
    try:
        lat, lon, acc = out.split()
        return float(lat), float(lon), float(acc)
    except ValueError:
        raise RuntimeError("Could not get your location.")


class SessionLog:
    """One .jsonl file per connection session: every /api/state answer, one per
    line, flushed as written so a crash loses nothing."""

    def __init__(self):
        folder = os.path.join(app_dir(), "logs")
        os.makedirs(folder, exist_ok=True)
        self.path = os.path.join(folder, "apex_{}.jsonl".format(_stamp()))
        self.file = open(self.path, "a", encoding="utf-8")

    def write(self, state):
        self.file.write(json.dumps(state, separators=(",", ":")) + "\n")
        self.file.flush()

    def close(self):
        self.file.close()
