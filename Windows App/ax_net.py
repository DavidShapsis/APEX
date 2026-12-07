"""Everything that touches the network: the Wi-Fi check, the HTTP calls to
stream_server.py, the 1 s poller and the MJPEG video stream. No GUI code; results
go onto a queue that the window drains on its own thread."""

import concurrent.futures
import http.client
import json
import os
import socket
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.parse
import urllib.request

import ax_models
from ax_config import APEX_PI_IP, APEX_SSID, APEX_SUBNET, AUTO, AUTO_HOSTS

NO_WINDOW = 0x08000000 if sys.platform == "win32" else 0    # CREATE_NO_WINDOW

# The robot is on the local network, so never route through a system proxy.
_OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))


# ---------------------------------------------------------------- Wi-Fi

def local_ip_toward(address=APEX_PI_IP):
    """The laptop address Windows would use to reach the Pi. Sends no packets."""
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.connect((address, 9))
        return sock.getsockname()[0]
    except OSError:
        return None
    finally:
        sock.close()


def parse_netsh_ssids(text):
    """SSIDs of connected adapters from "netsh wlan show interfaces"."""
    found = []
    for line in text.splitlines():
        key, sep, value = line.partition(":")
        if sep and key.strip() == "SSID" and value.strip():
            found.append(value.strip())
    return found


def read_ssids():
    """Returns (list of SSIDs, reason or None). Recent Windows hides the SSID from
    programs unless Location services are on."""
    if sys.platform != "win32":
        return [], "Wi-Fi name is only read on Windows"
    try:
        run = subprocess.run(["netsh", "wlan", "show", "interfaces"], capture_output=True,
                             timeout=6, creationflags=NO_WINDOW)
    except (OSError, subprocess.SubprocessError) as e:
        return [], "netsh failed: {}".format(e)
    text = run.stdout.decode("oem", "replace")
    ssids = parse_netsh_ssids(text)
    if ssids:
        return ssids, None
    if run.returncode != 0 or "location" in text.lower():
        return [], "Windows is hiding the Wi-Fi name (turn on Location services to show it)"
    return [], "No Wi-Fi connection"


def check_wifi():
    ssids, reason = read_ssids()
    ip = local_ip_toward()
    on_subnet = bool(ip and ip.startswith(APEX_SUBNET))
    on_apex = APEX_SSID in ssids or on_subnet
    return {"ssid": APEX_SSID if APEX_SSID in ssids else (ssids[0] if ssids else None),
            "ssid_note": reason, "ip": ip, "on_subnet": on_subnet, "on_apex": on_apex}


def connect_apex_wifi():
    """Ask Windows to join a saved APEXWifi network. False if it cannot (never
    joined before, or Windows refused)."""
    if sys.platform != "win32":
        return False
    try:
        run = subprocess.run(["netsh", "wlan", "connect", "name=" + APEX_SSID], capture_output=True,
                             timeout=10, creationflags=NO_WINDOW)
    except (OSError, subprocess.SubprocessError):
        return False
    return run.returncode == 0


def open_wifi_settings():
    if sys.platform == "win32":
        os.startfile("ms-settings:network-wifi")


# ---------------------------------------------------------------- HTTP

def base_url(host):
    """Accepts "apex.local", "10.42.0.1:5000" or a full http:// URL. None if invalid."""
    s = (host or "").strip().rstrip("/")
    if not s or any(c.isspace() for c in s):
        return None
    if "://" not in s:
        s = "http://" + s
    parts = urllib.parse.urlsplit(s)
    try:
        parts.port
    except ValueError:
        return None
    if parts.scheme not in ("http", "https") or not parts.hostname:
        return None
    return s


def candidates(host, last_good=None):
    """Addresses to try. "auto" tries every known robot address, last good first."""
    if (host or AUTO).strip().lower() != AUTO:
        return [host.strip()]
    hosts = list(AUTO_HOSTS)
    if last_good in hosts:
        hosts.remove(last_good)
        hosts.insert(0, last_good)
    return hosts


def get_json(base, path, timeout=3.0):
    with _OPENER.open(base + path, timeout=timeout) as r:
        return json.loads(r.read().decode("utf-8"))


def post(base, path, form=None, body=None, timeout=3.0):
    """Returns (ok, error text, count). stream_server answers most POSTs with
    {"ok": ...} and /set_direction with plain "OK"."""
    headers, data = {}, b""
    if form:
        data = urllib.parse.urlencode(form).encode()
        headers["Content-Type"] = "application/x-www-form-urlencoded"
    elif body is not None:
        data = json.dumps(body).encode()
        headers["Content-Type"] = "application/json"
    req = urllib.request.Request(base + path, data=data, headers=headers, method="POST")
    try:
        with _OPENER.open(req, timeout=timeout) as r:
            raw, code = r.read(), r.status
    except urllib.error.HTTPError as e:
        raw, code = e.read(), e.code
    try:
        obj = json.loads(raw.decode("utf-8"))
    except ValueError:
        obj = None
    if isinstance(obj, dict):
        return bool(obj.get("ok", 200 <= code < 300)), obj.get("error"), obj.get("count")
    if 200 <= code < 300:
        return True, None, None
    return False, "The robot answered HTTP {}.".format(code), None


def find_robot(hosts, timeout=2.5):
    """Probe every address at once; return the first in priority order that
    answers with robot status, as (host, status) or (None, last error)."""
    def probe(host):
        base = base_url(host)
        if base is None:
            raise ValueError("\"{}\" is not a valid address".format(host))
        return ax_models.parse_status(get_json(base, "/status", timeout))

    pool = concurrent.futures.ThreadPoolExecutor(max_workers=max(1, len(hosts)))
    futures = [(h, pool.submit(probe, h)) for h in hosts]
    errors = []
    deadline = time.monotonic() + timeout + 1.0
    try:
        for host, future in futures:
            try:
                return host, future.result(timeout=max(0.05, deadline - time.monotonic()))
            except concurrent.futures.TimeoutError:
                errors.append("{}: timed out".format(host))
            except Exception as e:
                errors.append("{}: {}".format(host, getattr(e, "reason", e) or e.__class__.__name__))
        return None, errors[0] if errors else "No address to try"    # the highest priority one
    finally:
        pool.shutdown(wait=False)      # slow mDNS lookups finish on their own


class Poller(threading.Thread):
    """Polls /status and /api/state once a second, like the iOS app.

    The robot treats these polls as its operator heartbeat: walking in manual mode
    stops after 3 s without one. So polling pauses when the window is minimised or
    the UI has stopped responding (should_poll returns False)."""

    PERIOD = 1.0

    def __init__(self, queue, should_poll):
        super().__init__(daemon=True)
        self.queue = queue
        self.should_poll = should_poll
        self.lock = threading.Lock()
        self.wake = threading.Event()
        self.stopping = False
        self.hosts = []
        self.generation = 0
        self.active = None            # host that is answering
        self.failures = 0

    def set_hosts(self, hosts):
        with self.lock:
            self.hosts = list(hosts)
            self.generation += 1
            self.active = None
            self.failures = 0
        self.wake.set()

    def poke(self):
        self.wake.set()

    def stop(self):
        self.stopping = True
        self.wake.set()

    def run(self):
        while not self.stopping:
            started = time.monotonic()
            if self.should_poll():
                try:
                    self._cycle()
                except Exception as e:        # never let the poller die
                    self.queue.put(("down", self.generation, str(e)))
            self.wake.wait(max(0.1, self.PERIOD - (time.monotonic() - started)))
            self.wake.clear()

    def _cycle(self):
        with self.lock:
            hosts, gen, active = list(self.hosts), self.generation, self.active
        if not hosts:
            return
        if active is None:
            host, result = find_robot(hosts)
            if gen != self.generation:
                return
            if host is None:
                self.failures += 1
                self.queue.put(("down", gen, result))
                return
            self.active, self.failures = host, 0
            self.queue.put(("up", gen, host))
            status = result
            base = base_url(host)
            self._waypoints(base, gen)
        else:
            base = base_url(active)
            try:
                status = ax_models.parse_status(get_json(base, "/status"))
            except Exception as e:
                if gen != self.generation:
                    return
                self.failures += 1
                if self.failures >= 2:        # then search all addresses again
                    self.active = None
                    self.queue.put(("down", gen, str(getattr(e, "reason", e))))
                return
            self.failures = 0
        if gen != self.generation:
            return
        self.queue.put(("status", gen, status))
        try:
            self.queue.put(("state", gen, get_json(base, "/api/state")))
        except urllib.error.HTTPError as e:
            if e.code == 404:
                self.queue.put(("state_missing", gen, None))
        except Exception:
            pass                              # keep the last values; next poll retries

    def _waypoints(self, base, gen):
        try:
            self.queue.put(("waypoints", gen, get_json(base, "/waypoints")["waypoints"]))
        except Exception:
            pass


# ---------------------------------------------------------------- video

class MjpegStream:
    """Reads /video_feed and cuts JPEG frames out of it by their start (FFD8) and
    end (FFD9) markers. Keeps only the newest frame. Runs while start()ed."""

    def __init__(self):
        self.lock = threading.Lock()
        self.url = None
        self.state = "idle"             # idle, connecting, streaming, failed
        self.frame = None               # newest JPEG bytes
        self.seq = 0
        self.fps = 0
        self.on_frame = None            # called on the stream thread with each JPEG
        self._gen = 0
        self._conn = None

    def set(self, url):
        """Stream from url, or stop with None. Safe to call repeatedly."""
        with self.lock:
            if url == self.url:
                return
            self.url = url
            self._gen += 1
            gen = self._gen
            conn, self._conn = self._conn, None
            self.state = "connecting" if url else "idle"
            self.frame, self.fps = None, 0
            self.seq += 1
        self._abort(conn)
        if url:
            threading.Thread(target=self._run, args=(url, gen), daemon=True).start()

    @staticmethod
    def _abort(conn):
        if conn is not None and conn.sock is not None:
            try:
                conn.sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass

    def _run(self, url, gen):
        parts = urllib.parse.urlsplit(url)
        while gen == self._gen:
            conn = None
            try:
                cls = http.client.HTTPSConnection if parts.scheme == "https" else http.client.HTTPConnection
                conn = cls(parts.hostname, parts.port, timeout=10)
                conn.connect()
                sock = conn.sock
                with self.lock:
                    if gen != self._gen:
                        return
                    self._conn = conn
                    self.state = "connecting"
                conn.request("GET", parts.path or "/")
                response = conn.getresponse()
                if response.status != 200:
                    raise OSError("HTTP {}".format(response.status))
                conn.sock = conn.sock or sock          # keep it so set() can interrupt a read
                self._read(response, gen)
            except (OSError, http.client.HTTPException, ValueError, AttributeError):
                pass
            finally:
                if conn is not None:
                    conn.close()
            if gen != self._gen:
                return
            with self.lock:
                self.state, self.fps = "failed", 0
            for _ in range(20):                        # retry in 2 s
                if gen != self._gen:
                    return
                time.sleep(0.1)

    def _read(self, response, gen):
        buf = bytearray()
        count, window = 0, time.monotonic()
        while gen == self._gen:
            chunk = response.read1(65536)
            if not chunk:
                return
            buf += chunk
            latest = None
            while True:
                start = buf.find(b"\xff\xd8")
                end = buf.find(b"\xff\xd9", start + 2) if start >= 0 else -1
                if end < 0:
                    break
                latest = bytes(buf[start:end + 2])
                del buf[:end + 2]
                count += 1
                if self.on_frame:
                    self.on_frame(latest)
            if len(buf) > 8 * 1024 * 1024:
                buf.clear()
            now = time.monotonic()
            with self.lock:
                if gen != self._gen:
                    return
                if latest is not None:
                    self.frame, self.state = latest, "streaming"
                    self.seq += 1
                if now - window >= 1.0:
                    self.fps = int(round(count / (now - window)))
                    count, window = 0, now
