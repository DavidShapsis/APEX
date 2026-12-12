"""
tof_preview.py
--------------
The live depth view for the dashboard and the apps: the ToF camera's depth
frames as a small, slow MJPEG stream, served by stream_server.py at /tof_feed.

Built to be cheap on the robot's Wi-Fi:
    * Off unless someone opens it. Nothing is encoded or sent while no client
      is viewing, and each client's stream ends when it closes the view.
    * The sensor's own resolution (240 x 180), never upscaled: the clients
      scale it up on their side.
    * PREVIEW_HZ frames per second at JPEG quality PREVIEW_QUALITY, about
      8-15 KB per frame, so roughly 50-75 KB/s per viewer. The webcam feed
      sends far more than that.
    * At most MAX_VIEWERS at once.

Colours follow Arducam's preview_depth.py (cv2.COLORMAP_RAINBOW), over 0 to
PREVIEW_MAX_CM: red = near, then orange, green, blue, violet = far. Black =
no return (low confidence, or out of range).

Pure functions plus one generator, no ROS, so it is testable on its own:
    python3 tof_preview.py --selftest
"""

import time

import numpy as np

PREVIEW_HZ = 5.0
PREVIEW_QUALITY = 70
PREVIEW_MAX_CM = 200.0       # colour scale; terrain only needs ~1.5 m
MAX_VIEWERS = 2


def encode_depth_jpeg(depth_cm, max_cm=PREVIEW_MAX_CM, quality=PREVIEW_QUALITY):
    """Depth image (cm, NaN = no return) -> JPEG bytes, or None if it fails."""
    import cv2
    d = np.asarray(depth_cm, dtype=np.float32)
    valid = np.isfinite(d)
    scaled = np.zeros(d.shape, np.uint8)
    scaled[valid] = np.clip(d[valid] * (255.0 / max_cm), 0, 255).astype(np.uint8)
    img = cv2.applyColorMap(scaled, cv2.COLORMAP_RAINBOW)
    img[~valid] = 0
    ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, int(quality)])
    return jpg.tobytes() if ok else None


def mjpeg_parts(source, hz=PREVIEW_HZ, should_stop=lambda: False, sleep=time.sleep,
                clock=time.monotonic):
    """MJPEG parts for /tof_feed, in the same format as stream_server's
    /video_feed (so every client's existing MJPEG reader works unchanged).

    source(): returns (depth_cm, frame_time) of the newest frame, or
    (None, None). Only a NEW frame is encoded and sent, at most hz times a
    second, so a stalled camera sends nothing rather than a frozen picture.
    """
    period = 1.0 / hz
    last_t = None
    next_due = clock()
    while not should_stop():
        now = clock()
        if now < next_due:
            sleep(next_due - now)
            continue
        next_due = max(next_due + period, now)
        try:
            depth, t = source()
        except Exception:
            depth, t = None, None
        if depth is None or t == last_t:
            continue
        last_t = t
        jpg = encode_depth_jpeg(depth)
        if jpg:
            yield b'--frame\r\nContent-Type: image/jpeg\r\n\r\n' + jpg + b'\r\n'


class ViewerStream:
    """Wraps mjpeg_parts so the server's viewer slot is always given back.
    The web server calls close() when the response ends, including when the
    client disconnects before the first frame, where a plain generator's
    `finally` would never run."""

    def __init__(self, parts, release):
        self._parts = parts
        self._release = release
        self._released = False

    def __iter__(self):
        return self

    def __next__(self):
        return next(self._parts)

    def close(self):
        try:
            self._parts.close()
        finally:
            if not self._released:
                self._released = True
                self._release()


def _selftest():
    """Synthetic frames: a floor seen from the nose mount, sensor noise, a few
    no-return pixels. Checks the encoding, the rate limit and the byte rate."""
    rng = np.random.default_rng(0)
    rows = np.linspace(60.0, 160.0, 180, dtype=np.float32)[::-1, None]
    state = {"t": 0.0}

    def source():
        state["t"] += 1.0 / 30.0                     # camera at 30 fps
        d = rows * np.ones((1, 240), np.float32) + rng.normal(0, 1.0, (180, 240)).astype(np.float32)
        d[rng.random((180, 240)) < 0.03] = np.nan
        return d, state["t"]

    fake = {"now": 0.0}

    def clock():
        return fake["now"]

    def sleep(s):
        fake["now"] += s

    parts = mjpeg_parts(source, clock=clock, sleep=sleep)
    sizes = [len(next(parts)) for _ in range(25)]     # 5 s of stream
    elapsed = fake["now"]
    rate = sum(sizes) / elapsed
    ok = (all(s > 1000 for s in sizes) and 4.0 <= elapsed <= 5.2
          and parts and sizes[0] < 30000)
    print(f"{len(sizes)} frames in {elapsed:.1f} s (want {PREVIEW_HZ:.0f}/s), "
          f"{sum(sizes) / len(sizes) / 1024:.1f} KB/frame, {rate / 1024:.1f} KB/s per viewer")
    print("PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    import sys
    if "--selftest" in sys.argv:
        sys.exit(_selftest())
    print(__doc__)
