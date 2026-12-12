"""
tof_viewer.py
-------------
Arducam ToF (B0410) live viewer for a headless Pi, viewed in a browser.

The camera code is Arducam's own example, unchanged in substance:
    github.com/ArduCAM/Arducam_tof_camera  example/python/preview_depth.py
open(CSI, 0) -> start(DEPTH) -> setControl(RANGE, MAX_DISTANCE) ->
r = getControl(RANGE) -> requestFrame(2000) -> depth * 255 / r ->
cv2.COLORMAP_RAINBOW -> black where confidence < 30 -> releaseFrame.

Added on top: an MJPEG stream so it works over SSH (no display needed), a
center-distance readout, and a once-a-second diagnostic line in the terminal
so a bad setup is obvious (range read back, depth spread, % valid pixels).

Run (inside the venv that has ArducamDepthCamera):
    sudo apt install -y python3-opencv
    python tof_viewer.py                 # then open http://pi4.local:8000
    python tof_viewer.py --range 2000    # near mode
    python tof_viewer.py --conf 0        # show every pixel, no confidence mask
"""

import argparse
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import ArducamDepthCamera as ac


def open_camera(max_distance):
    """Exactly Arducam's preview_depth.py setup. Returns (cam, info, r)."""
    print("Arducam Depth Camera viewer.")
    print("  SDK version:", ac.__version__)
    cam = ac.ArducamCamera()
    ret = cam.open(ac.Connection.CSI, 0)
    if ret != 0:
        raise SystemExit(f"Failed to open camera. Error code: {ret}")
    ret = cam.start(ac.FrameType.DEPTH)
    if ret != 0:
        cam.close()
        raise SystemExit(f"Failed to start camera. Error code: {ret}")
    cam.setControl(ac.Control.RANGE, max_distance)
    r = cam.getControl(ac.Control.RANGE)
    info = cam.getCameraInfo()
    print(f"  Camera resolution: {info.width}x{info.height}, device type: {info.device_type}")
    print(f"  RANGE asked {max_distance}, camera reports {r}")
    return cam, info, r


def render(depth_buf, confidence_buf, r, conf_min, scale):
    """Arducam's coloring, plus a center crosshair and its distance."""
    result = (depth_buf * (255.0 / r)).astype(np.uint8)
    result = cv2.applyColorMap(result, cv2.COLORMAP_RAINBOW)
    result = np.nan_to_num(result)
    result[confidence_buf < conf_min] = (0, 0, 0)

    h, w = depth_buf.shape
    big = cv2.resize(result, (w * scale, h * scale), interpolation=cv2.INTER_NEAREST)
    cy, cx = h // 2, w // 2
    patch_d = depth_buf[cy - 2:cy + 3, cx - 2:cx + 3]
    patch_c = confidence_buf[cy - 2:cy + 3, cx - 2:cx + 3]
    good = patch_d[patch_c >= conf_min]
    center = f"{np.median(good) / 10:.1f} cm" if good.size else "no return"
    X, Y = cx * scale, cy * scale
    cv2.drawMarker(big, (X, Y), (255, 255, 255), cv2.MARKER_CROSS, 24, 2)

    conf_img = cv2.normalize(confidence_buf, None, 0, 255, cv2.NORM_MINMAX).astype(np.uint8)
    conf_img = cv2.cvtColor(cv2.resize(conf_img, (w * scale, h * scale),
                                       interpolation=cv2.INTER_NEAREST), cv2.COLOR_GRAY2BGR)

    bar = np.full((44, big.shape[1] * 2, 3), 17, np.uint8)
    cv2.putText(bar, f"depth (0 .. {r} mm, black = confidence < {conf_min})   center: {center}",
                (10, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (230, 230, 230), 1, cv2.LINE_AA)
    img = np.vstack([np.hstack([big, conf_img]), bar])
    cv2.putText(img, "confidence", (big.shape[1] + 10, 24), cv2.FONT_HERSHEY_SIMPLEX,
                0.6, (230, 230, 230), 1, cv2.LINE_AA)
    return img, center


def main():
    ap = argparse.ArgumentParser(description="Arducam ToF browser viewer")
    ap.add_argument("--range", type=int, default=4000, choices=(2000, 4000),
                    help="MAX_DISTANCE in mm, as in Arducam's example (default 4000)")
    ap.add_argument("--conf", type=int, default=30, help="confidence mask (Arducam default 30)")
    ap.add_argument("--port", type=int, default=8000)
    ap.add_argument("--scale", type=int, default=3, help="image zoom (default 3)")
    args = ap.parse_args()

    cam, info, r = open_camera(args.range)
    if not r or r <= 0:
        print(f"  RANGE read back as {r}; scaling by {args.range} mm instead")
        r = args.range

    cond = threading.Condition()
    state = {"jpg": None, "n": 0}
    stop = threading.Event()

    def capture():
        n, last_print, frames_since = 0, time.monotonic(), 0
        while not stop.is_set():
            frame = cam.requestFrame(2000)
            if frame is None or not isinstance(frame, ac.DepthData):
                print("  no frame in 2 s")
                continue
            try:
                depth_buf = np.array(frame.depth_data, dtype=np.float32, copy=True)
                confidence_buf = np.array(frame.confidence_data, dtype=np.float32, copy=True)
            finally:
                cam.releaseFrame(frame)
            img, center = render(depth_buf, confidence_buf, r, args.conf, args.scale)
            ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 85])
            n += 1
            frames_since += 1
            with cond:
                state["jpg"], state["n"] = jpg.tobytes() if ok else state["jpg"], n
                cond.notify_all()
            now = time.monotonic()
            if now - last_print >= 1.0:
                valid = confidence_buf >= args.conf
                d = depth_buf[valid]
                print(f"  {frames_since / (now - last_print):4.1f} fps | valid "
                      f"{100 * valid.mean():5.1f}% | depth mm min/median/max "
                      + (f"{d.min():.0f}/{np.median(d):.0f}/{d.max():.0f}" if d.size else "-")
                      + f" | confidence median {np.median(confidence_buf):.0f}"
                      f" | center {center}")
                last_print, frames_since = now, 0

    page = (b"<!doctype html><meta charset=utf-8><title>ToF viewer</title>"
            b"<style>html,body{margin:0;height:100%;background:#111}"
            b"body{display:flex;align-items:center;justify-content:center}"
            b"img{max-width:100vw;max-height:100vh}</style>"
            b'<img src="/stream" alt="ToF depth">')

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def do_GET(self):
            try:
                if self.path in ("/", "/index.html"):
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html")
                    self.send_header("Content-Length", str(len(page)))
                    self.end_headers()
                    self.wfile.write(page)
                elif self.path == "/stream":
                    self.send_response(200)
                    self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                    self.send_header("Cache-Control", "no-store")
                    self.end_headers()
                    last = -1
                    while not stop.is_set():
                        with cond:
                            cond.wait_for(lambda: state["n"] != last, timeout=2)
                            jpg, last = state["jpg"], state["n"]
                        if jpg is None:
                            continue
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                         + str(len(jpg)).encode() + b"\r\n\r\n" + jpg + b"\r\n")
                else:
                    self.send_error(404)
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                pass

    server = ThreadingHTTPServer(("0.0.0.0", args.port), Handler)
    server.daemon_threads = True
    worker = threading.Thread(target=capture, daemon=True)
    worker.start()
    print(f"  viewer: http://{socket.gethostname()}.local:{args.port}   (Ctrl+C to quit)")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        server.server_close()
        worker.join(timeout=3)
        cam.stop()
        cam.close()


if __name__ == "__main__":
    main()
