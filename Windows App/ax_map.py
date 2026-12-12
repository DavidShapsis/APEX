"""A small slippy map on a Tk canvas: tiles, the route, numbered waypoints and
the robot arrow, with north-up and heading-up (Track) views. Map imagery needs
internet; without it the points and route still draw on a grid."""

import io
import math
import os
import queue
import threading
import time
import tkinter as tk
import urllib.request

from PIL import Image, ImageTk

from ax_config import VERSION, ui_font, mono_font
from ax_media import app_dir

TILE = 256
USER_AGENT = "APEXMissionControl/{} (+https://github.com/DavidShapsis/APEX)".format(VERSION)

# name -> (url, deepest tile level used, attribution)
LAYERS = {
    "Street": ("https://tile.openstreetmap.org/{z}/{x}/{y}.png", 19,
               "(c) OpenStreetMap contributors"),
    "Satellite (NJ)": ("https://maps.nj.gov/arcgis/rest/services/Basemap/Orthos_Natural_2020_NJ_WM/"
                       "MapServer/tile/{z}/{y}/{x}", 20, "NJ Office of GIS, 2020 imagery"),
}
CACHE_SECONDS = 30 * 86400        # the OpenStreetMap tile policy asks for 7 days or more
MIN_ZOOM, MAX_ZOOM = 3, 21
FIT_ZOOM, START_ZOOM = 19, 18
DEFAULT_CENTER = (41.0320, -74.0990)     # Saddle River, NJ


def to_world(lat, lon, zoom):
    lat = max(-85.05, min(85.05, lat))
    n = TILE * (2 ** zoom)
    x = (lon + 180.0) / 360.0 * n
    y = (1.0 - math.asinh(math.tan(math.radians(lat))) / math.pi) / 2.0 * n
    return x, y


def to_latlon(x, y, zoom):
    n = TILE * (2 ** zoom)
    lon = x / n * 360.0 - 180.0
    lat = math.degrees(math.atan(math.sinh(math.pi * (1.0 - 2.0 * y / n))))
    return lat, lon


class TileLoader:
    """Two worker threads, a disk cache and a small memory cache."""

    def __init__(self):
        self.memory = {}
        self.pending = set()
        self.failed = {}
        self.queue = queue.LifoQueue()
        self.changed = False
        for _ in range(2):
            threading.Thread(target=self._worker, daemon=True).start()

    def get(self, layer, z, x, y):
        key = (layer, z, x, y)
        img = self.memory.get(key)
        if img is None and key not in self.pending and time.monotonic() - self.failed.get(key, -1e9) > 60:
            self.pending.add(key)
            self.queue.put(key)
        return img

    def _worker(self):
        while True:
            key = self.queue.get()
            layer, z, x, y = key
            try:
                path = os.path.join(app_dir(), "tile_cache", layer.split()[0].lower(), str(z),
                                    "{}_{}.tile".format(x, y))
                data = None
                if os.path.isfile(path) and time.time() - os.path.getmtime(path) < CACHE_SECONDS:
                    with open(path, "rb") as f:
                        data = f.read()
                if data is None:
                    try:
                        req = urllib.request.Request(LAYERS[layer][0].format(z=z, x=x, y=y),
                                                     headers={"User-Agent": USER_AGENT})
                        with urllib.request.urlopen(req, timeout=6) as r:
                            data = r.read()
                        os.makedirs(os.path.dirname(path), exist_ok=True)
                        with open(path, "wb") as f:
                            f.write(data)
                    except Exception:
                        if not os.path.isfile(path):      # offline: use an old copy if there is one
                            raise
                        with open(path, "rb") as f:
                            data = f.read()
                img = Image.open(io.BytesIO(data)).convert("RGB")
                if len(self.memory) > 400:
                    self.memory.clear()
                self.memory[key] = img
                self.changed = True
            except Exception:
                self.failed[key] = time.monotonic()
            finally:
                self.pending.discard(key)


class TileMap(tk.Canvas):
    def __init__(self, app, master, on_add):
        super().__init__(master, highlightthickness=1, bd=0, height=200, width=300)
        self.app, self.on_add = app, on_add
        app.paint(self, highlightbackground="line", highlightcolor="line")
        self.loader = TileLoader()
        self.center = DEFAULT_CENTER
        self.zoom = 16
        self.layer = "Street"
        self.heading_up = 0.0           # bearing at the top of the screen
        self.tracking = False
        self.add_mode = False
        self.robot = None
        self.robot_heading = None
        self.points = []                # (number, lat, lon)
        self.active = -1
        self._photo = None
        self._base_key = None
        self._press = None
        self._dirty = True
        self.bind("<Configure>", lambda e: self.refresh())
        self.bind("<ButtonPress-1>", self._down)
        self.bind("<B1-Motion>", self._move)
        self.bind("<ButtonRelease-1>", self._up)
        self.bind("<MouseWheel>", lambda e: self.zoom_by(1 if e.delta > 0 else -1))
        self.bind("<Button-4>", lambda e: self.zoom_by(1))
        self.bind("<Button-5>", lambda e: self.zoom_by(-1))

    # ---- view control

    def refresh(self):
        self._dirty = True

    def zoom_by(self, step):
        self.zoom = max(MIN_ZOOM, min(MAX_ZOOM, self.zoom + step))
        self.refresh()
        return "break"

    def view(self, center, zoom=None, heading=0.0):
        self.center, self.heading_up = center, heading
        if zoom is not None:
            self.zoom = zoom
        self.refresh()

    def set_data(self, robot, heading, points, active):
        data = (robot, heading, points, active)
        if data != (self.robot, self.robot_heading, self.points, self.active):
            self.robot, self.robot_heading, self.points, self.active = data
            self.refresh()

    # ---- screen <-> world

    def _screen(self, lat, lon):
        cx, cy = to_world(self.center[0], self.center[1], self.zoom)
        x, y = to_world(lat, lon, self.zoom)
        dx, dy, h = x - cx, y - cy, math.radians(self.heading_up)
        return (self.winfo_width() / 2 + dx * math.cos(h) + dy * math.sin(h),
                self.winfo_height() / 2 - dx * math.sin(h) + dy * math.cos(h))

    def _latlon(self, sx, sy):
        dx, dy = sx - self.winfo_width() / 2, sy - self.winfo_height() / 2
        h = math.radians(self.heading_up)
        cx, cy = to_world(self.center[0], self.center[1], self.zoom)
        return to_latlon(cx + dx * math.cos(h) - dy * math.sin(h),
                         cy + dx * math.sin(h) + dy * math.cos(h), self.zoom)

    # ---- mouse

    def _down(self, e):
        self._press = (e.x, e.y, to_world(self.center[0], self.center[1], self.zoom), False)

    def _move(self, e):
        if self._press is None:
            return
        x0, y0, (cx, cy), dragged = self._press
        dx, dy = e.x - x0, e.y - y0
        if not dragged and abs(dx) + abs(dy) < 5:
            return
        self._press = (x0, y0, (cx, cy), True)
        if self.tracking:           # Track keeps the camera on the robot
            return
        h = math.radians(self.heading_up)
        self.center = to_latlon(cx - (dx * math.cos(h) - dy * math.sin(h)),
                                cy - (dx * math.sin(h) + dy * math.cos(h)), self.zoom)
        self.refresh()

    def _up(self, e):
        press, self._press = self._press, None
        if press and not press[3] and self.add_mode:
            self.on_add(*self._latlon(e.x, e.y))

    # ---- drawing

    def tick(self):
        """Redraw if anything changed. Called by the window while the map is visible."""
        if self.loader.changed:
            self.loader.changed = False
            self._base_key = None
            self._dirty = True
        if self._dirty:
            self._dirty = False
            self._draw()

    def _base(self, w, h):
        """Tile mosaic for the current view, rotated when heading-up."""
        side = int(math.hypot(w, h)) + 4 if self.heading_up else max(w, h)
        bw, bh = (side, side) if self.heading_up else (w, h)
        p = self.app.pal
        img = Image.new("RGB", (bw, bh), p["well"])
        cx, cy = to_world(self.center[0], self.center[1], self.zoom)
        _, deepest, _ = LAYERS[self.layer]
        z = min(self.zoom, deepest)
        scale = 2 ** (self.zoom - z)          # enlarge the deepest tiles past their level
        size = TILE * scale
        left, top = cx - bw / 2.0, cy - bh / 2.0
        for tx in range(int(left // size), int((left + bw) // size) + 1):
            for ty in range(int(top // size), int((top + bh) // size) + 1):
                if not (0 <= tx < 2 ** z and 0 <= ty < 2 ** z):
                    continue
                tile = self.loader.get(self.layer, z, tx, ty)
                if tile is None:
                    continue
                if scale != 1:
                    tile = tile.resize((size, size), Image.BILINEAR)
                img.paste(tile, (int(round(tx * size - left)), int(round(ty * size - top))))
        if self.heading_up:
            img = img.rotate(self.heading_up, resample=Image.BILINEAR, fillcolor=p["well"])
            ox, oy = (bw - w) // 2, (bh - h) // 2
            img = img.crop((ox, oy, ox + w, oy + h))
        return img

    def _draw(self):
        w, h = self.winfo_width(), self.winfo_height()
        if w < 40 or h < 40:
            return
        p = self.app.pal
        self.delete("all")
        key = (w, h, self.center, self.zoom, self.heading_up, self.layer, p["well"])
        if key != self._base_key or self._photo is None:
            self._base_key = key
            self._photo = ImageTk.PhotoImage(self._base(w, h), master=self)
        self.create_image(0, 0, image=self._photo, anchor="nw")
        coords = [self._screen(lat, lon) for _, lat, lon in self.points]
        if len(coords) >= 2:
            self.create_line(*[v for xy in coords for v in xy], fill=p["accent_hi"], width=3, dash=(8, 5))
        for (number, _, _), (x, y) in zip(self.points, coords):
            on = number - 1 == self.active
            self.create_oval(x - 12, y - 12, x + 12, y + 12, fill=p["accent_hi"] if on else "#1e1e24",
                             outline="#ffffff" if on else p["accent_hi"], width=2)
            self.create_text(x, y, text=str(number), fill="#ffffff", font=(mono_font(), 9, "bold"))
        if self.robot is not None:
            x, y = self._screen(*self.robot)
            self.create_oval(x - 18, y - 18, x + 18, y + 18, outline=p["accent_hi"], width=2)
            if self.robot_heading is None:
                self.create_oval(x - 6, y - 6, x + 6, y + 6, fill="#ffffff", outline=p["accent"])
            else:
                a = math.radians(self.robot_heading - self.heading_up)
                pts = []
                for px, py in ((0, -14), (9, 10), (0, 5), (-9, 10)):
                    pts += [x + px * math.cos(a) - py * math.sin(a), y + px * math.sin(a) + py * math.cos(a)]
                self.create_polygon(*pts, fill="#ffffff", outline=p["accent"], width=2)
        self._text_box(w - 4, h - 4, LAYERS[self.layer][2], "se")
        meters = 40075016.686 * math.cos(math.radians(self.center[0])) / (TILE * 2 ** self.zoom)
        span = next((v for v in (1, 2, 5, 10, 20, 50, 100, 200, 500, 1000, 2000, 5000, 10000, 50000, 200000)
                     if v / meters >= 60), 500000)
        px = span / meters
        self.create_rectangle(6, 6, 18 + px, 28, fill="#000000", outline="")
        self.create_line(12, 22, 12 + px, 22, fill="#ffffff", width=2)
        self.create_text(12, 13, anchor="w", fill="#ffffff", font=(ui_font(), 8),
                         text="{} km".format(span // 1000) if span >= 1000 else "{} m".format(span))

    def _text_box(self, x, y, text, anchor):
        item = self.create_text(x, y, text=text, anchor=anchor, fill="#ffffff", font=(ui_font(), 8))
        box = self.create_rectangle(*self.bbox(item), fill="#000000", outline="")
        self.tag_lower(box, item)
