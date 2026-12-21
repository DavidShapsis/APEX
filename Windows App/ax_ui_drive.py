"""The Drive view (live feed with Snapshot and Record, full screen video) and the
CONTROLS panel (steering, startup, hold in place)."""

import datetime
import io
import threading
import tkinter as tk
from tkinter import messagebox, ttk

from PIL import Image, ImageTk

import ax_media
import ax_models
from ax_config import LEG_NAMES
from ax_widgets import Card, DirectionSlider, Pill, frame, label, put, wrapping

STEER_INFO = ("Turn command. LEFT and RIGHT are 45° presets: a moderate arc that keeps about half the "
              "forward speed. Use the slider for anything else. A small angle keeps most of the forward "
              "speed, and the ±90° ends are a spin in place. The robot only responds once it is "
              "walking (Home all four legs, then STAND, then GO). NAV MODE hands steering to autonomous "
              "GPS waypoint following.")
STARTUP_INFO = ("Position each leg by hand (hip roll 90°, knee locked 180°, hip pitch 0°), then "
                "press its Home button. Then STAND, then GO.\n\nSTOP cuts motor power but keeps encoder "
                "tracking, so re-homing is not needed to resume. It does NOT lower the robot first. Only use "
                "it when the robot is off the ground or supported.\n\nPressing STAND while WALKING stops the "
                "walk and settles into the stand pose with the legs still powered. Use that, not STOP, to "
                "halt a robot that is on its feet.")
REHOME_TEXT = ("This leg is already homed, and Stop does not lose that. Homing again tells the robot the "
               "leg is in the home pose NOW. If it is not, the next Stand moves it wrongly.\n\n"
               "Is it in the home pose?")


def enable(widget, on):
    put(widget, state="normal" if on else "disabled")


class ControlSet:
    """Steering and motion buttons. Built twice: the right panel and full screen video."""

    def __init__(self, app, parent, compact=False):
        self.app, self.compact = app, compact
        self.home = []
        self.hold = self.number = None
        if not compact:
            steer = Card(app, parent, "Steering", STEER_INFO)
            steer.pack(fill="x", padx=6, pady=(4, 4))
            body = steer.body
            self.number = label(app, body, "0°", font="state")
            self.number.pack()
        else:
            body = parent
        row = frame(app, body)
        row.pack(fill="x")
        if compact:
            self.number = label(app, row, "0°", font="bold", width=5)
            self.number.pack(side="left")
        label(app, row, "-90", fg="muted", font="mono").pack(side="left")
        label(app, row, "+90", fg="muted", font="mono").pack(side="right")
        self.slider = DirectionSlider(app, row, app.set_direction)
        self.slider.pack(side="left", fill="x", expand=True, padx=4)
        presets = frame(app, body)
        presets.pack(fill="x", pady=(4, 0))
        self.presets = []
        for i, (text, angle) in enumerate((("LEFT 45°", -45), ("FWD", 0), ("RIGHT 45°", 45))):
            presets.columnconfigure(i, weight=1, uniform="p")
            btn = ttk.Button(presets, text=text, command=lambda a=angle: app.set_direction(a))
            btn.grid(row=0, column=i, sticky="ew", padx=2)
            self.presets.append((btn, angle))
        self.note = None
        if not compact:
            self.note = wrapping(label(app, body, "", fg="muted", font="small"))
            self.note.pack(fill="x", pady=(2, 0))
            start = Card(app, parent, "Startup", STARTUP_INFO)
            start.pack(fill="x", padx=6, pady=(0, 6))
            body = start.body
            grid = frame(app, body)
            grid.pack(fill="x")
            for leg, name in enumerate(LEG_NAMES):
                grid.columnconfigure(leg, weight=1, uniform="h")
                btn = ttk.Button(grid, text="Home " + name, width=4,
                                 command=lambda i=leg: self._home(i))
                btn.grid(row=0, column=leg, sticky="ew", padx=2)
                self.home.append(btn)
        motion = frame(app, body)
        motion.pack(fill="x", pady=(6, 0))
        for i in range(3):
            motion.columnconfigure(i, weight=1, uniform="m")
        self.stand = ttk.Button(motion, text="STAND", command=lambda: app.command("/stand"))
        self.go = ttk.Button(motion, text="GO", command=lambda: app.command("/go"))
        self.stop = ttk.Button(motion, text="STOP", command=lambda: app.command("/stop"))
        for i, btn in enumerate((self.stand, self.go, self.stop)):
            btn.grid(row=0, column=i, sticky="ew", padx=2)
        if not compact:
            self.hold = ttk.Button(body, text="Hold in place: off", command=self._toggle_hold)
            self.hold.pack(fill="x", padx=2, pady=(6, 0))

    def _home(self, leg):
        # The first Home needs no question; homing again can move a good zero.
        if self.app.status["homed"][leg] == 1 and not messagebox.askyesno(
                "Home {} again?".format(LEG_NAMES[leg]), REHOME_TEXT,
                default="no", icon="warning", parent=self.app):
            return
        self.app.command("/home_leg", {"leg": leg}, "home leg")

    def _held(self):
        return ax_models.dig(self.app.state_doc, "robot", "manual_hold") is True

    def _toggle_hold(self):
        # Sends the wanted state, not a toggle.
        self.app.command("/manual_hold", {"on": "0" if self._held() else "1"}, "hold in place")

    def refresh(self):
        app = self.app
        s, live = app.status, app.connected
        homed, standing, walking = ax_models.all_homed(s), s["standing"] == 1, s["walking"] == 1
        put(self.number, text="{}°".format(app.direction))
        self.slider.set(app.direction, live)
        for btn, angle in self.presets:
            enable(btn, live)
            put(btn, style="On.TButton" if app.direction == angle else "Normal.TButton")
        tall = "" if self.compact else "Tall."
        put(self.stand, style=tall + ("On" if standing and not walking else "Normal") + ".TButton")
        put(self.go, style=tall + "Primary.TButton", text="WALKING" if walking else "GO")
        put(self.stop, style=tall + "Stop.TButton")
        enable(self.stand, live and homed)
        enable(self.go, live and homed and standing and not walking)
        enable(self.stop, live)
        for leg, btn in enumerate(self.home):
            done = s["homed"][leg] == 1
            put(btn, text=("✓ " if done else "Home ") + LEG_NAMES[leg],
                style="On.TButton" if done else "Normal.TButton")
            enable(btn, live and not standing and not walking)     # the robot refuses Home while up
        if self.hold is not None:
            held = self._held()
            put(self.hold, text="Hold in place: " + ("ON" if held else "off"),
                style="On.TButton" if held else "Normal.TButton")
            enable(self.hold, live)
        if self.note is not None:
            if s["nav_mode"] == 1:
                put(self.note, text="NAV MODE is on. GPS waypoint following is steering.")
            elif live and not walking:
                put(self.note, text="Steering takes effect once the robot is walking.")
            else:
                put(self.note, text="")


class FeedCanvas(tk.Canvas):
    """The live camera image plus its LIVE / REC badges and state text."""

    def __init__(self, app, master, border=True):
        super().__init__(master, highlightthickness=1 if border else 0, bd=0, bg="#000000", height=120,
                         width=160)
        self.app = app
        if border:
            app.paint(self, highlightbackground="line", highlightcolor="line")
        self._key = None
        self._photo = None
        self._decoded = (None, None)

    def draw(self):
        stream = self.app.stream
        w, h = self.winfo_width(), self.winfo_height()
        if w < 20 or h < 20:
            return
        rec = self.app.recorder is not None
        key = (stream.seq, stream.state, stream.fps, rec, w, h, self.app.connected)
        if key == self._key:
            return
        self._key = key
        self.delete("all")
        jpeg = stream.frame
        if jpeg is not None:
            try:
                if self._decoded[0] is not jpeg:
                    self._decoded = (jpeg, Image.open(io.BytesIO(jpeg)).convert("RGB"))
                img = self._decoded[1]
                scale = min(w / img.width, h / img.height)
                size = (max(1, int(img.width * scale)), max(1, int(img.height * scale)))
                self._photo = ImageTk.PhotoImage(img.resize(size, Image.BILINEAR), master=self)
                self.create_image(w // 2, h // 2, image=self._photo)
            except (OSError, ValueError):
                pass
        if stream.state != "streaming":
            text = {"connecting": "Connecting to camera", "failed": "No video. Retrying",
                    "idle": "Waiting for the robot"}[stream.state]
            self.create_text(w // 2, h // 2, text=text, fill="#8b8b95", font=self.app.fonts["bold"])
        badges = (["LIVE  {} FPS".format(stream.fps)] if stream.state == "streaming" else []) + (
            ["REC"] if rec else [])
        x = 10
        for text in badges:
            item = self.create_text(x + 14, 16, text=text, anchor="w", fill="#ffffff", font=self.app.fonts["pill"])
            x0, y0, x1, y1 = self.bbox(item)
            box = self.create_rectangle(x0 - 16, y0 - 4, x1 + 6, y1 + 4, fill="#000000", outline="")
            self.tag_lower(box, item)
            self.create_oval(x0 - 11, 12, x0 - 4, 19, fill="#ff2a3a", outline="")
            x = x1 + 24


class DriveMixin:
    def init_drive(self):
        self.recorder = None
        self._finalising = False
        self.full_win = None

    def build_controls(self, parent):
        self.controls = ControlSet(self, parent)
        self.full_controls = None

    def build_drive_view(self, view):
        card = Card(self, view, "Live Feed")
        card.pack(fill="both", expand=True)
        buttons = frame(self, card.body)
        buttons.pack(side="bottom", fill="x", pady=(8, 0))
        self.snap_btn = ttk.Button(buttons, text="Snapshot", style="Normal.TButton", command=self.snapshot)
        self.rec_btn = ttk.Button(buttons, text="Record", style="Normal.TButton", command=self.toggle_recording)
        full = ttk.Button(buttons, text="Full screen video", style="Normal.TButton", command=self.open_full_video)
        for i, btn in enumerate((self.snap_btn, self.rec_btn, full)):
            buttons.columnconfigure(i, weight=1, uniform="c")
            btn.grid(row=0, column=i, sticky="ew", padx=3)
        self.feed = FeedCanvas(self, card.body)
        self.feed.pack(fill="both", expand=True)

    # ---------------------------------------------------------------- video

    def _video_tick(self):
        """Runs the stream only while something shows it, and redraws it (about 30 Hz)."""
        if self._closing:
            return
        wanted = (not self._minimised and self.connected and
                  (self.view == "Drive" or self.full_win is not None or self.recorder is not None))
        self.stream.set(self.client_url() + "/video_feed" if wanted else None)
        if self.recorder is not None and not wanted:
            self.stop_recording()
        # Depth view: only while switched on and the Systems view is showing.
        tof_wanted = (not self._minimised and self.connected and self.view == "Systems"
                      and getattr(self, "tof_view_on", False))
        self.tof_stream.set(self.client_url() + "/tof_feed" if tof_wanted else None)
        if tof_wanted:
            self.tof_canvas.draw()
        if not self._minimised:
            if self.full_win is not None:
                self.full_feed.draw()
            elif self.view == "Drive":
                self.feed.draw()
            if self.view == "Navigate":
                self.map.tick()
        self._refresh_capture()
        self.after(33, self._video_tick)

    def _on_video_frame(self, jpeg):
        recorder = self.recorder          # called on the stream thread
        if recorder is not None:
            recorder.add(jpeg)

    def _refresh_capture(self):
        streaming = self.stream.state == "streaming"
        rec = self.recorder
        if rec is not None:
            secs = int((datetime.datetime.now() - rec.started).total_seconds())
            text = "Stop {}:{:02d}".format(secs // 60, secs % 60)
        else:
            text = "Saving" if self._finalising else "Record"
        pairs = [(self.snap_btn, self.rec_btn)]
        if self.full_win is not None:
            pairs.append((self.full_snap, self.full_rec))
        for snap, record in pairs:
            enable(snap, streaming)
            enable(record, rec is not None or (streaming and not self._finalising))
            put(record, text=text, style="On.TButton" if rec is not None else "Normal.TButton")

    # ---------------------------------------------------------------- capture

    def snapshot(self):
        jpeg = self.stream.frame
        if jpeg is None or self.stream.state != "streaming":
            return
        try:
            path = ax_media.save_snapshot(jpeg)
        except OSError as e:
            self.toast("Could not save the photo: {}".format(e))
            return
        self.toast("Photo saved to Pictures\\APEX", good=True)
        self.log_event("Photo: " + path, "good")

    def toggle_recording(self):
        if self.recorder is not None:
            self.stop_recording()
        elif self.stream.state == "streaming" and not self._finalising:
            try:
                self.recorder = ax_media.Recorder()
            except Exception as e:
                self.toast("Could not start recording: {}".format(e))
                self.log_event("Recording failed: {}".format(e), "bad")

    def stop_recording(self):
        recorder, self.recorder = self.recorder, None
        if recorder is None:
            return
        self._finalising = True

        def work():
            try:
                path = recorder.finish()
            except Exception:
                path = None
            self.q.put(("recorded", None, path))
        threading.Thread(target=work, daemon=True).start()

    def recording_saved(self, path):
        self._finalising = False
        if path:
            self.toast("Video saved to Pictures\\APEX", good=True)
            self.log_event("Video: " + path, "good")
        else:
            self.toast("Nothing was recorded.")

    # ---------------------------------------------------------------- full screen video

    def open_full_video(self):
        if self.full_win is not None:
            return
        win = self.full_win = tk.Toplevel(self)
        win.title("APEX video")
        win.configure(bg="#000000")
        win.attributes("-fullscreen", True)
        top = frame(self, win)
        top.pack(side="top", fill="x")
        self.full_pills = [Pill(self, top, "") for _ in range(4)]
        for pill in self.full_pills:
            pill.pack(side="left", padx=(10, 0), pady=8)
        ttk.Button(top, text="Close (Esc)", style="Normal.TButton", command=self.close_full_video).pack(
            side="right", padx=10, pady=6)
        bottom = frame(self, win)
        bottom.pack(side="bottom", fill="x")
        capture = frame(self, bottom)
        capture.pack(side="right", fill="y", padx=14, pady=10)
        self.full_snap = ttk.Button(capture, text="Snapshot", style="Normal.TButton", command=self.snapshot,
                                    width=14)
        self.full_rec = ttk.Button(capture, text="Record", style="Normal.TButton", command=self.toggle_recording,
                                   width=14)
        self.full_snap.pack(fill="x", pady=2)
        self.full_rec.pack(fill="x", pady=2)
        middle = frame(self, bottom)
        middle.pack(side="left", fill="x", expand=True, padx=14, pady=10)
        self.full_controls = ControlSet(self, middle, compact=True)
        self.full_feed = FeedCanvas(self, win, border=False)
        self.full_feed.pack(fill="both", expand=True)
        win.bind("<Escape>", lambda e: self.close_full_video())
        win.protocol("WM_DELETE_WINDOW", self.close_full_video)
        win.focus_force()
        self.refresh_drive()

    def close_full_video(self):
        win, self.full_win, self.full_controls = self.full_win, None, None
        if win is not None:
            win.destroy()
        self.feed._key = None

    # ---------------------------------------------------------------- refresh

    def refresh_drive(self):
        s, live = self.status, self.connected
        banners = []
        if self.connection == "disconnected":
            where = ("This laptop is on APEXWifi, but nothing answers. Check that pi5_main.py is running."
                     if self.wifi and self.wifi["on_apex"]
                     else "Join the APEX Wi-Fi network (APEXWifi). If it still does not connect, check the "
                          "address in Settings.")
            banners.append(("Robot not reachable. " + where, "banner_red"))
        if live and not ax_models.all_homed(s):
            banners.append(("Not every leg is homed. STAND and GO stay disabled until all four are homed.",
                            "banner_red"))
        down = ax_models.offline_subsystems(s)
        if live and down:
            banners.append(("Running degraded: {} {} offline. Check the boot screen or the Pi console.".format(
                ", ".join(down), "is" if len(down) == 1 else "are"), "banner_amber"))
        if live and ax_models.pack_critical(s):
            banners.append(("Battery critical ({:.1f} V). Walking is stopped and GO is refused; the robot holds "
                            "its stand. Charge the battery.".format(s["pack_volts"]), "banner_red"))
        elif live and ax_models.pack_low(s):
            banners.append(("Battery low ({:.1f} V). Charge soon.".format(s["pack_volts"]), "banner_amber"))
        self.set_banners(banners)
        self.controls.refresh()
        if self.full_win is not None:
            self.full_controls.refresh()
            volts = s["pack_volts"]
            homed, standing, walking, pack = self.full_pills
            homed.set("HOMED {}/4".format(ax_models.homed_count(s)), live=ax_models.all_homed(s))
            standing.set("STANDING", live=s["standing"] == 1)
            walking.set("WALKING", live=s["walking"] == 1)
            pack.set("PACK --" if volts is None else "PACK {:.1f}V".format(volts),
                     tint="accent_hi" if ax_models.pack_critical(s) else
                     "amber" if ax_models.pack_low(s) else None)

    def refresh_steering(self):
        self.controls.refresh()
        if self.full_controls is not None:
            self.full_controls.refresh()
