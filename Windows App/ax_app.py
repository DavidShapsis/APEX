"""The main window. App is composed from focused mixins, one per concern:

    LayoutMixin      ax_ui_layout.py
    DriveMixin       ax_ui_drive.py
    NavigateMixin    ax_ui_navigate.py
    SystemsMixin     ax_ui_systems.py
    SettingsMixin    ax_ui_settings.py

This file keeps the core: start-up, saved settings, theme, the connection to the
robot, commands, and shutdown. It plays the part of RobotStore.swift."""

import json
import os
import queue
import sys
import threading
import time
import tkinter as tk
from tkinter import ttk

import ax_media
import ax_models
import ax_net
import ax_widgets
from ax_config import (APP_NAME, VERSION, PALETTES, DEFAULT_LAYOUT, ASSETS, AUTO, APEX_SSID,
                       ui_font, mono_font)
from ax_ui_layout import LayoutMixin
from ax_ui_drive import DriveMixin
from ax_ui_navigate import NavigateMixin
from ax_ui_systems import SystemsMixin
from ax_ui_settings import SettingsMixin

BUTTON_KINDS = {  # kind -> (background, border, text), as palette keys
    "Normal": ("btn", "btn_line", "fg"), "Primary": ("accent", "accent_hi", None),
    "On": ("accent", "accent_hi", None), "Stop": ("stop_bg", "stop_line", "stop_fg"),
    "Off": ("btn", "btn_line", "muted"), "Degraded": ("deg_bg", "amber", "hold_fg"),
    "Go": ("go_bg", "go_line", "go_fg"), "Hold": ("hold_bg", "amber", "hold_fg"),
}


class App(LayoutMixin, DriveMixin, NavigateMixin, SystemsMixin, SettingsMixin, tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("{} {}".format(APP_NAME, VERSION))
        self.q = queue.Queue()
        self.settings_path = os.path.join(ax_media.app_dir(), "settings.json")
        self.settings = self._load_settings()

        # robot data
        self.status = ax_models.default_status()
        self.state_doc = None
        self.state_missing = False
        self.connection = "connecting"      # connecting, connected, disconnected
        self.last_update = None
        self.last_error = None
        self.active_host = None
        self.host = str(self.settings.get("host") or AUTO)
        self.direction = 0
        self.wifi = None
        self.logger = None
        self._steer_busy = False
        self._steer_next = None
        self._wifi_busy = False
        self._ui_alive = time.monotonic()
        self._minimised = False
        self._closing = False
        self._events_seen = set()

        # look
        self.theme = self.settings.get("theme", "night")
        if self.theme not in PALETTES:
            self.theme = "night"
        self.pal = PALETTES[self.theme]
        self.painted = {}          # widget -> {option: palette key}
        self.themed = []           # widgets with their own redraw()
        fam, mono = ui_font(), mono_font()
        self.fonts = {
            "small": (fam, 9), "norm": (fam, 10), "bold": (fam, 10, "bold"), "label": (fam, 9, "bold"),
            "title": (fam, 12, "bold"), "big": (fam, 28, "bold"), "state": (fam, 18, "bold"),
            "tile": (mono, 15, "bold"), "mono": (mono, 9), "pill": (mono, 8, "bold"),
            "button": (fam, 9, "bold"),
        }
        try:   # 1.333 = 96 dpi; Windows 125% / 150% scaling raises it
            self.ui_scale = max(1.0, float(self.tk.call("tk", "scaling")) / 1.3333)
        except (tk.TclError, ValueError):
            self.ui_scale = 1.0

        self.dark_var = tk.BooleanVar(value=self.theme == "night")
        self.robot_icon_var = tk.BooleanVar(value=bool(self.settings.get("robot_icon", False)))
        self.log_var = tk.BooleanVar(value=bool(self.settings.get("session_log", True)))
        self.layout = dict(DEFAULT_LAYOUT)
        for key in ("left_w", "right_w", "route_w"):
            self.layout[key] = int(DEFAULT_LAYOUT[key] * self.ui_scale)
        self.layout.update(self.settings.get("layout") or {})
        self.left_var = tk.BooleanVar(value=self.layout["left"])
        self.right_var = tk.BooleanVar(value=self.layout["right"])
        self.settings_win = None
        self.icons = {}
        self._load_icons()

        sw, sh = self.winfo_screenwidth(), self.winfo_screenheight()
        if self.settings.get("geometry"):
            self.geometry(self.settings["geometry"])
        else:
            self.geometry("{}x{}+0+0".format(min(1440, sw - 20), min(860, sh - 90)))
            if sys.platform == "win32":
                self.after(10, lambda: self.state("zoomed"))
        self.minsize(min(1120, sw - 20), min(640, sh - 90))

        self.stream = ax_net.MjpegStream()
        self.stream.on_frame = self._on_video_frame
        # Live depth view (/tof_feed): runs only while switched on in Systems.
        self.tof_stream = ax_net.MjpegStream()
        self.init_drive()
        self.init_navigate()
        self.build_window()
        ax_widgets.install_copy_support(self)   # right-click any text to copy it
        self.apply_theme()
        self._apply_icon()

        self.dark_var.trace_add("write", self._set_dark)
        self.robot_icon_var.trace_add("write", lambda *a: self._apply_icon())
        self.log_var.trace_add("write", self._set_logging)
        for var in (self.left_var, self.right_var):
            var.trace_add("write", self.apply_layout)
        self.bind("<Unmap>", self._on_map_change, add="+")
        self.bind("<Map>", self._on_map_change, add="+")
        self.protocol("WM_DELETE_WINDOW", self.on_close)

        self.poller = ax_net.Poller(self.q, self._should_poll)
        self.poller.set_hosts(ax_net.candidates(self.host, self.settings.get("last_good")))
        self.poller.start()
        self.log_event("{} {} ready. Looking for the robot.".format(APP_NAME, VERSION))
        self.after(50, self._drain)
        self.after(100, self._video_tick)
        self.after(300, self._wifi_tick)
        self.refresh_all()

    # ---------------------------------------------------------------- settings

    def _load_settings(self):
        try:
            with open(self.settings_path, "r", encoding="utf-8") as f:
                data = json.load(f)
            return data if isinstance(data, dict) else {}
        except Exception:
            return {}

    def _save_settings(self):
        try:
            self.capture_layout()
        except tk.TclError:
            pass
        self.settings.update(host=self.host, theme=self.theme, geometry=self.geometry(), layout=self.layout,
                             robot_icon=self.robot_icon_var.get(), session_log=self.log_var.get(),
                             map_layer=self.map.layer)
        try:
            with open(self.settings_path, "w", encoding="utf-8") as f:
                json.dump(self.settings, f, indent=2)
        except OSError:
            pass

    # ---------------------------------------------------------------- look

    def paint(self, widget, **roles):
        """Color widget from the palette now and again whenever the theme changes."""
        self.painted.setdefault(widget, {}).update(roles)
        try:
            widget.configure(**{opt: self.pal[key] for opt, key in roles.items()})
        except tk.TclError:
            pass
        return widget

    def apply_theme(self):
        p = self.pal
        self.configure(bg=p["bg"])
        st = ttk.Style(self)
        try:
            st.theme_use("clam")
        except tk.TclError:
            pass
        f = self.fonts
        st.configure(".", background=p["panel"], foreground=p["fg"], fieldbackground=p["well"],
                     bordercolor=p["line"], lightcolor=p["panel"], darkcolor=p["panel"], font=f["norm"])
        # plain buttons and check boxes (the update window uses these)
        st.configure("TButton", background=p["btn"], foreground=p["fg"], bordercolor=p["btn_line"],
                     lightcolor=p["btn"], darkcolor=p["btn"])
        for name in ("TButton", "TCheckbutton"):
            st.map(name, background=[("active", p["btn_hover"])], foreground=[("disabled", p["disabled_fg"])])
        st.configure("TCheckbutton", indicatorbackground=p["well"], indicatorforeground=p["fg"])
        for kind, (bg, border, fg) in BUTTON_KINDS.items():
            name = kind + ".TButton"
            text = p[fg] if fg else "#ffffff"
            hover = p["btn_hover"] if bg == "btn" else p["accent_hi"] if bg == "accent" else p[bg]
            st.configure(name, background=p[bg], foreground=text, bordercolor=p[border], lightcolor=p[bg],
                         darkcolor=p[bg], font=f["button"], padding=(6, 5), anchor="center", focuscolor=p[border])
            st.map(name,
                   background=[("disabled", p["btn"]), ("pressed", p["btn_line"]), ("active", hover)],
                   lightcolor=[("disabled", p["btn"]), ("pressed", p["btn_line"]), ("active", hover)],
                   darkcolor=[("disabled", p["btn"]), ("pressed", p["btn_line"]), ("active", hover)],
                   foreground=[("disabled", p["disabled_fg"])],
                   bordercolor=[("disabled", p["line"])])
            st.configure("Tall." + name, padding=(6, 11))
        st.configure("TEntry", fieldbackground=p["well"], foreground=p["fg"], insertcolor=p["fg"],
                     bordercolor=p["btn_line"], lightcolor=p["well"])
        st.configure("Bad.TEntry", bordercolor=p["amber"], lightcolor=p["amber"])
        st.map("TEntry", fieldbackground=[("readonly", p["well"])])
        st.configure("TCombobox", fieldbackground=p["well"], background=p["panel2"], foreground=p["fg"],
                     arrowcolor=p["fg"])
        st.map("TCombobox", fieldbackground=[("readonly", p["well"])], foreground=[("readonly", p["fg"])])
        self.option_add("*TCombobox*Listbox.background", p["well"])
        self.option_add("*TCombobox*Listbox.foreground", p["fg"])
        st.configure("TScrollbar", background=p["panel2"], troughcolor=p["well"], arrowcolor=p["muted"],
                     bordercolor=p["line"], lightcolor=p["panel2"], darkcolor=p["panel2"])
        st.map("TScrollbar", background=[("active", p["btn_hover"])])
        st.configure("TNotebook", background=p["bg"], borderwidth=0)
        st.configure("TNotebook.Tab", background=p["panel2"], foreground=p["muted"], padding=(12, 4))
        st.map("TNotebook.Tab", background=[("selected", p["panel"])], foreground=[("selected", p["fg"])])
        st.configure("Treeview", background=p["well"], fieldbackground=p["well"], foreground=p["fg"],
                     rowheight=int(20 * self.ui_scale), font=f["mono"])
        st.configure("Treeview.Heading", background=p["panel2"], foreground=p["fg"])
        for widget, roles in list(self.painted.items()):
            try:
                widget.configure(**{opt: p[key] for opt, key in roles.items()})
            except tk.TclError:
                self.painted.pop(widget, None)
        alive = []
        for w in self.themed:
            try:
                if w.winfo_exists():
                    w.redraw()
                    alive.append(w)
            except tk.TclError:
                pass
        self.themed = alive
        self.theme_text_tags()
        self.map.refresh()

    def _set_dark(self, *_):
        self.theme = "night" if self.dark_var.get() else "day"
        self.pal = PALETTES[self.theme]
        self.apply_theme()
        self.refresh_all()

    def _load_icons(self):
        for name in ("logo", "robot"):
            for n in (16, 32, 48, 256):
                path = os.path.join(ASSETS, "{}_{}.png".format(name, n))
                if os.path.isfile(path):
                    try:
                        self.icons[(name, n)] = tk.PhotoImage(master=self, file=path)
                    except tk.TclError:
                        pass

    def _apply_icon(self):
        name = "robot" if self.robot_icon_var.get() else "logo"
        images = [self.icons[(name, n)] for n in (256, 48, 32, 16) if (name, n) in self.icons]
        if images:
            self.iconphoto(True, *images)
        ico = os.path.join(ASSETS, name + ".ico")
        if sys.platform == "win32" and os.path.isfile(ico):
            try:
                self.iconbitmap(default=ico)
            except tk.TclError:
                pass
        if (name, 32) in self.icons:
            self.logo_lbl.configure(image=self.icons[(name, 32)])

    # ---------------------------------------------------------------- connection

    def _should_poll(self):
        """Called from the poller thread. See Poller: polls are the robot's heartbeat."""
        return not self._minimised and not self._closing and time.monotonic() - self._ui_alive < 2.5

    def _on_map_change(self, event):
        if event.widget is self:
            self._minimised = self.state() == "iconic"
            if self._minimised:
                if self.recorder is not None:
                    self.stop_recording()
                self.stream.set(None)
                self.tof_stream.set(None)
            else:
                self._ui_alive = time.monotonic()
                self.poller.poke()

    @property
    def connected(self):
        return self.connection == "connected"

    def client_url(self):
        return ax_net.base_url(self.active_host) if self.active_host else None

    def set_host(self, raw):
        value = (raw or "").strip() or AUTO
        if value.lower() == AUTO:
            value = AUTO
        elif ax_net.base_url(value) is None:
            self.toast("\"{}\" is not a valid address".format(value))
            return False
        self.host = value
        self.status = ax_models.default_status()
        self.state_doc, self.state_missing = None, False
        self.connection, self.active_host, self.last_update = "connecting", None, None
        self._end_log()
        self.waypoints_loaded = False
        self.poller.set_hosts(ax_net.candidates(value, self.settings.get("last_good")))
        self.log_event("Address: " + ("automatic" if value == AUTO else value))
        self.refresh_all()
        return True

    def retry_now(self):
        self.poller.poke()

    def wifi_button(self):
        """Join APEXWifi if Windows already knows it, otherwise open Wi-Fi settings."""
        if sys.platform != "win32":
            self.toast("Join the {} network, then wait a few seconds.".format(APEX_SSID))
            return
        self.toast("Trying to join {}...".format(APEX_SSID), good=True)

        def work():
            self.q.put(("wifi_join", None, ax_net.connect_apex_wifi()))
        threading.Thread(target=work, daemon=True).start()

    def _wifi_tick(self):
        if not self._wifi_busy and not self._closing:
            self._wifi_busy = True
            threading.Thread(target=lambda: self.q.put(("wifi", None, ax_net.check_wifi())), daemon=True).start()
        self.after(4000, self._wifi_tick)

    # ---------------------------------------------------------------- messages from threads

    def _drain(self):
        self._ui_alive = time.monotonic()
        changed = False
        try:
            for _ in range(200):
                kind, gen, data = self.q.get_nowait()
                if gen is not None and gen != self.poller.generation:
                    continue
                changed = self._handle(kind, data) or changed
        except queue.Empty:
            pass
        if changed:
            self.refresh_all()
        if not self._closing:
            self.after(50, self._drain)

    def _handle(self, kind, data):
        if kind == "up":
            self.active_host = data
            self.settings["last_good"] = data
            self.log_event("Robot found at " + data, "good")
        elif kind == "status":
            if self.connection != "connected":
                self.log_event("Connected", "good")
                self._start_log()
            self.status, self.connection = data, "connected"
            self.last_update, self.last_error = time.time(), None
            self.waypoint_sync()
        elif kind == "state":
            self.state_doc, self.state_missing = data, False
            self._note_robot_events(data)
            if self.logger is not None:
                try:
                    self.logger.write(data)
                except OSError as e:
                    self.log_event("Session log stopped: {}".format(e), "bad")
                    self._end_log()
            self.show_state_tabs()
        elif kind == "state_missing":
            self.state_doc, self.state_missing = None, True
        elif kind == "down":
            self.last_error = data
            if self.connection == "connected":
                self.log_event("Connection lost: {}".format(data), "bad")
                self._end_log()
                self.waypoints_loaded = False
            elif self.connection == "connecting":
                self.log_event("Robot not reachable: {}".format(data), "warn")
            self.connection, self.active_host = "disconnected", None
        elif kind == "waypoints":
            self.load_waypoints(data)
        elif kind == "wifi":
            self._wifi_busy = False
            if self.wifi is None or self.wifi["on_apex"] != data["on_apex"]:
                self.log_event("This laptop is {} {}".format("on" if data["on_apex"] else "not on", APEX_SSID),
                               "good" if data["on_apex"] else "warn")
                self.poller.poke()
            self.wifi = data
        elif kind == "wifi_join":
            if data:
                self.toast("Joining {}. It reconnects by itself.".format(APEX_SSID), good=True)
            else:
                self.toast("Choose {} in the Wi-Fi settings window.".format(APEX_SSID))
                ax_net.open_wifi_settings()
        elif kind == "command":
            name, ok, error = data
            if not ok:
                self.toast(error or "The robot rejected that command.")
                self.log_event("{}: {}".format(name, error or "rejected"), "bad")
            self.poller.poke()
        elif kind == "route_sent":
            self.route_sent(*data)
        elif kind == "location":
            self.location_result(data)
        elif kind == "recorded":
            self.recording_saved(data)
        else:
            return False
        return True

    def _note_robot_events(self, doc):
        """STALL / CONTACT / ABORTED reports go into the Events log once each."""
        events = doc.get("events") if isinstance(doc, dict) else None
        for e in reversed(events or []):
            key = (e.get("time_unix"), e.get("kind"), e.get("leg"), e.get("joint"))
            if key not in self._events_seen:
                self._events_seen.add(key)
                self.log_event("Robot: {} {} {} at {}".format(
                    str(e.get("kind")).upper(), e.get("leg") or "", e.get("joint") or "",
                    ax_models.clock_text(e.get("time_unix"))), "warn" if e.get("kind") == "contact" else "bad")

    def _start_log(self):
        if self.logger is None and self.log_var.get():
            try:
                self.logger = ax_media.SessionLog()
            except OSError as e:
                self.log_event("Cannot create a session log: {}".format(e), "bad")

    def _end_log(self):
        if self.logger is not None:
            self.logger.close()
            self.logger = None

    def _set_logging(self, *_):
        if not self.log_var.get():
            self._end_log()
        elif self.connected:
            self._start_log()

    # ---------------------------------------------------------------- commands

    def command(self, path, form=None, name=None):
        """Send one command on its own thread so STOP never waits behind a poll."""
        base = self.client_url()
        if base is None:
            self.toast("Not connected to the robot.")
            return
        name = name or path.strip("/")
        self.log_event("Sent " + name + (" " + " ".join(map(str, form.values())) if form else ""), "muted")

        def work():
            try:
                ok, error, _ = ax_net.post(base, path, form=form)
            except Exception:
                ok, error = False, "Could not reach the robot."
            self.q.put(("command", None, (name, ok, error)))
        threading.Thread(target=work, daemon=True).start()

    def set_direction(self, angle):
        """At most one steering request in flight; the newest angle goes out last."""
        self.direction = max(-90, min(90, int(angle)))
        self.refresh_steering()
        if self._steer_busy:
            self._steer_next = self.direction
        else:
            self._send_steer(self.direction)

    def _send_steer(self, angle):
        base = self.client_url()
        if base is None:
            return
        self._steer_busy = True

        def work():
            try:
                ax_net.post(base, "/set_direction", form={"angle": angle})
            except Exception:
                pass
        thread = threading.Thread(target=work, daemon=True)
        thread.start()

        def wait():
            if thread.is_alive():
                self.after(20, wait)
                return
            self._steer_busy = False
            nxt, self._steer_next = self._steer_next, None
            if nxt is not None and nxt != angle:
                self._send_steer(nxt)
        self.after(20, wait)

    # ---------------------------------------------------------------- refresh and close

    def refresh_all(self):
        self.refresh_topbar()
        self.refresh_sidebar()
        self.refresh_drive()
        self.refresh_navigate()
        self.refresh_systems()
        self.refresh_settings()

    def on_close(self):
        if self._closing:
            return
        self._closing = True
        self._save_settings()
        self.poller.stop()
        self.stream.set(None)
        self.tof_stream.set(None)
        self._end_log()
        recorder, self.recorder = self.recorder, None
        if recorder is not None:
            self.withdraw()
            recorder.finish()
        self.destroy()
