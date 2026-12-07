"""The menu actions and the paged Settings window."""

import os
import sys
import time
import tkinter as tk
import webbrowser
from tkinter import messagebox, ttk

import ax_media
import ax_net
from ax_config import APP_NAME, VERSION, APEX_SSID, AUTO, AUTO_HOSTS, HERE
from ax_widgets import Rows, ToggleSwitch, frame, label, put, wrapping

PAGES = ("Robot", "Connection", "Display", "Layout", "Updates", "Paths and info")


def open_folder(path):
    os.makedirs(path, exist_ok=True)
    if sys.platform == "win32":
        os.startfile(path)
    else:
        webbrowser.open("file://" + path)


class SettingsMixin:
    # ---------------------------------------------------------------- menu actions

    def show_main_menu(self):
        b = self.menu_btn
        try:
            self.main_menu.tk_popup(b.winfo_rootx(), b.winfo_rooty() + b.winfo_height() + 2)
        finally:
            self.main_menu.grab_release()

    def open_updater(self):
        try:
            import apex_launcher
        except ImportError as e:
            messagebox.showerror("Update", "The updater is not available: {}".format(e), parent=self)
            return
        apex_launcher.open_update_window(self, on_restart=self.on_close)

    def open_dashboard(self):
        url = self.client_url()
        if url is None and self.host != AUTO:
            url = ax_net.base_url(self.host)
        webbrowser.open(url or "http://" + AUTO_HOSTS[0])

    def open_captures_folder(self):
        try:
            open_folder(ax_media.pictures_dir())
        except OSError as e:
            self.toast(str(e))

    def open_logs_folder(self):
        try:
            open_folder(os.path.join(ax_media.app_dir(), "logs"))
        except OSError as e:
            self.toast(str(e))

    # ---------------------------------------------------------------- window

    def open_settings(self, page="Robot"):
        if self.settings_win is not None and self.settings_win.winfo_exists():
            self.settings_win.lift()
            self.show_settings_page(page)
            return
        win = self.settings_win = tk.Toplevel(self)
        win.title("Settings")
        s = self.ui_scale
        win.geometry("{}x{}".format(int(700 * s), int(470 * s)))
        win.minsize(int(620 * s), int(420 * s))
        win.transient(self)
        self.paint(win, bg="panel")
        side = frame(self, win, bg="panel2")
        side.pack(side="left", fill="y")
        self.page_btns, self.pages = {}, {}
        for name in PAGES:
            btn = ttk.Button(side, text=name, width=16, command=lambda n=name: self.show_settings_page(n))
            btn.pack(fill="x", padx=8, pady=(8 if name == PAGES[0] else 2, 0))
            self.page_btns[name] = btn
        holder = frame(self, win)
        holder.pack(side="left", fill="both", expand=True, padx=16, pady=12)
        holder.columnconfigure(0, weight=1)
        holder.rowconfigure(0, weight=1)
        for name in PAGES:
            page_frame = frame(self, holder)
            page_frame.grid(row=0, column=0, sticky="nsew")
            label(self, page_frame, name, font="title", anchor="w").pack(fill="x", pady=(0, 8))
            self.pages[name] = page_frame
        self._page_robot(self.pages["Robot"])
        self._page_connection(self.pages["Connection"])
        self._page_display(self.pages["Display"])
        self._page_layout(self.pages["Layout"])
        self._page_updates(self.pages["Updates"])
        self._page_paths(self.pages["Paths and info"])
        win.bind("<Escape>", lambda e: win.destroy())
        self.show_settings_page(page)
        self.refresh_settings()

    def show_settings_page(self, name):
        self.pages[name].tkraise()
        for n, btn in self.page_btns.items():
            btn.configure(style="On.TButton" if n == name else "Off.TButton")

    def _note(self, parent, text):
        lbl = wrapping(label(self, parent, text, fg="muted", font="small"))
        lbl.pack(fill="x", pady=(0, 8))
        return lbl

    def _switch_row(self, parent, text, var):
        row = frame(self, parent)
        row.pack(fill="x", pady=4)
        label(self, row, text).pack(side="left")
        ToggleSwitch(self, row, var).pack(side="right")

    def _page_robot(self, page):
        self._note(page, "\"auto\" (the default) tries the Pi's APEXWifi address 10.42.0.1, then apex.local and "
                         "robodog.local, each on port 80 and port 5000, and remembers whichever one answers. "
                         "Any other address you type, such as 192.168.1.237:5000, is used exactly as entered.")
        self.host_var = tk.StringVar(master=self, value=self.host)
        entry = ttk.Entry(page, textvariable=self.host_var, font=self.fonts["mono"])
        entry.pack(fill="x", ipady=3)
        entry.bind("<Return>", lambda e: self._save_host())
        row = frame(self, page)
        row.pack(fill="x", pady=(8, 0))
        for text, value in (("auto", AUTO), ("10.42.0.1:5000", "10.42.0.1:5000"), ("apex.local", "apex.local")):
            ttk.Button(row, text=text, style="Normal.TButton",
                       command=lambda v=value: (self.host_var.set(v), self._save_host())).pack(side="left", padx=(0, 6))
        ttk.Button(row, text="Save", style="Primary.TButton", command=self._save_host).pack(side="right")
        ttk.Button(page, text="Open web dashboard in browser", style="Normal.TButton",
                   command=self.open_dashboard).pack(anchor="w", pady=(16, 0))
        self._note(page, "The original Mission Control page, for anything this app does not cover yet.")

    def _save_host(self):
        if self.set_host(self.host_var.get()):
            self.host_var.set(self.host)

    def _page_connection(self, page):
        self.conn_rows = Rows(self, page, ["State", "Server", "Last update", "Last error", "On " + APEX_SSID,
                                           "Wi-Fi name", "Laptop IP"])
        self.conn_rows.pack(fill="x")
        self.conn_note = self._note(page, "")
        row = frame(self, page)
        row.pack(fill="x")
        ttk.Button(row, text="Retry now", style="Normal.TButton", command=self.retry_now).pack(side="left")
        ttk.Button(row, text="Join " + APEX_SSID, style="Normal.TButton", command=self.wifi_button).pack(
            side="left", padx=6)
        ttk.Button(row, text="Windows Wi-Fi settings", style="Normal.TButton",
                   command=ax_net.open_wifi_settings).pack(side="left")
        self._switch_row(page, "Save a session log of /api/state (logs folder)", self.log_var)

    def _page_display(self, page):
        self._switch_row(page, "Dark theme", self.dark_var)
        self._switch_row(page, "Robot render icon (off: A.P.E.X. logo)", self.robot_icon_var)
        self._note(page, "The icon choice changes the window and taskbar icon while the app runs. The .exe file "
                         "itself keeps the A.P.E.X. logo.")

    def _page_layout(self, page):
        self._switch_row(page, "Status panel (left)", self.left_var)
        self._switch_row(page, "Controls and log panel (right)", self.right_var)
        self._note(page, "Drag the gaps between panels to resize them. F11 toggles full screen.")
        ttk.Button(page, text="Reset layout", style="Normal.TButton", command=self.reset_layout).pack(anchor="w")

    def _page_updates(self, page):
        self._note(page, "Update from repo downloads the newest app code from GitHub and runs it without "
                         "rebuilding the .exe. If the download fails to start, the built-in code runs instead. "
                         "This needs internet, so do it before joining " + APEX_SSID + ".")
        self.code_lbl = self._note(page, "")
        ttk.Button(page, text="Update from repo...", style="Primary.TButton", command=self.open_updater).pack(
            anchor="w")
        launcher = sys.modules.get("apex_launcher")
        text = launcher.describe_current() if launcher else "Code: run from source"
        put(self.code_lbl, text=text)

    def _page_paths(self, page):
        try:
            captures = ax_media.pictures_dir()
        except OSError:
            captures = "unavailable"
        rows = (("App folder", ax_media.app_dir()), ("Code running from", HERE),
                ("Settings file", self.settings_path), ("Session logs", os.path.join(ax_media.app_dir(), "logs")),
                ("Photos and videos", captures))
        for name, value in rows:
            label(self, page, name.upper(), fg="muted", font="label", anchor="w").pack(fill="x")
            wrapping(label(self, page, value, font="mono")).pack(fill="x", pady=(0, 5))
        row = frame(self, page)
        row.pack(fill="x", pady=(4, 8))
        for text, cmd in (("Open captures", self.open_captures_folder), ("Open logs", self.open_logs_folder),
                          ("Open app folder", lambda: open_folder(ax_media.app_dir()))):
            ttk.Button(row, text=text, style="Normal.TButton", command=cmd).pack(side="left", padx=(0, 6))
        self._note(page, "{} {} for Windows. Talks to stream_server.py on the robot's Pi 5 over HTTP: polls /status "
                         "and /api/state once a second, streams /video_feed, and sends the same commands as the web "
                         "dashboard.".format(APP_NAME, VERSION))

    def refresh_settings(self):
        win = self.settings_win
        if win is None or not win.winfo_exists() or not hasattr(self, "conn_rows"):
            return
        rows, w = self.conn_rows, self.wifi or {}
        state, color = {"connected": ("Connected", "good"), "connecting": ("Connecting", "amber"),
                        "disconnected": ("Not reachable", "bad")}[self.connection]
        rows.set("State", state, color)
        rows.set("Server", self.client_url() or "--")
        rows.set("Last update", time.strftime("%H:%M:%S", time.localtime(self.last_update))
                 if self.last_update else "never")
        rows.set("Last error", str(self.last_error)[:60] if self.last_error else "--", "amber")
        on = w.get("on_apex")
        rows.set("On " + APEX_SSID, "--" if on is None else "Yes" if on else "No", "good" if on else "amber")
        rows.set("Wi-Fi name", w.get("ssid") or "--")
        rows.set("Laptop IP", w.get("ip") or "--")
        put(self.conn_note, text=(w["ssid_note"] + ".") if w.get("ssid_note") and not w.get("ssid") else "")
