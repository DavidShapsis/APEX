"""Builds the main window the way the rocket ground station does: a top bar, then
collapsible, resizable panels. STATUS on the left, the Drive / Navigate / Systems
views in the middle, CONTROLS and LOG on the right."""

import json
import time
import tkinter as tk
from tkinter import ttk

import ax_models
from ax_config import APP_NAME, APEX_SSID, AUTO, DEFAULT_LAYOUT, SUBSYSTEMS, OPTIONAL_SUBSYSTEMS
from ax_widgets import (IconButton, Pill, Rail, Rows, ScrollFrame, _popup, copy_text, frame, label,
                        make_copyable, put, wrapping)

VIEWS = ("Drive", "Navigate", "Systems")


class LayoutMixin:
    def build_window(self):
        self.view = "Drive"
        self._toast_job = None
        self._build_topbar()
        body = frame(self, self, bg="bg")
        body.pack(side="top", fill="both", expand=True, padx=8, pady=(6, 8))
        body.columnconfigure(1, weight=1)
        body.rowconfigure(0, weight=1)
        self.rail_left = Rail(self, body, "left", "STATUS", lambda: self.left_var.set(True))
        self.rail_left.grid(row=0, column=0, sticky="ns", padx=(0, 6))
        self.rail_right = Rail(self, body, "right", "CONTROLS AND LOG", lambda: self.right_var.set(True))
        self.rail_right.grid(row=0, column=2, sticky="ns", padx=(6, 0))
        self.hpane = self.paint(tk.PanedWindow(body, orient="horizontal", sashwidth=8, bd=0, sashrelief="flat",
                                               opaqueresize=True, showhandle=False), bg="bg")
        self.hpane.grid(row=0, column=1, sticky="nsew")
        self._build_sidebar()
        self._build_center()
        self._build_right()
        self.toast_lbl = tk.Label(self, font=self.fonts["bold"], padx=16, pady=9, bd=0, highlightthickness=2)
        self.toast_lbl.bind("<Button-1>", lambda e: self.toast_lbl.place_forget())
        self.apply_layout()
        self.show_view(self.view)

    # ---------------------------------------------------------------- top bar

    def _build_topbar(self):
        top = frame(self, self)
        top.pack(side="top", fill="x")
        inner = frame(self, top)
        inner.pack(fill="x", padx=10, pady=6)
        self.fullscreen_btn = IconButton(self, inner, "fullscreen", self.toggle_fullscreen, size=28)
        self.fullscreen_btn.pack(side="right")
        self.bind("<F11>", lambda e: self.toggle_fullscreen())
        self.bind("<Escape>", lambda e: getattr(self, "_fullscreen", False) and self.toggle_fullscreen())
        self.menu_btn = IconButton(self, inner, "menu", self.show_main_menu, size=28)
        self.menu_btn.pack(side="left", padx=(0, 8))
        self.logo_lbl = self.paint(tk.Label(inner, bd=0), bg="panel")
        self.logo_lbl.pack(side="left", padx=(0, 8))
        label(self, inner, APP_NAME, font="title").pack(side="left")
        self.host_lbl = label(self, inner, "", fg="accent_hi", cursor="hand2")
        self.host_lbl.pack(side="left", padx=(12, 16))
        self.host_lbl.bind("<Button-1>", lambda e: self.open_settings("Robot"))
        self.connect_btn = ttk.Button(inner, text="Connect", style="Primary.TButton", width=16,
                                      command=self.wifi_button)
        self.connect_btn.pack(side="left")
        self.link_dot = label(self, inner, "●", fg="amber", font="bold")
        self.link_dot.pack(side="left", padx=(12, 4))
        self.link_lbl = label(self, inner, "Looking for the robot", font="bold")
        self.link_lbl.pack(side="left")
        self.wifi_pill = Pill(self, inner, "WI-FI ...")
        self.wifi_pill.pack(side="left", padx=(14, 0))

        self.main_menu = tk.Menu(self, tearoff=0)
        self.main_menu.add_command(label="Update from repo", command=self.open_updater)
        self.main_menu.add_command(label="Settings", command=lambda: self.open_settings("Robot"))
        self.main_menu.add_command(label="Paths and info", command=lambda: self.open_settings("Paths and info"))
        self.main_menu.add_separator()
        self.main_menu.add_command(label="Open web dashboard", command=self.open_dashboard)
        self.main_menu.add_command(label="Open captures folder", command=self.open_captures_folder)
        self.main_menu.add_command(label="Open logs folder", command=self.open_logs_folder)

    def refresh_topbar(self):
        if self.host == AUTO:
            host = "auto: " + self.active_host if self.active_host else "auto address"
        else:
            host = self.host
        put(self.host_lbl, text=host)
        text, color = {"connected": ("Robot connected", "good"),
                       "connecting": ("Looking for the robot", "amber"),
                       "disconnected": ("Robot not reachable", "bad")}[self.connection]
        put(self.link_lbl, text=text)
        self.paint(self.link_dot, fg=color)
        w = self.wifi
        if w is None:
            self.wifi_pill.set("WI-FI ...")
        elif w["on_apex"]:
            self.wifi_pill.set("ON " + APEX_SSID.upper(), live=True)
        elif w["ssid"]:
            self.wifi_pill.set("ON " + w["ssid"][:20].upper(), tint="amber")
        else:
            self.wifi_pill.set("NOT ON APEXWIFI", tint="amber")
        # Join button: only useful while the robot cannot be reached and we are off its Wi-Fi.
        need = self.connection != "connected" and not (w and w["on_apex"])
        if need and not self.connect_btn.winfo_manager():
            self.connect_btn.pack(side="left", before=self.link_dot)
        elif not need and self.connect_btn.winfo_manager():
            self.connect_btn.pack_forget()

    # ---------------------------------------------------------------- left: status

    def _build_sidebar(self):
        left = self.left = frame(self, self.hpane)
        head = frame(self, left)
        head.pack(fill="x", padx=12, pady=(8, 4))
        label(self, head, "STATUS", fg="muted", font="label").pack(side="left")
        IconButton(self, head, "left", lambda: self.left_var.set(False)).pack(side="right")
        scroll = ScrollFrame(self, left, bg="panel")
        scroll.pack(fill="both", expand=True)
        box = frame(self, scroll.inner)
        box.pack(fill="x", padx=12, pady=(0, 10))

        self.state_lbl = label(self, box, "NO DATA", fg="muted", bg="panel2", font="state", pady=6)
        self.state_lbl.pack(fill="x")
        pills = frame(self, box)
        pills.pack(fill="x", pady=(8, 0))
        self.pill_homed = Pill(self, pills, "HOMED 0/4")
        self.pill_standing = Pill(self, pills, "STANDING")
        self.pill_walking = Pill(self, pills, "WALKING")
        for pill in (self.pill_homed, self.pill_standing, self.pill_walking):
            pill.pack(side="left", padx=(0, 5))
        label(self, box, "BATTERY PACK", fg="muted", font="label").pack(anchor="w", pady=(10, 0))
        self.pack_lbl = label(self, box, "--", font="big", anchor="w")
        self.pack_lbl.pack(fill="x")
        self.pack_sub = label(self, box, "", fg="muted", font="small", anchor="w")
        self.pack_sub.pack(fill="x")
        self.side_rows = Rows(self, box, ["5 V rail", "GPS", "Satellites", "Heading", "Roll", "Pitch",
                                          "Pi CPU", "Last update"], title="Robot")
        self.side_rows.pack(fill="x")
        self.side_health = Rows(self, box, SUBSYSTEMS, title="Subsystems")
        self.side_health.pack(fill="x")
        self.side_net = Rows(self, box, ["Wi-Fi", "Laptop IP", "Server"], title="Network")
        self.side_net.pack(fill="x")
        self.net_note = label(self, box, "", fg="muted", font="small")
        wrapping(self.net_note)
        self.net_note.pack(fill="x", pady=(4, 0))

    def refresh_sidebar(self):
        s, live = self.status, self.connected
        if not live:
            text, color = "NO DATA", "muted"
        elif ax_models.pack_critical(s):
            text, color = "BATTERY CRITICAL", "bad"
        elif s["walking"] == 1:
            text, color = "WALKING", "accent_hi"
        elif s["standing"] == 1:
            text, color = "STANDING", "good"
        elif ax_models.all_homed(s):
            text, color = "HOMED", "good"
        else:
            text, color = "NOT HOMED", "amber"
        put(self.state_lbl, text=text)
        self.paint(self.state_lbl, fg=color)
        self.pill_homed.set("HOMED {}/4".format(ax_models.homed_count(s)), live=ax_models.all_homed(s))
        self.pill_standing.set("STANDING", live=s["standing"] == 1)
        self.pill_walking.set("WALKING", live=s["walking"] == 1)

        volts = s["pack_volts"] if live else None
        put(self.pack_lbl, text=ax_models.fmt(volts, 1, " V"))
        self.paint(self.pack_lbl, fg="muted" if volts is None else "accent_hi" if ax_models.pack_critical(s)
                   else "amber" if ax_models.pack_low(s) else "fg")
        put(self.pack_sub, text="" if volts is None else "{:.2f} V per cell (3S)".format(volts / 3))

        doc = self.state_doc if live else None
        rows, gps = self.side_rows, s["gps"]
        power = ax_models.dig(doc, "power") or {}
        rows.set("5 V rail", "{:.2f} V  {:.2f} A".format(power["rail_5v_volts"], power["rail_5v_amps"])
                 if power.get("valid") and power.get("rail_5v_volts") is not None
                 and power.get("rail_5v_amps") is not None else "--")
        rows.set("GPS", "--" if not live else "Fix" if ax_models.gps_coordinate(s) else "No fix",
                 "good" if ax_models.gps_coordinate(s) else "amber")
        rows.set("Satellites", str(gps["sats"]) if live else "--")
        rows.set("Heading", "{:.0f}° {}".format(gps["heading"], ax_models.compass_point(gps["heading"]))
                 if live and gps["heading"] is not None else "--")
        imu = ax_models.dig(doc, "imu") or {}
        for name, key in (("Roll", "roll_deg"), ("Pitch", "pitch_deg")):
            value = imu.get(key) if imu.get("valid") else None
            rows.set(name, "--" if value is None else "{:+.1f}°".format(value))
        temp = ax_models.dig(doc, "pi", "cpu_temp_c")
        rows.set("Pi CPU", ax_models.fmt(temp, 1, " °C"),
                 "fg" if temp is None or temp < 70 else "amber" if temp < 80 else "bad")
        rows.set("Last update", time.strftime("%H:%M:%S", time.localtime(self.last_update))
                 if self.last_update else "--")
        for i, name in enumerate(SUBSYSTEMS):
            up = ax_models.subsystem_up(s, i)
            self.side_health.set(name, ax_models.subsystem_text(name, up) if live else "--",
                                 "good" if up else ("fg" if name in OPTIONAL_SUBSYSTEMS else "amber"))
        w = self.wifi or {}
        on = w.get("on_apex")
        self.side_net.set("Wi-Fi", w.get("ssid") or (APEX_SSID + " (by IP)" if w.get("on_subnet") else "--"),
                          "good" if on else "amber")
        self.side_net.set("Laptop IP", w.get("ip") or "--")
        self.side_net.set("Server", self.client_url().split("//")[1] if self.client_url() else "--")
        note = ""
        if w and w.get("ssid") is None and w.get("ssid_note"):
            note = w["ssid_note"] + "."
        put(self.net_note, text=note)

    # ---------------------------------------------------------------- center: views

    def _build_center(self):
        center = self.center = frame(self, self.hpane)
        tabs = frame(self, center)
        tabs.pack(fill="x", padx=8, pady=(6, 0))
        self.tab_btns = {}
        for name in VIEWS:
            btn = ttk.Button(tabs, text=name.upper(), width=12, command=lambda n=name: self.show_view(n))
            btn.pack(side="left", padx=(0, 4))
            self.tab_btns[name] = btn
        self.banner_box = frame(self, center)
        self.banner_box.pack(fill="x", padx=8, pady=(4, 0))
        self.banners = []
        for _ in range(4):
            lbl = label(self, self.banner_box, "", bg="banner_red", font="bold", padx=10, pady=5)
            lbl.configure(fg="#ffffff", justify="left", anchor="w")
            self.banners.append(lbl)
        self.banner_box.bind("<Configure>", lambda e: [b.configure(wraplength=max(200, e.width - 24))
                                                       for b in self.banners])
        holder = frame(self, center, bg="bg")
        holder.pack(fill="both", expand=True, padx=8, pady=8)
        holder.columnconfigure(0, weight=1)
        holder.rowconfigure(0, weight=1)
        self.views = {name: frame(self, holder, bg="bg") for name in VIEWS}
        for view in self.views.values():
            view.grid(row=0, column=0, sticky="nsew")
        self.build_drive_view(self.views["Drive"])
        self.build_navigate_view(self.views["Navigate"])
        self.build_systems_view(self.views["Systems"])

    def show_view(self, name):
        self.view = name
        self.views[name].tkraise()
        for n, btn in self.tab_btns.items():
            btn.configure(style="On.TButton" if n == name else "Off.TButton")
        if hasattr(self, "log_nb"):
            self.refresh_all()
        self.map.refresh()

    def set_banners(self, items):
        """items: list of (text, "banner_red" or "banner_amber"). Same rules as iOS."""
        if items == getattr(self, "_banner_items", None):
            return
        self._banner_items = items
        for i, lbl in enumerate(self.banners):
            lbl.pack_forget()
            if i < len(items):
                put(lbl, text=items[i][0])
                self.paint(lbl, bg=items[i][1])
                lbl.pack(fill="x", pady=(0, 3))
        if not items:
            self.banner_box.configure(height=1)

    # ---------------------------------------------------------------- right: controls and log

    def _build_right(self):
        right = self.right = frame(self, self.hpane, bg="bg")
        right.columnconfigure(0, weight=1)

        def bar(row, title, collapse=False, command=None):
            fr = frame(self, right)
            fr.grid(row=row, column=0, sticky="ew", pady=(0 if row == 0 else 6, 0))
            if collapse:
                IconButton(self, fr, "right", lambda: self.right_var.set(False)).pack(side="left", padx=(6, 0), pady=4)
            lbl = label(self, fr, title, fg="muted", font="label")
            lbl.pack(side="left", padx=6, pady=4)
            btn = None
            if command:
                btn = IconButton(self, fr, "up", command)
                btn.pack(side="right", padx=6)
                lbl.bind("<Button-1>", lambda e: command())
            return fr, btn
        bar(0, "CONTROLS", collapse=True)
        controls = frame(self, right)
        controls.grid(row=1, column=0, sticky="ew")
        self.build_controls(controls)          # never scrolls, so STOP is always on screen
        log_bar, self.log_btn = bar(2, "LOG", command=self.toggle_log)
        ttk.Button(log_bar, text="Clear", style="Off.TButton", width=6, command=self.clear_log).pack(
            side="right", pady=2)
        right.rowconfigure(3, weight=1)
        nb = self.log_nb = ttk.Notebook(right, height=60)
        nb.grid(row=3, column=0, sticky="nsew", pady=(4, 0))
        ev, js, fl = frame(self, nb), frame(self, nb), frame(self, nb)
        nb.add(ev, text="Events")
        nb.add(js, text="JSON")
        nb.add(fl, text="All fields")
        nb.bind("<<NotebookTabChanged>>", lambda e: self.show_state_tabs())
        self.events_txt = self._text(ev, "word")
        self.json_txt = self._text(js, "none")
        tv = self.fields_tv = ttk.Treeview(fl, columns=("field", "value"), show="headings", height=3)
        tv.heading("field", text="Field", anchor="w")
        tv.heading("value", text="Value", anchor="w")
        tv.column("field", width=200, minwidth=100, stretch=True)
        tv.column("value", width=100, minwidth=60, stretch=True)
        sb = ttk.Scrollbar(fl, command=tv.yview)
        tv.configure(yscrollcommand=sb.set)
        sb.pack(side="right", fill="y")
        tv.pack(side="left", fill="both", expand=True)
        tv.bind("<Control-c>", lambda e: self._copy_fields(selected_only=True))
        tv.bind("<Button-3>", self._fields_menu, add="+")

    def _fields_text(self, items):
        tv = self.fields_tv
        return "\n".join("{}: {}".format(*tv.item(i, "values")[:2]) for i in items)

    def _copy_fields(self, selected_only):
        tv = self.fields_tv
        items = tv.selection() if selected_only else tv.get_children()
        copy_text(self, self._fields_text(items))
        return "break"

    def _fields_menu(self, event):
        tv = self.fields_tv
        row = tv.identify_row(event.y)
        if row and row not in tv.selection():
            tv.selection_set(row)
        _popup(self, event, [
            ("Copy", (lambda: self._copy_fields(True)) if tv.selection() else None),
            ("Copy all", lambda: self._copy_fields(False)),
        ])

    def _text(self, parent, wrap):
        t = tk.Text(parent, wrap=wrap, font=self.fonts["mono"], height=3, width=20, relief="flat", bd=0,
                    padx=6, pady=4, state="disabled", highlightthickness=0)
        self.paint(t, bg="well", fg="fg", insertbackground="fg")
        sb = ttk.Scrollbar(parent, command=t.yview)
        t.configure(yscrollcommand=sb.set)
        sb.pack(side="right", fill="y")
        t.pack(side="left", fill="both", expand=True)
        make_copyable(self, t)
        return t

    def theme_text_tags(self):
        for t in (self.events_txt, self.json_txt):
            for tag, key in (("good", "good"), ("warn", "amber"), ("bad", "bad"), ("muted", "muted"),
                             ("info", "fg")):
                t.tag_configure(tag, foreground=self.pal[key])

    def log_event(self, text, level="info"):
        t = self.events_txt
        follow = t.yview()[1] >= 0.999
        t.configure(state="normal")
        t.insert("end", time.strftime("%H:%M:%S  "), "muted")
        t.insert("end", text + "\n", level)
        extra = int(t.index("end-1c").split(".")[0]) - 600
        if extra > 0:
            t.delete("1.0", "{}.0".format(extra + 1))
        t.configure(state="disabled")
        if follow:
            t.see("end")

    def show_state_tabs(self):
        """Fill the JSON or All fields tab, only when it is the one being looked at."""
        if not self.layout.get("log", True) or not self.right_var.get():
            return
        tab = self.log_nb.index(self.log_nb.select())
        doc = self.state_doc
        if tab == 1:
            text = json.dumps(doc, indent=2) if doc is not None else (
                "This robot has no /api/state yet." if self.state_missing else "No data yet.")
            t = self.json_txt
            if t.get("1.0", "end-1c") == text or t.tag_ranges("sel"):
                return                      # leave it alone while text is selected for copying
            top = t.yview()[0]
            t.configure(state="normal")
            t.delete("1.0", "end")
            t.insert("end", text)
            t.configure(state="disabled")
            t.yview_moveto(top)
        elif tab == 2:
            tv = self.fields_tv
            rows = ax_models.flatten(doc) if doc is not None else []
            wanted = {name for name, _ in rows}
            for item in tv.get_children():
                if item not in wanted:
                    tv.delete(item)
            for i, (name, value) in enumerate(rows):
                if tv.exists(name):
                    tv.item(name, values=(name, value))
                else:
                    tv.insert("", i, iid=name, values=(name, value))

    def clear_log(self):
        """Clear the tab you are looking at. Session log files are not touched."""
        tab = self.log_nb.index(self.log_nb.select())
        if tab == 2:
            self.fields_tv.delete(*self.fields_tv.get_children())
            return
        t = self.events_txt if tab == 0 else self.json_txt
        t.configure(state="normal")
        t.delete("1.0", "end")
        t.configure(state="disabled")

    def toggle_log(self):
        self.layout["log"] = not self.layout.get("log", True)
        self._show_log()

    def _show_log(self):
        if self.layout.get("log", True):
            self.log_nb.grid()
            self.log_btn.set_kind("up")
        else:
            self.log_nb.grid_remove()
            self.log_btn.set_kind("down")

    # ---------------------------------------------------------------- panels, toast, full screen

    def capture_layout(self):
        panes = [str(p) for p in self.hpane.panes()]
        if str(self.left) in panes and self.left.winfo_width() > 60:
            self.layout["left_w"] = self.left.winfo_width()
        if str(self.right) in panes and self.right.winfo_width() > 60:
            self.layout["right_w"] = self.right.winfo_width()
        self.capture_route_width()

    def apply_layout(self, *_):
        if getattr(self, "_layout_busy", False):
            return
        self._layout_busy = True
        try:
            if self.hpane.panes():
                self.capture_layout()
            L, s = self.layout, self.ui_scale
            L["left"], L["right"] = self.left_var.get(), self.right_var.get()
            for p in self.hpane.panes():
                self.hpane.forget(p)
            if L["left"]:
                self.hpane.add(self.left, minsize=int(250 * s), width=L["left_w"], stretch="never")
                self.rail_left.grid_remove()
            else:
                self.rail_left.grid()
            self.hpane.add(self.center, minsize=int(460 * s), stretch="always")
            if L["right"]:
                self.hpane.add(self.right, minsize=int(320 * s), width=L["right_w"], stretch="never")
                self.rail_right.grid_remove()
            else:
                self.rail_right.grid()
            self._show_log()
        finally:
            self._layout_busy = False

    def reset_layout(self):
        self.layout = dict(DEFAULT_LAYOUT)
        for key in ("left_w", "right_w", "route_w"):
            self.layout[key] = int(DEFAULT_LAYOUT[key] * self.ui_scale)
        self._layout_busy = True
        self.left_var.set(True)
        self.right_var.set(True)
        self._layout_busy = False
        for p in self.hpane.panes():
            self.hpane.forget(p)
        self.apply_layout()
        self.place_route_pane()
        self.log_event("Layout reset")

    def toast(self, text, good=False):
        p = self.pal
        color = p["good"] if good else p["accent_hi"]
        self.toast_lbl.configure(text=text, bg=p["panel2"], fg=p["fg"], highlightbackground=color,
                                 highlightcolor=color, wraplength=max(300, self.winfo_width() // 2))
        self.toast_lbl.place(relx=0.5, y=int(52 * self.ui_scale), anchor="n")
        self.toast_lbl.lift()
        if self._toast_job:
            self.after_cancel(self._toast_job)
        self._toast_job = self.after(3500, self.toast_lbl.place_forget)

    def toggle_fullscreen(self):
        on = not getattr(self, "_fullscreen", False)
        self._fullscreen = on
        self.attributes("-fullscreen", on)
        self.fullscreen_btn.set_kind("exit_fullscreen" if on else "fullscreen")
