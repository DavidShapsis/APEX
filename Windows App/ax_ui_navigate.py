"""The Navigate view: route map, robot GPS, NAV MODE and the route editor."""

import threading
import tkinter as tk
from tkinter import ttk

import ax_media
import ax_models
import ax_net
from ax_map import FIT_ZOOM, START_ZOOM, LAYERS, TileMap
from ax_ui_drive import enable
from ax_widgets import Card, Rows, ScrollFrame, frame, label, put, wrapping

MAP_INFO = ("Robot position (arrow) and your route as it is in the editor. The map opens on the robot. Fit "
            "centers on the robot, north up. Track follows the robot and rotates the map so the robot's "
            "compass heading points up; turn Track off to look around. Turn on Add pin and click the map "
            "to drop a waypoint. Drag to pan, scroll to zoom. Map imagery needs internet, so on the APEX "
            "hotspot the background may be blank, but the points and route still draw. Satellite imagery "
            "covers New Jersey only.")
NAV_INFO = ("NAV MODE is the master autonomous switch. Start runs the route from the first point, Pause holds "
            "position, Stop returns to manual. With no route loaded the robot just marches in place. Start and "
            "Pause need the robot to be walking.")
EDIT_INFO = ("Latitude/longitude in decimal degrees (for example 41.0561, -74.1452). South and west are "
             "negative. Paste a Google Maps \"lat, lng\" into either box and it splits across both. Nothing "
             "reaches the robot until Send route.")


class NavigateMixin:
    def init_navigate(self):
        self.waypoints = []          # [StringVar lat, StringVar lon]
        self.waypoints_dirty = False
        self.waypoints_loaded = False
        self.route_note = ""
        self.sending_route = False
        self.locating = False
        self._did_center = False
        self._track_last = None
        self._rows_built = []

    def build_navigate_view(self, view):
        self.npane = self.paint(tk.PanedWindow(view, orient="horizontal", sashwidth=8, bd=0, sashrelief="flat",
                                               opaqueresize=True), bg="bg")
        self.npane.pack(fill="both", expand=True)
        left = frame(self, self.npane, bg="bg")
        side = ScrollFrame(self, self.npane)
        self.route_side = side
        self.npane.add(left, minsize=int(280 * self.ui_scale), stretch="always")
        self.npane.add(side, minsize=int(300 * self.ui_scale), width=self.layout["route_w"], stretch="never")

        card = Card(self, left, "Route Map", MAP_INFO)
        card.pack(fill="both", expand=True)
        bar = frame(self, card.body)
        bar.pack(side="bottom", fill="x", pady=(8, 0))
        self.add_btn = ttk.Button(bar, text="Add pin", command=self.toggle_add)
        fit = ttk.Button(bar, text="Fit", style="Normal.TButton", command=self.fit_robot)
        self.track_btn = ttk.Button(bar, text="Track", command=self.toggle_track)
        for i, btn in enumerate((self.add_btn, fit, self.track_btn)):
            bar.columnconfigure(i, weight=1, uniform="n")
            btn.grid(row=0, column=i, sticky="ew", padx=3)
        lower = frame(self, card.body)
        lower.pack(side="bottom", fill="x", pady=(8, 0), before=bar)
        for text, step in (("+", 1), ("-", -1)):
            ttk.Button(lower, text=text, width=3, style="Normal.TButton",
                       command=lambda s=step: self.map.zoom_by(s)).pack(side="left", padx=3)
        self.layer_var = tk.StringVar(value=self.settings.get("map_layer", "Street"))
        if self.layer_var.get() not in LAYERS:
            self.layer_var.set("Street")
        combo = ttk.Combobox(lower, textvariable=self.layer_var, values=list(LAYERS), state="readonly", width=13)
        combo.pack(side="right", padx=3)
        self.map = TileMap(self, card.body, self.add_waypoint)
        self.map.layer = self.layer_var.get()
        combo.bind("<<ComboboxSelected>>", lambda e: self._set_layer())
        self.map.pack(fill="both", expand=True)

        box = side.inner
        gps = Card(self, box, "Robot GPS", chip=True)
        gps.pack(fill="x", pady=(0, 8))
        self.gps_chip = gps.chip
        self.gps_rows = Rows(self, gps.body, ["Position", "Heading", "Satellites"])
        self.gps_rows.pack(fill="x")
        ttk.Button(gps.body, text="Copy position", style="Normal.TButton", command=self.copy_position).pack(
            anchor="e", pady=(6, 0))

        nav = Card(self, box, "Autonomous Navigation", NAV_INFO, chip=True)
        nav.pack(fill="x", pady=(0, 8))
        self.nav_chip = nav.chip
        self.nav_mode_btn = ttk.Button(nav.body, text="NAV MODE: OFF",
                                       command=lambda: self.command("/toggle_nav", name="NAV MODE toggle"))
        self.nav_mode_btn.pack(fill="x")
        row = frame(self, nav.body)
        row.pack(fill="x", pady=(6, 4))
        self.nav_btns = {}
        for i, (action, style) in enumerate((("start", "Go"), ("pause", "Hold"), ("stop", "Stop"))):
            row.columnconfigure(i, weight=1, uniform="a")
            btn = ttk.Button(row, text=action.upper(), style=style + ".TButton",
                             command=lambda a=action: self.command("/nav_control", {"action": a}, "nav"))
            btn.grid(row=0, column=i, sticky="ew", padx=2)
            self.nav_btns[action] = btn
        self.route_msg = wrapping(label(self, nav.body, "", fg="muted", font="mono"))
        self.route_msg.pack(fill="x")

        edit = Card(self, box, "Route Editor", EDIT_INFO, chip=True)
        edit.pack(fill="x")
        self.edit_chip = edit.chip
        self.rows_box = frame(self, edit.body)
        self.rows_box.pack(fill="x")
        add = frame(self, edit.body)
        add.pack(fill="x", pady=(6, 0))
        self.add_point_btn = ttk.Button(add, text="+ Point", style="Normal.TButton",
                                        command=lambda: self.add_waypoint(None, None))
        self.add_robot_btn = ttk.Button(add, text="+ Robot", style="Normal.TButton", command=self.add_robot_position)
        self.add_me_btn = ttk.Button(add, text="+ Me", style="Normal.TButton", command=self.add_my_position)
        for i, btn in enumerate((self.add_point_btn, self.add_robot_btn, self.add_me_btn)):
            add.columnconfigure(i, weight=1, uniform="b")
            btn.grid(row=0, column=i, sticky="ew", padx=2)
        send = frame(self, edit.body)
        send.pack(fill="x", pady=(6, 0))
        send.columnconfigure(1, weight=1)
        self.discard_btn = ttk.Button(send, text="Discard", style="Off.TButton", command=self.discard_route)
        self.discard_btn.grid(row=0, column=0, padx=2)
        self.send_btn = ttk.Button(send, text="SEND ROUTE", style="Tall.Primary.TButton", command=self.send_route)
        self.send_btn.grid(row=0, column=1, sticky="ew", padx=2)
        self.note_lbl = wrapping(label(self, edit.body, "", fg="muted", font="small"))
        self.note_lbl.pack(fill="x", pady=(4, 0))
        self._build_waypoint_rows()

    def _set_layer(self):
        self.map.layer = self.layer_var.get()
        self.map.refresh()

    def place_route_pane(self):
        if self.npane.winfo_width() > 400:
            self.npane.paneconfigure(self.route_side, width=self.layout["route_w"])

    def capture_route_width(self):
        if self.view == "Navigate" and self.route_side.winfo_width() > 60:
            self.layout["route_w"] = self.route_side.winfo_width()

    # ---------------------------------------------------------------- map controls

    def toggle_add(self):
        self.map.add_mode = not self.map.add_mode
        put(self.map, cursor="crosshair" if self.map.add_mode else "")
        self.refresh_navigate()

    def fit_robot(self):
        self.map.tracking = False
        robot = ax_models.gps_coordinate(self.status) if self.connected else None
        if robot:
            self.map.view(robot, FIT_ZOOM)
        else:
            pts = [(lat, lon) for _, lat, lon in self._map_points()]
            if pts:       # no fix yet: fit whatever is on the map
                self.map.view((sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts)), 17)
            else:
                self.toast("The robot has no GPS fix.")
        self.refresh_navigate()

    def toggle_track(self):
        if self.map.tracking:
            self.map.tracking = False
        elif not (self.connected and ax_models.gps_coordinate(self.status)):
            self.toast("The robot has no GPS fix.")
        else:
            self.map.tracking = True
            self.map.zoom = FIT_ZOOM
            self._track_last = None
        self.refresh_navigate()

    def copy_position(self):
        robot = ax_models.gps_coordinate(self.status)
        if robot:
            self.clipboard_clear()
            self.clipboard_append("{:.6f}, {:.6f}".format(*robot))
            self.toast("Position copied", good=True)

    # ---------------------------------------------------------------- route editor

    def _new_row(self, lat="", lon=""):
        pair = [tk.StringVar(master=self, value=lat), tk.StringVar(master=self, value=lon)]
        for var in pair:
            var.previous = var.get()
            var.trace_add("write", lambda *a, v=var, p=pair: self._edited(v, p))
        return pair

    def _edited(self, var, pair):
        text = var.get()
        pasted = len(text) - len(var.previous) > 1      # typing adds one character at a time
        var.previous = text
        split = ax_models.split_pair(text) if pasted else None
        if split:
            # after_idle: a box does not redraw for a value set inside its own change callback
            self.after_idle(lambda: (pair[0].set(split[0]), pair[1].set(split[1])))
        self._mark_route_dirty()

    def _mark_route_dirty(self):
        self.waypoints_dirty = True
        self.route_note = "Unsent changes. Press Send route."
        self.refresh_navigate()

    def _build_waypoint_rows(self):
        for child in self.rows_box.winfo_children():
            child.destroy()
        self.painted = {w: r for w, r in self.painted.items() if w.winfo_exists()}
        self._rows_built = []
        if not self.waypoints:
            label(self, self.rows_box, "No waypoints yet.", fg="muted", font="small").pack(pady=4)
        last = len(self.waypoints) - 1
        for i, pair in enumerate(self.waypoints):
            row = frame(self, self.rows_box)
            row.pack(fill="x", pady=2)
            number = label(self, row, str(i + 1), fg="muted", font="mono", width=3)
            number.pack(side="left")
            entries = []
            for text, cmd, on in (("✕", lambda k=i: self.remove_waypoint(k), True),
                                  ("↓", lambda k=i: self.move_waypoint(k, 1), i < last),
                                  ("↑", lambda k=i: self.move_waypoint(k, -1), i > 0)):
                btn = ttk.Button(row, text=text, width=2, style="Normal.TButton", command=cmd)
                btn.pack(side="right", padx=1)
                if not on:
                    btn.configure(state="disabled")
            for var in pair:
                entry = ttk.Entry(row, textvariable=var, width=11, font=self.fonts["mono"])
                entry.pack(side="left", fill="x", expand=True, padx=2)
                entries.append(entry)
            self._rows_built.append((number, entries))
        self.refresh_navigate()

    def waypoint_sync(self):
        """Called on every status: open the map on the robot the first time it has a fix."""
        robot = ax_models.gps_coordinate(self.status)
        if robot and not self._did_center:
            self._did_center = True
            self.map.view(robot, START_ZOOM)

    def load_waypoints(self, points):
        if self.waypoints_dirty:          # do not stomp on typing
            return
        self.waypoints = [self._new_row(str(p[0]), str(p[1])) for p in points if len(p) >= 2]
        self.waypoints_loaded = True
        self._build_waypoint_rows()

    def add_waypoint(self, lat, lon):
        if lat is None:
            self.waypoints.append(self._new_row())
        else:
            self.waypoints.append(self._new_row("{:.7f}".format(lat), "{:.7f}".format(lon)))
        self._mark_route_dirty()
        self._build_waypoint_rows()

    def add_robot_position(self):
        robot = ax_models.gps_coordinate(self.status)
        if not robot:
            self.toast("The robot has no GPS fix.")
            return
        self.add_waypoint(*robot)

    def add_my_position(self):
        if self.locating:
            return
        self.locating = True
        self.refresh_navigate()

        def work():
            try:
                result = ax_media.laptop_location()
            except RuntimeError as e:
                result = str(e)
            self.q.put(("location", None, result))
        threading.Thread(target=work, daemon=True).start()

    def location_result(self, result):
        self.locating = False
        if isinstance(result, str):
            self.toast(result)
            return
        lat, lon, accuracy = result
        self.add_waypoint(lat, lon)
        note = "Added this laptop's position (accurate to about {:.0f} m).".format(accuracy)
        self.toast(note, good=accuracy <= 20)
        self.log_event(note, "good" if accuracy <= 20 else "warn")

    def remove_waypoint(self, index):
        del self.waypoints[index]
        self._mark_route_dirty()
        self._build_waypoint_rows()

    def move_waypoint(self, index, delta):
        j = index + delta
        if 0 <= j < len(self.waypoints):
            self.waypoints[index], self.waypoints[j] = self.waypoints[j], self.waypoints[index]
            self._mark_route_dirty()
            self._build_waypoint_rows()

    def discard_route(self):
        self.waypoints_dirty = False
        self.route_note = ""
        base = self.client_url()
        if base:
            gen = self.poller.generation
            threading.Thread(target=lambda: self.poller._waypoints(base, gen), daemon=True).start()
        self.refresh_navigate()

    def send_route(self):
        base = self.client_url()
        if base is None:
            return
        points = []
        for i, (lat, lon) in enumerate(self.waypoints):
            a, o = ax_models.parse_coord(lat.get(), 90), ax_models.parse_coord(lon.get(), 180)
            if a is None or o is None:
                self.route_note = "Point {} is not a valid latitude/longitude.".format(i + 1)
                self.refresh_navigate()
                return
            points.append([a, o])
        self.sending_route = True
        self.refresh_navigate()

        def work():
            try:
                ok, error, count = ax_net.post(base, "/set_waypoints", body={"waypoints": points})
            except Exception:
                ok, error, count = False, "Could not reach the robot.", None
            self.q.put(("route_sent", None, (ok, error, count if count is not None else len(points), points)))
        threading.Thread(target=work, daemon=True).start()

    def route_sent(self, ok, error, count, points):
        self.sending_route = False
        if ok:
            now = [[ax_models.parse_coord(a.get(), 90), ax_models.parse_coord(o.get(), 180)]
                   for a, o in self.waypoints]
            self.waypoints_dirty = now != points      # edited again while sending
            self.route_note = "Route sent ({} point{}).".format(count, "" if count == 1 else "s")
            self.log_event(self.route_note, "good")
        else:
            self.route_note = error or "Route rejected."
            self.log_event("Route: " + self.route_note, "bad")
        self.poller.poke()

    def _map_points(self):
        points = []
        for i, (lat, lon) in enumerate(self.waypoints):
            a, o = ax_models.parse_coord(lat.get(), 90), ax_models.parse_coord(lon.get(), 180)
            if a is not None and o is not None:
                points.append((i + 1, a, o))
        return points

    # ---------------------------------------------------------------- refresh

    def refresh_navigate(self):
        if not hasattr(self, "note_lbl"):
            return
        s, live = self.status, self.connected
        # load the robot's route once per connection
        gps = s["gps"]
        robot = ax_models.gps_coordinate(s) if live else None
        walking, nav_on, paused = s["walking"] == 1, s["nav_mode"] == 1, s["nav_paused"] == 1
        has_route = s["wp_total"] > 0
        self.gps_chip.set("FIX" if robot else "NO FIX", live=bool(robot))
        self.gps_rows.set("Position", "{:.6f}, {:.6f}".format(*robot) if robot else "no fix",
                          "fg" if robot else "muted")
        self.gps_rows.set("Heading", "{:.0f}° {}".format(gps["heading"],
                                                              ax_models.compass_point(gps["heading"]))
                          if live and gps["heading"] is not None else "no compass",
                          "fg" if gps["heading"] is not None else "muted")
        self.gps_rows.set("Satellites", str(gps["sats"]) if live else "--")

        active = -1 if self.waypoints_dirty else s["wp_index"]
        if robot and self.map.tracking:
            heading = gps["heading"]
            if heading is None:
                heading = self.map.heading_up
            last = self._track_last
            # ignore compass jitter (3 degrees) and GPS noise (about half a meter)
            if (last is None or abs((heading - last[1] + 180) % 360 - 180) >= 3
                    or abs(robot[0] - last[0][0]) + abs(robot[1] - last[0][1]) > 5e-6):
                self._track_last = (robot, heading)
                self.map.view(robot, heading=heading)
        elif not self.map.tracking and self.map.heading_up:
            self.map.view(self.map.center, heading=0.0)
        self.map.set_data(robot, gps["heading"] if live else None, self._map_points(), active)
        put(self.add_btn, text="Adding" if self.map.add_mode else "Add pin",
            style="On.TButton" if self.map.add_mode else "Normal.TButton")
        put(self.track_btn, text="Tracking" if self.map.tracking else "Track",
            style="On.TButton" if self.map.tracking else "Normal.TButton")

        self.nav_chip.set(("PAUSED" if paused else "ON") if nav_on else "OFF", live=nav_on)
        put(self.nav_mode_btn, text="NAV MODE: ON" if nav_on else
            "NAV MODE: OFF" if has_route else "NAV MODE: add a waypoint first",
            style="Tall.On.TButton" if nav_on else "Tall.Off.TButton")
        enable(self.nav_mode_btn, live and (nav_on or has_route))
        put(self.nav_btns["start"], text="RESUME" if paused else "START")
        enable(self.nav_btns["start"], live and walking and has_route and (not nav_on or paused))
        enable(self.nav_btns["pause"], live and walking and nav_on and not paused)
        enable(self.nav_btns["stop"], live and nav_on)
        put(self.route_msg, text=ax_models.route_message(s))

        count = len(self.waypoints)
        self.edit_chip.set("{} PTS".format(count))
        for i, (number, entries) in enumerate(self._rows_built):
            if number.winfo_exists():
                self.paint(number, fg="accent_hi" if i == active else "muted")
                for entry, var, limit in zip(entries, self.waypoints[i], (90, 180)):
                    bad = var.get().strip() and ax_models.parse_coord(var.get(), limit) is None
                    put(entry, style="Bad.TEntry" if bad else "TEntry")
        enable(self.add_robot_btn, bool(robot))
        enable(self.add_me_btn, not self.locating)
        put(self.add_me_btn, text="Locating..." if self.locating else "+ Me")
        if self.waypoints_dirty:
            self.discard_btn.grid()
        else:
            self.discard_btn.grid_remove()
        enable(self.discard_btn, live)
        enable(self.send_btn, live and self.waypoints_dirty and not self.sending_route)
        put(self.send_btn, text="SENDING..." if self.sending_route else "SEND ROUTE")
        put(self.note_lbl, text=self.route_note)
        self.paint(self.note_lbl, fg="amber" if self.waypoints_dirty else "muted")
