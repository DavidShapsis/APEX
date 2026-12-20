"""The Systems view: sensor readout, diagnostics, obstacle avoidance, terrain
check, subsystems, motor currents and leg deactivation."""

import io
import tkinter as tk
from tkinter import ttk

from PIL import Image, ImageTk

import ax_models
from ax_config import (JOINT_NAMES, LEG_NAMES, SUBSYSTEMS, OPTIONAL_SUBSYSTEMS, PACK_LOW_V, PACK_CUTOFF_V, WARN_MA, HIGH_MA)
from ax_ui_drive import enable
from ax_widgets import Card, Rows, ScrollFrame, frame, label, put, wrapping

SENSOR_INFO = ("Live values from the robot's /api/state endpoint. Battery pack voltage is measured by the leg "
               "boards through a divider on the 3S pack. The 5 V reading comes from an INA226 that sits on the "
               "Pi's 5 V supply rail only. Its current is the shunt voltage divided by a 0.002 ohm shunt. "
               "\"--\" means the robot reported no value.")
DIAG_INFO = ("IMU: live roll and pitch. Levelling expects roll + with the right side down and pitch + with the "
             "nose up; check both on a stand before walking. Link: time since that leg's Pico last sent "
             "anything (red over 1 s). Firmware: red if it is not the version the Pi expects, \"old\" if too "
             "old to say. Enc err: encoder decode errors, should stay 0. Angles and error are roll / pitch / "
             "knee in degrees; error is target minus measured. Events: the last 20 STALL, CONTACT and ABORTED "
             "reports, newest first.")
AVOID_INFO = ("Camera based. Works in manual and NAV mode: it takes whichever direction the robot wants to "
              "travel and returns the nearest one that is actually clear. Fully blocked means stride drops to "
              "zero and it marches in place, still standing (unlike STOP). While ON, the video feed shows "
              "detection bins (red = blocked).")
TERRAIN_INFO = ("Depth camera on the nose maps the ground ahead. Before each step it checks where every foot "
                "will land (holes, drops, steps, edges, rubble) and shortens the stride so the feet land short "
                "of a hazard. Nothing safe means it marches in place. Only ever slows the robot. Each new walk "
                "starts a fresh map, at half stride until the ground under the front feet has been seen.")
CURRENT_INFO = ("Live current per motor from each BTS7960's current-sense outputs, in amps, shown as right side "
                "/ left side of the driver (RPWM / LPWM). Only the side that is driving reports, so one value "
                "is normally near zero. Updates about once a second. -- means that leg is not reporting or its "
                "ADC reads as dead.")
DEBUG_INFO = ("Testing only. A deactivated leg is still fully computed every gait step, it just receives no "
              "wire signal, so it holds its last position while the other three keep walking.")
DEPTH_NOTE = ("Red = near, then orange, green, blue, violet = 2 m. Black = no return. 5 frames/s, streamed "
              "only while this is on and the Systems view is open.")


class DepthCanvas(tk.Canvas):
    """The live depth view (/tof_feed), drawn pixel-sharp at 4:3."""

    def __init__(self, app, master):
        super().__init__(master, highlightthickness=1, bd=0, bg="#000000", height=240, width=320)
        self.app = app
        app.paint(self, highlightbackground="line", highlightcolor="line")
        self._key = None
        self._photo = None
        self.bind("<Configure>", self._keep_aspect, add="+")

    def _keep_aspect(self, event):
        h = max(120, int(event.width * 3 / 4))
        if abs(int(self.cget("height")) - h) > 2:
            self.configure(height=h)

    def draw(self):
        stream = self.app.tof_stream
        w, h = self.winfo_width(), self.winfo_height()
        if w < 20 or h < 20:
            return
        key = (stream.seq, stream.state, w, h)
        if key == self._key:
            return
        self._key = key
        self.delete("all")
        jpeg = stream.frame
        if jpeg is not None:
            try:
                img = Image.open(io.BytesIO(jpeg)).convert("RGB")
                scale = min(w / img.width, h / img.height)
                size = (max(1, int(img.width * scale)), max(1, int(img.height * scale)))
                self._photo = ImageTk.PhotoImage(img.resize(size, Image.NEAREST), master=self)
                self.create_image(w // 2, h // 2, image=self._photo)
            except (OSError, ValueError):
                pass
        if stream.state != "streaming":
            text = {"connecting": "Connecting to depth camera", "failed": "No depth view. Retrying",
                    "idle": "Waiting for the robot"}[stream.state]
            self.create_text(w // 2, h // 2, text=text, fill="#8b8b95", font=self.app.fonts["bold"])


class SystemsMixin:
    def build_systems_view(self, view):
        scroll = ScrollFrame(self, view)
        scroll.pack(fill="both", expand=True)
        box = scroll.inner
        self.sys_columns = [frame(self, box, bg="bg"), frame(self, box, bg="bg")]
        self._sys_two = None
        self.sys_cards = []

        def card(title, info, chip=False, column=0):
            c = Card(self, box, title, info, chip=chip)
            self.sys_cards.append((c, column))
            return c

        # ---- avoidance and terrain first: they are the controls on this page, and in
        # one column (narrow window) the depth view must not be buried under the readouts
        self.avoid_card = self._toggle_card(card("Obstacle Avoidance", AVOID_INFO, chip=True, column=1),
                                            "/toggle_avoid", "avoidance toggle")
        self.terrain_card = self._toggle_card(card("Terrain Check (ToF)", TERRAIN_INFO, chip=True, column=1),
                                              "/toggle_terrain", "terrain toggle")
        # Depth view: off by default; the canvas is only packed while it is on.
        self.tof_view_on = False
        tc = self.terrain_card
        self.tof_btn = ttk.Button(tc.body, text="Depth view: off", style="Tall.Off.TButton",
                                  command=self.toggle_tof_view)
        self.tof_btn.pack(fill="x", pady=(8, 0))
        self.tof_canvas = DepthCanvas(self, tc.body)
        self.tof_note = wrapping(label(self, tc.body, DEPTH_NOTE, fg="muted", font="small"))


        # ---- sensor readout
        c = card("Sensor Readout", SENSOR_INFO, chip=True)
        self.sensor_card = c
        self.sensor_note = wrapping(label(self, c.body, "", fg="amber", font="small"))
        self.r_pack = Rows(self, c.body, ["Pack", "Per cell"], title="Battery pack (3S)")
        self.r_power = Rows(self, c.body, ["Current", "Voltage", "Power"], title="Pi 5 V rail (INA226)")
        self.r_gps = Rows(self, c.body, ["Fix", "Satellites", "Latitude", "Longitude", "Heading"],
                          title="GPS and compass")
        self.r_sub = Rows(self, c.body, ["Overall"] + SUBSYSTEMS + ["Camera frame age"], title="Subsystems")
        self.r_robot = Rows(self, c.body, ["All legs homed", "Standing", "Walking", "Steering", "Uptime",
                                           "Schema"], title="Robot")
        self.r_nav = Rows(self, c.body, ["Autonomous", "Paused", "Waypoint", "Route complete", "Avoidance model",
                                         "Avoidance on", "Avoidance state", "Avoid steer", "Stride"],
                          title="Navigation and avoidance")
        for rows in (self.r_pack, self.r_power, self.r_gps, self.r_sub, self.r_robot, self.r_nav):
            rows.pack(fill="x")
        label(self, c.body, "LEGS (MOTOR CURRENT, mA, RIGHT/LEFT)", fg="muted", font="label").pack(
            anchor="w", pady=(6, 2))
        self.r_legs = []
        for name in LEG_NAMES:
            rows = Rows(self, c.body, [name, "roll", "pitch", "knee"])
            rows.pack(fill="x", pady=(0, 4))
            self.r_legs.append(rows)

        # ---- diagnostics
        c = card("Diagnostics", DIAG_INFO, chip=True, column=1)
        self.diag_card = c
        self.d_imu = Rows(self, c.body, ["Roll (+ right side down)", "Pitch (+ nose up)"], title="IMU")
        self.d_imu.pack(fill="x")
        label(self, c.body, "LEGS", fg="muted", font="label").pack(anchor="w", pady=(6, 2))
        self.d_legs = []
        for name in LEG_NAMES:
            rows = Rows(self, c.body, [name + " link", "firmware", "enc err", "angles", "error"])
            rows.pack(fill="x", pady=(0, 4))
            self.d_legs.append(rows)
        self.d_sys = Rows(self, c.body, ["Pi CPU", "Throttling", "Vision", "GPS HDOP", "Next waypoint"],
                          title="System")
        self.d_sys.pack(fill="x")
        label(self, c.body, "EVENTS (NEWEST FIRST)", fg="muted", font="label").pack(anchor="w", pady=(6, 2))
        self.d_events = label(self, c.body, "None.", bg="well", font="mono", padx=8, pady=4,
                              justify="left", anchor="w")
        self.d_events.pack(fill="x")

        # ---- subsystems
        c = card("Subsystems", "Health bits reported by pi5_main.py. A subsystem can also drop out mid-run, "
                 "for example if the compass stops reading.", chip=True)
        self.health_card = c
        self.health_rows = Rows(self, c.body, SUBSYSTEMS)
        self.health_rows.pack(fill="x")

        # ---- motor currents
        c = card("Motor Currents", CURRENT_INFO, chip=True, column=1)
        self.current_card = c
        grid = tk.Frame(c.body, bd=0, highlightthickness=1)
        self.paint(grid, bg="well", highlightbackground="line", highlightcolor="line")
        grid.pack(fill="x")
        for col, text in enumerate(["Leg"] + [j + " R/L" for j in JOINT_NAMES]):
            grid.columnconfigure(col, weight=0 if col == 0 else 1)
            label(self, grid, text, fg="muted", bg="well", font="label").grid(row=0, column=col, padx=6, pady=3)
        self.current_cells = []
        for leg, name in enumerate(LEG_NAMES):
            label(self, grid, name, bg="well", font="mono").grid(row=leg + 1, column=0, padx=6, pady=3)
            cells = []
            for joint in range(3):
                cell = label(self, grid, "--", fg="muted", bg="well", font="mono")
                cell.grid(row=leg + 1, column=joint + 1, padx=4)
                cells.append(cell)
            self.current_cells.append(cells)

        # ---- debug
        c = card("Debug: Leg Deactivation", DEBUG_INFO)
        grid = frame(self, c.body)
        grid.pack(fill="x")
        self.leg_btns = []
        for leg, name in enumerate(LEG_NAMES):
            grid.columnconfigure(leg % 2, weight=1, uniform="d")
            btn = ttk.Button(grid, text="Deactivate " + name, command=lambda i=leg: self.toggle_leg(i))
            btn.grid(row=leg // 2, column=leg % 2, sticky="ew", padx=2, pady=2)
            self.leg_btns.append(btn)
        self.reid_btn = ttk.Button(c.body, text="Re-identify legs", style="Normal.TButton",
                                   command=lambda: self.command("/reidentify", name="re-identify legs"))
        self.reid_btn.pack(fill="x", padx=2, pady=(6, 0))
        box.bind("<Configure>", self._arrange_systems, add="+")

    def _arrange_systems(self, event):
        """Two columns when there is room, otherwise one."""
        two = event.width >= int(720 * self.ui_scale)
        if two == self._sys_two:
            return
        self._sys_two = two
        box = event.widget
        for col in self.sys_columns:
            col.grid_forget()
        box.columnconfigure(0, weight=1, uniform="s")
        box.columnconfigure(1, weight=1 if two else 0, uniform="s" if two else "")
        self.sys_columns[0].grid(row=0, column=0, sticky="new", padx=(0, 4 if two else 0))
        self.sys_columns[1].grid(row=0 if two else 1, column=1 if two else 0, sticky="new",
                                 padx=(4 if two else 0, 0))
        if not two:
            self.sys_columns[1].grid_forget()      # one column: every card, in creation order
        for card, column in self.sys_cards:
            card.pack_forget()
            card.pack(in_=self.sys_columns[column if two else 0], fill="x", pady=(0, 8))
            card.lift()

    def _toggle_card(self, card, path, name):
        card.button = ttk.Button(card.body, text="--", command=lambda: self.command(path, name=name))
        card.button.pack(fill="x")
        card.text = wrapping(label(self, card.body, "", bg="well", font="mono", padx=8, pady=6))
        card.text.pack(fill="x", pady=(6, 0))
        return card

    def toggle_tof_view(self, on=None):
        self.tof_view_on = (not self.tof_view_on) if on is None else on
        if self.tof_view_on:
            self.tof_canvas.pack(fill="x", pady=(8, 0))
            self.tof_note.pack(fill="x", pady=(4, 0))
        else:
            self.tof_canvas.pack_forget()
            self.tof_note.pack_forget()
            self.tof_stream.set(None)
        put(self.tof_btn, text="Depth view: " + ("on" if self.tof_view_on else "off"),
            style="Tall.On.TButton" if self.tof_view_on else "Tall.Off.TButton")

    def toggle_leg(self, leg):
        off = self.status["deactivated"][leg] == 1
        self.command("/reactivate_leg" if off else "/deactivate_leg", {"leg": leg},
                     "reactivate leg" if off else "deactivate leg")

    # ---------------------------------------------------------------- refresh

    def refresh_systems(self):
        if not hasattr(self, "reid_btn"):
            return
        s, live = self.status, self.connected
        # the buttons and chips are cheap; the big tables only matter while visible
        for leg, btn in enumerate(self.leg_btns):
            off = s["deactivated"][leg] == 1
            put(btn, text=("Reactivate " if off else "Deactivate ") + LEG_NAMES[leg],
                style="Degraded.TButton" if off else "Normal.TButton")
            enable(btn, live)
        reid = ax_models.dig(self.state_doc, "robot", "reidentifying") is True
        put(self.reid_btn, text="Re-identifying..." if reid else "Re-identify legs")
        enable(self.reid_btn, live and s["walking"] != 1 and not reid)
        if self.view != "Systems":
            return
        self._refresh_toggles(s, live)
        self._refresh_health(s, live)
        self._refresh_sensors(self.state_doc, live)
        self._refresh_diagnostics(self.state_doc, live)

    def _refresh_toggles(self, s, live):
        c, on = self.avoid_card, s["avoid_enabled"] == 1
        have = s["avoid_available"] == 1
        c.chip.set(("ON" if on else "OFF") if have else "NO MODEL", live=on)
        put(c.button, text="Avoidance: " + ("no model" if not have else "on" if on else "off"),
            style="Tall.On.TButton" if on else "Tall.Off.TButton")
        enable(c.button, live and have)
        if not have:
            text, color = "Depth model not loaded. Run python3 vision_obstacle.py --download on the Pi.", "muted"
        elif on:
            name, color, detail = ax_models.avoid_info(s["avoid_state"])
            text = "{}  {}\nsteer {:+d}°   stride {}%".format(name, detail, s["avoid_steer"], s["avoid_stride"])
        else:
            text, color = "Off. Steering is unmodified.", "muted"
        put(c.text, text=text)
        self.paint(c.text, fg=color)

        c, on = self.terrain_card, s["terrain_enabled"] == 1
        have = s["terrain_available"] == 1
        c.chip.set((ax_models.terrain_info(s["terrain_state"])[0] if on else "OFF") if have else "NO CAMERA",
                   live=on)
        put(c.button, text="Terrain: " + ("no camera" if not have else "on" if on else "off"),
            style="Tall.On.TButton" if on else "Tall.Off.TButton")
        enable(c.button, live and have)
        if not have:
            text, color = ("ToF camera not running. Check its ribbon and 5 V lead, then run "
                           "python3 tof_terrain.py --live on the Pi."), "muted"
        elif on:
            name, color, detail = ax_models.terrain_info(s["terrain_state"])
            text = "{}  {}\nstride {}%\n{}".format(name, detail, s["terrain_stride"], ax_models.foothold_text(s))
        else:
            text, color = "Off. Stride is unmodified.", "muted"
        put(c.text, text=text)
        self.paint(c.text, fg=color)

        tof = s.get("tof_view_available") == 1     # None on a Pi without /tof_feed
        if self.tof_view_on and not tof:
            self.toggle_tof_view(False)
        enable(self.tof_btn, live and tof)

    def _refresh_health(self, s, live):
        down = len(ax_models.offline_subsystems(s))
        self.health_card.chip.set(("ALL UP" if not down else "{} DOWN".format(down)) if live else "--",
                                  live=live and not down)
        for i, name in enumerate(SUBSYSTEMS):
            up = ax_models.subsystem_up(s, i)
            self.health_rows.set(name, ax_models.subsystem_text(name, up) if live else "--",
                                 "good" if up else ("fg" if name in OPTIONAL_SUBSYSTEMS else "amber"))
        reporting = ax_models.legs_reporting_current(s) if live else 0
        self.current_card.chip.set("{}/4 LEGS".format(reporting), live=reporting == 4)
        for leg, cells in enumerate(self.current_cells):
            for joint, cell in enumerate(cells):
                r, l = ax_models.current_ma(s, leg, joint, 0), ax_models.current_ma(s, leg, joint, 1)
                if not live or r is None or l is None:
                    put(cell, text="--")
                    self.paint(cell, fg="muted")
                else:
                    put(cell, text="{:.2f}/{:.2f}".format(r / 1000.0, l / 1000.0))
                    peak = max(r, l)
                    self.paint(cell, fg="bad" if peak >= HIGH_MA else "amber" if peak >= WARN_MA else "fg")

    def _refresh_sensors(self, doc, live):
        m, dig = ax_models, ax_models.dig
        doc = doc if live else None
        if self.state_missing:
            note = "This robot does not have /api/state yet. Update stream_server.py on the Pi and restart it."
            chip = "NO ENDPOINT"
        else:
            note = "" if doc else ("Waiting for data..." if live else "Not connected.")
            chip = "LIVE" if doc else "--"
        self.sensor_card.chip.set(chip, live=chip == "LIVE")

        def flag(rows, name, value, text):
            rows.set(name, text, "fg" if value is None else "good" if value else "amber")

        volts = dig(doc, "power", "pack_volts")
        color = "fg"
        if volts is not None and volts < PACK_CUTOFF_V:
            color = "bad"
            note = "Below 9.9 V (3.3 V/cell): walking is stopped and the robot holds its stand. Charge the battery."
        elif volts is not None and volts < PACK_LOW_V:
            color = "amber"
            note = "Below 10.5 V (3.5 V/cell): low battery."
        elif doc and volts is None:
            note = "No pack reading. Check the CH6 divider wiring on the leg boards."
        self.r_pack.set("Pack", m.fmt(volts, 2, " V"), color)
        self.r_pack.set("Per cell", m.fmt(None if volts is None else volts / 3, 2, " V"), color)
        put(self.sensor_note, text=note)
        if note and not self.sensor_note.winfo_manager():
            self.sensor_note.pack(fill="x", before=self.r_pack)
        elif not note and self.sensor_note.winfo_manager():
            self.sensor_note.pack_forget()

        power = dig(doc, "power") or {}
        valid = power.get("valid") is True
        rail = power.get("rail_5v_volts") if valid else None
        self.r_power.set("Current", m.fmt(power.get("rail_5v_amps") if valid else None, 2, " A"))
        self.r_power.set("Voltage", m.fmt(rail, 2, " V"), "amber" if rail is not None and rail < 4.75 else "fg")
        self.r_power.set("Power", m.fmt(power.get("rail_5v_watts") if valid else None, 1, " W"))

        gps = dig(doc, "gps") or {}
        flag(self.r_gps, "Fix", gps.get("fix"), m.yes_no(gps.get("fix")))
        self.r_gps.set("Satellites", m.whole(gps.get("satellites")))
        self.r_gps.set("Latitude", m.fmt(gps.get("lat"), 6, "°"))
        self.r_gps.set("Longitude", m.fmt(gps.get("lon"), 6, "°"))
        heading = gps.get("heading_deg")
        self.r_gps.set("Heading", "--" if heading is None else "{:.0f}° {} (true)".format(
            heading, gps.get("compass_point") or ""))

        health = dig(doc, "health") or {}
        ok = health.get("ok")
        flag(self.r_sub, "Overall", ok, "--" if ok is None else "All up" if ok
             else "Down: " + ", ".join(health.get("offline") or []))
        subs = health.get("subsystems") or {}
        for name, key in zip(SUBSYSTEMS, ("imu", "gps", "compass", "power", "camera", "audio", "tof", "gamepad")):
            if name in OPTIONAL_SUBSYSTEMS:
                v = subs.get(key)
                self.r_sub.set(name, "--" if v is None else ax_models.subsystem_text(name, v),
                               "good" if v else "fg")
            else:
                flag(self.r_sub, name, subs.get(key), m.up_down(subs.get(key)))
        flag(self.r_sub, "Camera frame age", dig(doc, "camera", "live"),
             m.fmt(dig(doc, "camera", "frame_age_s"), 2, " s"))

        robot = dig(doc, "robot") or {}
        flag(self.r_robot, "All legs homed", robot.get("all_homed"), m.yes_no(robot.get("all_homed")))
        self.r_robot.set("Standing", m.yes_no(robot.get("standing")))
        self.r_robot.set("Walking", m.yes_no(robot.get("walking")))
        self.r_robot.set("Steering", m.fmt(robot.get("steering_deg"), 0, "°"))
        self.r_robot.set("Uptime", m.uptime(dig(doc, "meta", "uptime_s")))
        self.r_robot.set("Schema", m.whole(dig(doc, "meta", "schema")))

        nav, avoid = dig(doc, "navigation") or {}, dig(doc, "avoidance") or {}
        self.r_nav.set("Autonomous", m.yes_no(nav.get("autonomous")))
        self.r_nav.set("Paused", m.yes_no(nav.get("paused")))
        total, index = nav.get("waypoint_total"), nav.get("waypoint_index")
        self.r_nav.set("Waypoint", "--" if total is None else "index {} / {} total".format(
            "--" if index is None else index, total))
        self.r_nav.set("Route complete", m.yes_no(nav.get("route_complete")))
        self.r_nav.set("Avoidance model", m.yes_no(avoid.get("available")))
        self.r_nav.set("Avoidance on", m.yes_no(avoid.get("enabled")))
        self.r_nav.set("Avoidance state", str(avoid.get("state") or "--").upper())
        self.r_nav.set("Avoid steer", m.fmt(avoid.get("steer_deg"), 0, "°"))
        self.r_nav.set("Stride", m.fmt(avoid.get("stride_pct"), 0, "%"))

        legs = dig(doc, "legs") or []
        for i, rows in enumerate(self.r_legs):
            leg = legs[i] if i < len(legs) else {}
            flags = [] if leg.get("homed") is None else ["homed" if leg["homed"] else "not homed"]
            if leg.get("deactivated"):
                flags.append("deactivated")
            rows.set(LEG_NAMES[i], ", ".join(flags) or "--", "amber" if leg.get("deactivated") else "fg")
            for joint in ("roll", "pitch", "knee"):
                side = dig(leg, "currents_ma", joint) or {}
                rows.set(joint, "{} / {}".format(m.whole(side.get("right")), m.whole(side.get("left"))))

    def _refresh_diagnostics(self, doc, live):
        m, dig = ax_models, ax_models.dig
        doc = doc if live else None
        legs = dig(doc, "legs") or []
        count = sum(1 for leg in legs if m.linked(leg))
        mismatch = any(m.linked(leg) and leg.get("firmware_ok") is not True for leg in legs)
        self.diag_card.chip.set("--" if not doc else "{}/4 LINKED{}".format(count, ", FW" if mismatch else ""),
                                live=count == 4 and not mismatch)
        imu = dig(doc, "imu") or {}
        for name, key in (("Roll (+ right side down)", "roll_deg"), ("Pitch (+ nose up)", "pitch_deg")):
            value = imu.get(key) if imu.get("valid") else None
            self.d_imu.set(name, "--" if value is None else "{:+.1f}°".format(value))
        for i, rows in enumerate(self.d_legs):
            leg = legs[i] if i < len(legs) else {}
            rows.set(LEG_NAMES[i] + " link", m.link_text(leg) if leg else "--", "fg" if m.linked(leg) else "bad")
            rows.set("firmware", m.firmware_text(leg),
                     "bad" if m.linked(leg) and leg.get("firmware_ok") is not True else "fg")
            errors = leg.get("encoder_errors")
            rows.set("enc err", m.whole(errors), "bad" if errors else "fg")
            rows.set("angles", m.joint_triple(leg.get("angles_deg")))
            track = leg.get("tracking_error_deg")
            worst = max((abs(v or 0) for v in track.values()), default=0) if track else 0
            rows.set("error", m.joint_triple(track), "bad" if worst > 10 else "fg")
        temp = dig(doc, "pi", "cpu_temp_c")
        self.d_sys.set("Pi CPU", m.fmt(temp, 1, " °C"),
                       "fg" if temp is None or temp < 70 else "amber" if temp < 80 else "bad")
        self.d_sys.set("Throttling", *m.throttle_text(dig(doc, "pi")))
        ms = dig(doc, "avoidance", "inference_ms")
        self.d_sys.set("Vision", "--" if ms is None else "{:.0f} ms".format(ms))
        self.d_sys.set("GPS HDOP", m.fmt(dig(doc, "gps", "hdop"), 2))
        self.d_sys.set("Next waypoint", m.distance_text(dig(doc, "navigation", "distance_to_waypoint_m")))
        events = dig(doc, "events")
        if not events:
            text = "None." if events is not None or not doc else "Not reported by this Pi."
        else:
            text = "\n".join("{}  {:<8} {} {}".format(m.clock_text(e.get("time_unix")),
                                                      str(e.get("kind") or "?").upper(), e.get("leg") or "--",
                                                      e.get("joint") or "") for e in events)
        put(self.d_events, text=text)
