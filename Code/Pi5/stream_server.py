import json
import time
import cv2
import threading
from flask import Flask, Response, request, jsonify
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32, Int32MultiArray, Float64MultiArray, Bool

import dashboard_page
import tof_preview

LEG_NAMES = ['FL', 'FR', 'RR', 'RL']


EVENT_KIND_NAMES = {1: 'stall', 2: 'contact', 3: 'aborted', 4: 'runaway'}
JOINT_CODE_NAMES = {0: 'roll', 1: 'pitch', 2: 'knee'}


def _throttle_bits(flags):
    """Decoded Pi firmware throttle flags (vcgencmd get_throttled), or None."""
    if flags is None:
        return None
    return {
        'under_voltage_now': bool(flags & 0x1),
        'freq_capped_now': bool(flags & 0x2),
        'throttled_now': bool(flags & 0x4),
        'soft_temp_limit_now': bool(flags & 0x8),
        'under_voltage_since_boot': bool(flags & 0x10000),
        'freq_capped_since_boot': bool(flags & 0x20000),
        'throttled_since_boot': bool(flags & 0x40000),
        'soft_temp_limit_since_boot': bool(flags & 0x80000),
    }


def _empty_leg_diag():
    """Per-leg diagnostics before the controller has reported any."""
    return {'age_ms': None, 'fw': None, 'pose': None, 'track_err': None,
            'enc_errors': None}

class RobodogStreamer(Node):
    def __init__(self, host='0.0.0.0', port=5000):
        super().__init__('stream_server_node')

        # ROS 2 Publishers
        self.dir_pub = self.create_publisher(Int32, '/apex/navigation/cmd_dir', 10)
        self.nav_mode_pub = self.create_publisher(Bool, '/apex/navigation/nav_mode', 10)
        self.avoid_pub = self.create_publisher(Bool, '/apex/vision/cmd_avoid', 10)
        self.terrain_pub = self.create_publisher(Bool, '/apex/terrain/cmd_enable', 10)
        self.home_leg_pub = self.create_publisher(Int32, '/apex/homing/cmd_home_leg', 10)
        self.stand_pub = self.create_publisher(Bool, '/apex/homing/cmd_stand', 10)
        self.go_pub = self.create_publisher(Bool, '/apex/homing/cmd_go', 10)
        self.stop_pub = self.create_publisher(Bool, '/apex/homing/cmd_stop', 10)
        self.deactivate_leg_pub = self.create_publisher(Int32, '/apex/homing/cmd_deactivate_leg', 10)
        self.reactivate_leg_pub = self.create_publisher(Int32, '/apex/homing/cmd_reactivate_leg', 10)
        self.reidentify_pub = self.create_publisher(Bool, '/apex/homing/cmd_reidentify', 10)
        self.manual_hold_pub = self.create_publisher(Bool, '/apex/navigation/manual_hold', 10)
        # Client link heartbeat: every /status or /api/state poll from the
        # dashboard or the app counts. pi5_main stops a MANUAL walk when these
        # stop arriving (CLIENT_TIMEOUT_S). Throttled to 2 per second.
        self.client_hb_pub = self.create_publisher(Bool, '/apex/client/heartbeat', 10)
        self._last_client_hb = 0.0
        # Float64: float32 rounds a latitude near 40 deg to ~0.4 m. Must match
        # the subscriber in pi5_main.py.
        self.waypoints_pub = self.create_publisher(
            Float64MultiArray, '/apex/navigation/waypoints', 10)
        self.nav_cmd_pub = self.create_publisher(
            Int32, '/apex/navigation/nav_cmd', 10)
        self.homing_status_sub = self.create_subscription(
            Int32MultiArray, '/apex/homing/status', self.homing_status_callback, 10)

        self.app = Flask(__name__)
        self.host = host
        self.port = port
        self.output_frame = None
        self.frame_seq = 0          # bumps on every new camera frame
        self.frame_time = 0.0       # time.monotonic() of the newest frame
        self.lock = threading.Lock()
        self.started = time.monotonic()     # for /api/state uptime

        self.current_direction = 0
        self.nav_mode = False  # Track state of autonomous navigation
        self.avoid_mode = False  # Track state of vision obstacle avoidance
        self.terrain_mode = False  # Track state of the ToF terrain check

        # Live depth view (/tof_feed). pi5_main hands over the ToF camera's
        # newest-frame getter once the camera is up; None = no depth camera.
        self.tof_source = None
        self.tof_viewers = 0
        self.tof_lock = threading.Lock()

        # The route lives on the controller (Navigator). This is the browser's
        # working copy: what the operator has typed but not necessarily sent.
        # Seeded from the controller's echo in the status message so a page
        # reload shows the route that is actually loaded, not an empty list.
        self.waypoints = []

        # Updated by homing_status_callback from pi5_main.py's periodic publish.
        # Everything starts false/0 -- matches the real state at boot, since
        # nothing is homed until the operator does it from this UI.
        self.homing_status = {
            'homed': [0, 0, 0, 0], 'standing': 0, 'walking': 0,
            'deactivated': [0, 0, 0, 0],
            'avoid_available': 0, 'avoid_enabled': 0, 'avoid_state': 0,
            'avoid_steer': 0, 'avoid_stride': 100,
            'wp_index': 0, 'wp_total': 0, 'nav_mode': 0, 'nav_paused': 0,
            'health': 0x7F,   # 7 bits, all subsystems assumed up until told otherwise
            'currents': [-1] * 24,
            'gps': {'fix': 0, 'sats': 0, 'lat': None, 'lon': None, 'heading': None},
            'power': {'valid': 0, 'amps': None, 'volts': None},
            'pack_volts': None,
            'imu': {'valid': 0, 'roll': None, 'pitch': None},
            'pico_fw_expected': None,
            'legs_diag': [_empty_leg_diag() for _ in range(4)],
            'wp_dist_m': None, 'hdop': None, 'vision_ms': None,
            'cpu_temp_c': None, 'throttle_flags': None, 'events': [],
            'manual_hold': 0, 'reidentifying': 0, 'client_age_s': None,
            'terrain_available': 0, 'terrain_enabled': 0, 'terrain_state': 0,
            'terrain_stride': 100, 'terrain_side': 0, 'terrain_legs': [0, 0, 0, 0],
        }

        self.app.add_url_rule('/video_feed', 'video_feed', self.video_feed)
        self.app.add_url_rule('/tof_feed', 'tof_feed', self.tof_feed)
        self.app.add_url_rule('/', 'index', self.index)
        self.app.add_url_rule('/set_direction', 'set_direction', self.set_direction, methods=['POST'])
        self.app.add_url_rule('/toggle_nav', 'toggle_nav', self.toggle_nav, methods=['POST'])
        self.app.add_url_rule('/toggle_avoid', 'toggle_avoid', self.toggle_avoid, methods=['POST'])
        self.app.add_url_rule('/toggle_terrain', 'toggle_terrain', self.toggle_terrain, methods=['POST'])
        self.app.add_url_rule('/home_leg', 'home_leg', self.home_leg, methods=['POST'])
        self.app.add_url_rule('/stand', 'stand', self.stand, methods=['POST'])
        self.app.add_url_rule('/go', 'go', self.go, methods=['POST'])
        self.app.add_url_rule('/stop', 'stop', self.stop, methods=['POST'])
        self.app.add_url_rule('/deactivate_leg', 'deactivate_leg', self.deactivate_leg, methods=['POST'])
        self.app.add_url_rule('/reactivate_leg', 'reactivate_leg', self.reactivate_leg, methods=['POST'])
        self.app.add_url_rule('/status', 'status', self.status, methods=['GET'])
        self.app.add_url_rule('/api/state', 'api_state', self.api_state, methods=['GET'])
        self.app.add_url_rule('/waypoints', 'get_waypoints', self.get_waypoints, methods=['GET'])
        self.app.add_url_rule('/set_waypoints', 'set_waypoints', self.set_waypoints, methods=['POST'])
        self.app.add_url_rule('/nav_control', 'nav_control', self.nav_control, methods=['POST'])
        self.app.add_url_rule('/manual_hold', 'manual_hold', self.manual_hold, methods=['POST'])
        self.app.add_url_rule('/reidentify', 'reidentify', self.reidentify, methods=['POST'])

    def homing_status_callback(self, msg):
        data = list(msg.data)
        if len(data) >= 10:
            status = {
                'homed': data[0:4],
                'standing': data[4],
                'walking': data[5],
                'deactivated': data[6:10],
                # Defaults, so a controller that predates the avoidance fields
                # still produces a complete status dict for the UI.
                'avoid_available': 0, 'avoid_enabled': 0, 'avoid_state': 0,
                'avoid_steer': 0, 'avoid_stride': 100,
                'wp_index': 0, 'wp_total': 0, 'nav_mode': 0, 'nav_paused': 0,
                'health': 0x7F,
                'currents': [-1] * 24,
                'gps': {'fix': 0, 'sats': 0, 'lat': None, 'lon': None, 'heading': None},
                'power': {'valid': 0, 'amps': None, 'volts': None},
                'pack_volts': None,
                'imu': {'valid': 0, 'roll': None, 'pitch': None},
                'pico_fw_expected': None,
                'legs_diag': [_empty_leg_diag() for _ in range(4)],
                'wp_dist_m': None, 'hdop': None, 'vision_ms': None,
                'cpu_temp_c': None, 'throttle_flags': None, 'events': [],
                'manual_hold': 0, 'reidentifying': 0, 'client_age_s': None,
            }
            if len(data) >= 15:
                status.update({
                    'avoid_available': data[10],
                    'avoid_enabled': data[11],
                    'avoid_state': data[12],
                    'avoid_steer': data[13],
                    'avoid_stride': data[14],
                })
                # The controller is the authority on whether avoidance is
                # actually on, so a toggle lost in transit self-corrects here
                # instead of leaving the button lying about the robot's state.
                self.avoid_mode = bool(data[11])
            if len(data) >= 17:
                status['wp_index'] = data[15]
                status['wp_total'] = data[16]
            if len(data) >= 19:
                status['nav_mode'] = data[17]
                status['nav_paused'] = data[18]
                # Controller is the authority; keep the toggle honest even if a
                # /toggle_nav or Start/Stop was lost in transit.
                self.nav_mode = bool(data[17])
            if len(data) >= 20:
                status['health'] = data[19]
            if len(data) >= 44:
                # mA, [leg FL,FR,RR,RL][joint roll,pitch,knee][R,L]; -1 = no data.
                status['currents'] = data[20:44]
            if len(data) >= 49:
                fix, sats, lat_e7, lon_e7, head_x10 = data[44:49]
                status['gps'] = {
                    'fix': fix, 'sats': sats,
                    'lat': lat_e7 / 1e7 if fix else None,
                    'lon': lon_e7 / 1e7 if fix else None,
                    'heading': head_x10 / 10 if head_x10 >= 0 else None,
                }
            if len(data) >= 52:
                p_valid, p_ma, p_mv = data[49:52]
                status['power'] = {
                    'valid': p_valid,
                    'amps': p_ma / 1000.0 if p_valid else None,
                    'volts': p_mv / 1000.0 if p_valid else None,
                }
            if len(data) >= 53:
                # Battery pack mV from the VBAT line; -1 = invalid or stale.
                status['pack_volts'] = data[52] / 1000.0 if data[52] >= 0 else None
            if len(data) >= 56:
                # IMU roll/pitch in tenths of a degree (see diagnostics_block).
                v, r10, p10 = data[53:56]
                status['imu'] = {'valid': v,
                                 'roll': r10 / 10.0 if v else None,
                                 'pitch': p10 / 10.0 if v else None}
            if len(data) >= 97:
                status['pico_fw_expected'] = data[56]
                legs = []
                for i in range(4):
                    b = data[57 + i * 10:67 + i * 10]
                    age, fw, flags = b[0], b[1], b[2]
                    legs.append({
                        'age_ms': age if age >= 0 else None,
                        'fw': fw if fw >= 0 else None,
                        'pose': [x / 10.0 for x in b[3:6]] if flags & 1 else None,
                        'track_err': [x / 10.0 for x in b[6:9]] if flags & 2 else None,
                        'enc_errors': b[9],
                    })
                status['legs_diag'] = legs
            if len(data) >= 102:
                # See extra_readout in pi5_main: -1 = no data.
                dist_dm, hdop100, vis_ms, temp10, flags = data[97:102]
                status['wp_dist_m'] = dist_dm / 10.0 if dist_dm >= 0 else None
                status['hdop'] = hdop100 / 100.0 if hdop100 >= 0 else None
                status['vision_ms'] = vis_ms if vis_ms >= 0 else None
                status['cpu_temp_c'] = temp10 / 10.0 if temp10 >= 0 else None
                status['throttle_flags'] = flags if flags >= 0 else None
            if len(data) >= 183:
                # Event log, newest first (see events_block in pi5_main).
                n = max(0, min(20, data[102]))
                events = []
                for i in range(n):
                    t, kind, leg, joint = data[103 + i * 4:107 + i * 4]
                    events.append({
                        'time_unix': t,
                        'kind': EVENT_KIND_NAMES.get(kind, 'unknown'),
                        'leg': LEG_NAMES[leg] if 0 <= leg < 4 else None,
                        'joint': JOINT_CODE_NAMES.get(joint),
                    })
                status['events'] = events
            if len(data) >= 186:
                # See control_block in pi5_main.
                hold, reid, age_ds = data[183:186]
                status['manual_hold'] = hold
                status['reidentifying'] = reid
                status['client_age_s'] = age_ds / 10.0 if age_ds >= 0 else None
            if len(data) >= 195:
                # See terrain_block in pi5_main.
                status['terrain_available'] = data[186]
                status['terrain_enabled'] = data[187]
                status['terrain_state'] = data[188]
                status['terrain_stride'] = data[189]
                status['terrain_side'] = data[190]
                status['terrain_legs'] = list(data[191:195])
                self.terrain_mode = bool(data[187])
            self.homing_status = status

    def index(self):
        nav_btn_color = "#ff0000" if not self.nav_mode else "#00ff00"
        nav_text = "NAV MODE: OFF" if not self.nav_mode else "NAV MODE: ON"
        return dashboard_page.render(nav_text, nav_btn_color)

    def set_direction(self):
        try:
            angle = int(request.form.get('angle', 0))
        except ValueError:
            return "angle must be a whole number of degrees", 400
        if not -180 <= angle <= 180:
            return "angle must be between -180 and 180", 400
        self.current_direction = angle
        msg = Int32()
        msg.data = self.current_direction
        self.dir_pub.publish(msg)
        return "OK"

    def toggle_nav(self):
        """Toggles navigation mode state and publishes it to ROS 2."""
        going_on = not self.nav_mode
        if going_on and not self.homing_status.get('wp_total', 0):
            # The controller rejects AUTONOMOUS with an empty route; refuse here
            # too so the button does not flip on and bounce straight back.
            return jsonify({"ok": False, "nav_mode": self.nav_mode,
                            "error": "Add at least one waypoint before NAV MODE."}), 409
        self.nav_mode = going_on
        msg = Bool()
        msg.data = self.nav_mode
        self.nav_mode_pub.publish(msg)
        return jsonify({"ok": True, "nav_mode": self.nav_mode})

    def nav_control(self):
        """Route transport buttons. Body: form field action=start|pause|stop.
        Maps to nav_cmd 1/2/3 on the controller."""
        action = request.form.get('action', '')
        code = {'start': 1, 'pause': 2, 'stop': 3}.get(action)
        if code is None:
            return jsonify({"ok": False, "error": "action must be start, pause or stop"}), 400
        if action == 'start' and not self.homing_status.get('wp_total', 0):
            return jsonify({"ok": False, "error": "No route loaded. Add a waypoint and Send route first."}), 409
        msg = Int32()
        msg.data = code
        self.nav_cmd_pub.publish(msg)
        # Optimistic local mirror so the NAV MODE button reflects the press
        # before the next status frame; the status parse corrects it if wrong.
        if action == 'start':
            self.nav_mode = True
        elif action == 'stop':
            self.nav_mode = False
        return jsonify({"ok": True, "action": action})

    def toggle_avoid(self):
        """Toggles vision obstacle avoidance. Independent of nav mode -- it
        layers on top of manual steering and GPS waypoint following alike."""
        if not self.homing_status.get('avoid_available'):
            return jsonify({"ok": False, "avoid_mode": False,
                            "error": "Vision model not loaded on the Pi."}), 409
        self.avoid_mode = not self.avoid_mode
        msg = Bool()
        msg.data = self.avoid_mode
        self.avoid_pub.publish(msg)
        return jsonify({"ok": True, "avoid_mode": self.avoid_mode})

    def toggle_terrain(self):
        """Toggles the ToF terrain check (foothold checking). Like avoidance it
        only ever slows the robot, in manual and NAV mode alike."""
        if not self.homing_status.get('terrain_available'):
            return jsonify({"ok": False, "terrain_mode": False,
                            "error": "ToF camera not running on the Pi."}), 409
        self.terrain_mode = not self.terrain_mode
        msg = Bool()
        msg.data = self.terrain_mode
        self.terrain_pub.publish(msg)
        return jsonify({"ok": True, "terrain_mode": self.terrain_mode})

    def home_leg(self):
        try:
            leg_id = int(request.form.get('leg', -1))
        except ValueError:
            leg_id = -1
        if leg_id not in (0, 1, 2, 3):
            return jsonify({"ok": False, "error": "bad leg id"}), 400
        msg = Int32()
        msg.data = leg_id
        self.home_leg_pub.publish(msg)
        return jsonify({"ok": True})

    def stand(self):
        if not all(v == 1 for v in self.homing_status['homed']):
            return jsonify({"ok": False, "error": "Home every leg before Stand."}), 409
        msg = Bool()
        msg.data = True
        self.stand_pub.publish(msg)
        return jsonify({"ok": True})

    def go(self):
        if not (all(v == 1 for v in self.homing_status['homed']) and self.homing_status['standing'] == 1):
            return jsonify({"ok": False, "error": "Home every leg and Stand before Go."}), 409
        msg = Bool()
        msg.data = True
        self.go_pub.publish(msg)
        return jsonify({"ok": True})

    def stop(self):
        msg = Bool()
        msg.data = True
        self.stop_pub.publish(msg)
        return jsonify({"ok": True})

    def deactivate_leg(self):
        try:
            leg_id = int(request.form.get('leg', -1))
        except ValueError:
            leg_id = -1
        if leg_id not in (0, 1, 2, 3):
            return jsonify({"ok": False, "error": "bad leg id"}), 400
        msg = Int32()
        msg.data = leg_id
        self.deactivate_leg_pub.publish(msg)
        return jsonify({"ok": True})

    def reactivate_leg(self):
        try:
            leg_id = int(request.form.get('leg', -1))
        except ValueError:
            leg_id = -1
        if leg_id not in (0, 1, 2, 3):
            return jsonify({"ok": False, "error": "bad leg id"}), 400
        msg = Int32()
        msg.data = leg_id
        self.reactivate_leg_pub.publish(msg)
        return jsonify({"ok": True})

    def _client_seen(self):
        """A dashboard or app just polled: publish the client heartbeat
        (at most twice a second)."""
        now = time.monotonic()
        if now - self._last_client_hb >= 0.5:
            self._last_client_hb = now
            msg = Bool()
            msg.data = True
            self.client_hb_pub.publish(msg)

    def manual_hold(self):
        """Manual hold-in-place (march in place). Form field on=1/0 sets it;
        without it, toggles the state the controller last reported."""
        raw = request.form.get('on')
        if raw is None:
            new = not bool(self.homing_status.get('manual_hold'))
        else:
            new = raw.strip().lower() in ('1', 'true', 'on', 'yes')
        msg = Bool()
        msg.data = new
        self.manual_hold_pub.publish(msg)
        return jsonify({"ok": True, "manual_hold": new})

    def reidentify(self):
        """Rebuild the leg-to-UART map from fresh Pico announcements (~2.5 s).
        The controller refuses it while walking, starting or recovering."""
        if self.homing_status.get('walking'):
            return jsonify({"ok": False,
                            "error": "Stop walking before re-identifying legs."}), 409
        msg = Bool()
        msg.data = True
        self.reidentify_pub.publish(msg)
        return jsonify({"ok": True})

    def status(self):
        self._client_seen()
        # frame_age lets the dashboard tell a dead camera from a dropped stream.
        with self.lock:
            t = self.frame_time
        age = round(time.monotonic() - t, 2) if t else None
        return jsonify(dict(self.homing_status, frame_age=age,
                            tof_view_available=int(self.tof_source is not None),
                            tof_viewers=self.tof_viewers))

    # Names for the numeric codes in the status message. HEALTH_NAMES must match
    # HEALTH_BITS in pi5_main.py; AVOID_STATE_NAMES must match AvoidState.CODES
    # in vision_obstacle.py.
    HEALTH_NAMES = ('imu', 'gps', 'compass', 'power', 'camera', 'audio', 'tof', 'gamepad')
    # Optional hardware: reported, but absent is not a fault.
    OPTIONAL_HEALTH = ('gamepad',)
    JOINT_NAMES = ('roll', 'pitch', 'knee')
    AVOID_STATE_NAMES = ('off', 'clear', 'avoiding', 'clearing', 'blocked', 'escape')
    # Must match TerrainState.CODES / SIDE_CODES and Foothold.CODES in tof_terrain.py.
    TERRAIN_STATE_NAMES = ('off', 'clear', 'caution', 'slowed', 'blocked')
    TERRAIN_SIDE_NAMES = (None, 'left', 'right', 'both')
    FOOTHOLD_NAMES = ('safe', 'unknown', 'rough', 'slope', 'edge', 'step_up',
                      'swing_blocked', 'drop', 'occluded')
    COMPASS_POINTS = ('N', 'NE', 'E', 'SE', 'S', 'SW', 'W', 'NW')

    def api_state(self):
        """GET /api/state -- everything the robot reports, as one readable JSON
        document with named fields, real booleans and units in the key names
        (no bitmasks or index-into-an-array codes). Meant for clients such as
        the iOS app; /status is left unchanged for the web dashboard.

        Add ?compact=1 for a single-line response.
        """
        self._client_seen()
        s = self.homing_status
        with self.lock:
            t = self.frame_time
        frame_age = round(time.monotonic() - t, 2) if t else None

        def ma(v):
            return None if v is None or v < 0 else v    # -1 = no data

        cur = list(s.get('currents') or [])
        cur += [-1] * (24 - len(cur))
        homed = list(s.get('homed') or [0, 0, 0, 0])
        deact = list(s.get('deactivated') or [0, 0, 0, 0])
        diag = list(s.get('legs_diag') or [])
        diag += [_empty_leg_diag()] * (4 - len(diag))
        fw_expected = s.get('pico_fw_expected')
        legs = []
        for i, name in enumerate(LEG_NAMES):
            legs.append({
                'name': name,
                'index': i,
                'homed': homed[i] == 1,
                'deactivated': deact[i] == 1,
                # mA; right/left side of each driver, null when not reporting.
                'currents_ma': {
                    joint: {'right': ma(cur[i * 6 + j * 2]),
                            'left': ma(cur[i * 6 + j * 2 + 1])}
                    for j, joint in enumerate(self.JOINT_NAMES)
                },
                # null where the leg has not reported it.
                'link_age_ms': diag[i]['age_ms'],
                'firmware': diag[i]['fw'],
                'firmware_ok': (diag[i]['fw'] == fw_expected
                                if diag[i]['fw'] is not None and fw_expected is not None
                                else None),
                'angles_deg': (dict(zip(self.JOINT_NAMES, diag[i]['pose']))
                               if diag[i]['pose'] else None),
                'tracking_error_deg': (dict(zip(self.JOINT_NAMES, diag[i]['track_err']))
                                       if diag[i]['track_err'] else None),
                'encoder_errors': diag[i]['enc_errors'],
            })

        mask = s.get('health', 0x7F)
        health = {name: bool((mask >> i) & 1)
                  for i, name in enumerate(self.HEALTH_NAMES)}

        g = s.get('gps') or {}
        heading = g.get('heading')
        gps = {
            'fix': g.get('fix') == 1 and g.get('lat') is not None,
            'satellites': g.get('sats', 0),
            'lat': g.get('lat'),
            'lon': g.get('lon'),
            'heading_deg': heading,                 # true north, filtered
            'compass_point': (self.COMPASS_POINTS[int(round(heading / 45)) % 8]
                              if heading is not None else None),
            'hdop': s.get('hdop'),                  # lower is better; null = not reported
        }

        p = s.get('power') or {}
        amps, volts = p.get('amps'), p.get('volts')
        power = {
            'valid': bool(p.get('valid')),
            'rail_5v_amps': amps,
            'rail_5v_volts': volts,
            'rail_5v_watts': (round(amps * volts, 3)
                              if amps is not None and volts is not None else None),
            'pack_volts': s.get('pack_volts'),
        }

        wp_total, wp_index = s.get('wp_total', 0), s.get('wp_index', 0)
        code = s.get('avoid_state', 0)
        t_code = s.get('terrain_state', 0)
        t_side = s.get('terrain_side', 0)

        def _name(names, i):
            return names[i] if 0 <= i < len(names) else 'unknown'
        doc = {
            'meta': {
                'schema': 1,
                'time_unix': round(time.time(), 3),
                'uptime_s': round(time.monotonic() - self.started, 1),
            },
            'robot': {
                'all_homed': all(v == 1 for v in homed),
                'standing': s.get('standing') == 1,
                'walking': s.get('walking') == 1,
                'steering_deg': self.current_direction,   # last angle sent from a client
                'manual_hold': s.get('manual_hold') == 1,   # marching in place (manual mode)
                'reidentifying': s.get('reidentifying') == 1,
                'client_age_s': s.get('client_age_s'),
            },
            'legs': legs,
            'health': {
                'ok': all(up for n, up in health.items() if n not in self.OPTIONAL_HEALTH),
                'offline': [n for n, up in health.items()
                            if not up and n not in self.OPTIONAL_HEALTH],
                'subsystems': health,
                'mask': mask,
            },
            'gps': gps,
            'imu': {
                'valid': bool((s.get('imu') or {}).get('valid')),
                'roll_deg': (s.get('imu') or {}).get('roll'),     # + = right side down
                'pitch_deg': (s.get('imu') or {}).get('pitch'),   # + = nose up (if mounted right)
            },
            # ToF camera as a sensor, like imu/gps. 'valid' is the live health
            # bit (frames arriving). The depth picture itself is opt-in:
            # nothing is sent until a client opens /tof_feed.
            'tof': {
                'valid': health.get('tof', False),
                'view_available': self.tof_source is not None,
                'view_path': '/tof_feed',
                'viewers': self.tof_viewers,
                'max_viewers': tof_preview.MAX_VIEWERS,
            },
            'pico_firmware_expected': fw_expected,
            'power': power,
            'navigation': {
                'autonomous': s.get('nav_mode') == 1,
                'paused': s.get('nav_paused') == 1,
                'waypoint_index': wp_index,
                'waypoint_total': wp_total,
                'route_complete': wp_total > 0 and wp_index >= wp_total,
                # Meters to the waypoint being driven to; null without a fix or a route.
                'distance_to_waypoint_m': s.get('wp_dist_m'),
                # The last route sent from the dashboard or app.
                'waypoints': [{'lat': w[0], 'lon': w[1]} for w in self.waypoints],
            },
            'avoidance': {
                'available': s.get('avoid_available') == 1,
                'enabled': s.get('avoid_enabled') == 1,
                'state': (self.AVOID_STATE_NAMES[code]
                          if 0 <= code < len(self.AVOID_STATE_NAMES) else 'unknown'),
                'state_code': code,
                'steer_deg': s.get('avoid_steer', 0),
                'stride_pct': s.get('avoid_stride', 100),
                'inference_ms': s.get('vision_ms'),   # null = no fresh depth frame
            },
            'terrain': {
                'available': s.get('terrain_available') == 1,
                'enabled': s.get('terrain_enabled') == 1,
                'state': _name(self.TERRAIN_STATE_NAMES, t_code),
                'state_code': t_code,
                'stride_pct': s.get('terrain_stride', 100),
                'blocked_side': (self.TERRAIN_SIDE_NAMES[t_side]
                                 if 0 <= t_side < len(self.TERRAIN_SIDE_NAMES) else None),
                # Foothold at the full stride, per leg (FL, FR, RR, RL).
                'footholds': {LEG_NAMES[i]: _name(self.FOOTHOLD_NAMES, c)
                              for i, c in enumerate(s.get('terrain_legs') or [0] * 4)},
                # Live depth view, streamed only while a client has it open.
                'depth_view': {
                    'available': self.tof_source is not None,
                    'path': '/tof_feed',
                    'max_fps': tof_preview.PREVIEW_HZ,
                    'range_cm': tof_preview.PREVIEW_MAX_CM,
                    'viewers': self.tof_viewers,
                    'max_viewers': tof_preview.MAX_VIEWERS,
                },
            },
            'pi': dict({'cpu_temp_c': s.get('cpu_temp_c'),
                        'throttle_flags': s.get('throttle_flags')},
                       **(_throttle_bits(s.get('throttle_flags')) or {})),
            # STALL / CONTACT / ABORTED, newest first.
            'events': list(s.get('events') or []),
            'camera': {
                'frame_age_s': frame_age,
                'live': frame_age is not None and frame_age <= 2,
            },
        }
        indent = None if request.args.get('compact') else 2
        return Response(json.dumps(doc, indent=indent) + '\n',
                        mimetype='application/json',
                        headers={'Cache-Control': 'no-store'})

    def get_waypoints(self):
        """The browser's working copy of the route. Sent on page load so a
        reload restores whatever was last entered here."""
        return jsonify({"waypoints": self.waypoints})

    def set_waypoints(self):
        """Accept an edited route from the dashboard and publish it to the
        controller. Body is JSON {"waypoints": [[lat, lon], ...]}.

        Validated here for a clean UI error; Navigator re-validates on the
        controller side because ROS messages can arrive from anywhere.
        """
        payload = request.get_json(silent=True)
        raw = payload.get("waypoints") if isinstance(payload, dict) else None
        if not isinstance(raw, list):
            return jsonify({"ok": False,
                            "error": "Send {\"waypoints\": [[lat, lon], ...]}."}), 400
        clean, flat = [], []
        for pair in raw:
            try:
                lat, lon = float(pair[0]), float(pair[1])
            except (TypeError, ValueError, IndexError, KeyError):
                return jsonify({"ok": False,
                                "error": "Every point needs a numeric latitude and longitude."}), 400
            if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
                return jsonify({"ok": False,
                                "error": f"({lat}, {lon}) is outside valid latitude/longitude range."}), 400
            clean.append([lat, lon])
            flat += [lat, lon]
        self.waypoints = clean
        msg = Float64MultiArray()
        msg.data = flat
        self.waypoints_pub.publish(msg)
        return jsonify({"ok": True, "count": len(clean)})

    def update_frame(self, frame):
        with self.lock:
            self.output_frame = frame
            self.frame_seq += 1
            self.frame_time = time.monotonic()

    def generate(self):
        # Only send NEW frames. The old loop re-encoded the last frame forever,
        # so a dead camera looked like a live (frozen) feed with no error.
        last_seq = -1
        while True:
            with self.lock:
                frame, seq = self.output_frame, self.frame_seq
            if frame is None or seq == last_seq:
                time.sleep(0.01)
                continue
            last_seq = seq
            # Encode outside the lock so a slow client cannot stall update_frame.
            flag, jpg = cv2.imencode(".jpg", frame)
            if flag:
                yield (b'--frame\r\nContent-Type: image/jpeg\r\n\r\n' + jpg.tobytes() + b'\r\n')

    def video_feed(self):
        return Response(self.generate(), mimetype='multipart/x-mixed-replace; boundary=frame')

    # ---- live depth view ---------------------------------------------------

    def set_tof_source(self, source):
        """source(): (depth_cm, frame_time) of the ToF camera's newest frame,
        or (None, None). Called by pi5_main once the camera is running."""
        self.tof_source = source

    def _release_tof_viewer(self):
        with self.tof_lock:
            self.tof_viewers = max(0, self.tof_viewers - 1)

    def tof_feed(self):
        """GET /tof_feed -- the depth view (see tof_preview.py). Nothing is
        encoded or sent unless a client has this open."""
        if self.tof_source is None:
            return Response("ToF camera not running on the Pi.\n", status=503,
                            mimetype='text/plain')
        with self.tof_lock:
            if self.tof_viewers >= tof_preview.MAX_VIEWERS:
                return Response(f"Depth view already open on {tof_preview.MAX_VIEWERS} "
                                "devices. Close one first.\n", status=429,
                                mimetype='text/plain')
            self.tof_viewers += 1
        parts = tof_preview.ViewerStream(
            tof_preview.mjpeg_parts(lambda: self.tof_source()), self._release_tof_viewer)
        return Response(parts, mimetype='multipart/x-mixed-replace; boundary=frame',
                        headers={'Cache-Control': 'no-store'})

    # Also served on plain HTTP port 80, so the dashboard opens at
    # http://apex.local with no ":5000" to remember (apex.local is announced on
    # the hotspot by the host -- see HARDWARE.md). Best effort: binding 80 needs
    # root, which the robot's container has; anywhere else it is skipped.
    EXTRA_PORTS = (80,)

    def run(self):
        flask_thread = threading.Thread(target=lambda: self.app.run(
            host=self.host, port=self.port, debug=False, threaded=True, use_reloader=False
        ), daemon=True)
        flask_thread.start()

        from werkzeug.serving import make_server
        for port in self.EXTRA_PORTS:
            try:
                server = make_server(self.host, port, self.app, threaded=True)
            except (OSError, SystemExit) as e:
                print(f"[DASH] not also serving on port {port}: {e}")
                continue
            threading.Thread(target=server.serve_forever, daemon=True).start()
            print(f"[DASH] also serving on port {port}")
