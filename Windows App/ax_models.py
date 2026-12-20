"""Data from the robot and the text built from it. No GUI code.

parse_status() mirrors Models.swift: every field has a default, so an older
controller that sends a shorter status still works."""

import time

from ax_config import PACK_LOW_V, PACK_CUTOFF_V, LEG_NAMES, SUBSYSTEMS, OPTIONAL_SUBSYSTEMS


def default_status():
    return {
        "homed": [0, 0, 0, 0], "standing": 0, "walking": 0, "deactivated": [0, 0, 0, 0],
        "avoid_available": 0, "avoid_enabled": 0, "avoid_state": 0, "avoid_steer": 0,
        "avoid_stride": 100, "wp_index": 0, "wp_total": 0, "nav_mode": 0, "nav_paused": 0,
        "health": 0x7F, "currents": [-1] * 24,
        "gps": {"fix": 0, "sats": 0, "lat": None, "lon": None, "heading": None},
        "pack_volts": None, "terrain_available": 0, "terrain_enabled": 0, "terrain_state": 0,
        "terrain_stride": 100, "terrain_side": 0, "terrain_legs": [0, 0, 0, 0],
    }


def parse_status(raw):
    """Merge GET /status over the defaults. Raises ValueError if it is not the robot."""
    if not isinstance(raw, dict) or "homed" not in raw:
        raise ValueError("That address answered, but not with APEX status data.")
    s = default_status()
    for key, value in raw.items():
        if value is not None or key == "pack_volts":
            s[key] = value
    for key, size, fill in (("homed", 4, 0), ("deactivated", 4, 0), ("currents", 24, -1),
                            ("terrain_legs", 4, 0)):
        s[key] = list(s[key]) + [fill] * max(0, size - len(s[key]))
    gps = dict(default_status()["gps"])
    gps.update(s.get("gps") or {})
    s["gps"] = gps
    return s


def homed_count(s):
    return sum(1 for v in s["homed"][:4] if v == 1)


def all_homed(s):
    return homed_count(s) == 4


def pack_low(s):
    return s["pack_volts"] is not None and s["pack_volts"] < PACK_LOW_V


def pack_critical(s):
    return s["pack_volts"] is not None and s["pack_volts"] < PACK_CUTOFF_V


def subsystem_up(s, index):
    return (s["health"] >> index) & 1 == 1


def offline_subsystems(s):
    return [name for i, name in enumerate(SUBSYSTEMS)
            if name not in OPTIONAL_SUBSYSTEMS and not subsystem_up(s, i)]


def subsystem_text(name, up):
    """Display text for one subsystem: optional hardware reads Connected / Not connected."""
    if name in OPTIONAL_SUBSYSTEMS:
        return "Connected" if up else "Not connected"
    return "Online" if up else "Offline"

def gps_coordinate(s):
    g = s["gps"]
    if g["fix"] == 1 and g["lat"] is not None and g["lon"] is not None:
        return (g["lat"], g["lon"])
    return None


def compass_point(heading):
    if heading is None:
        return ""
    return ["N", "NE", "E", "SE", "S", "SW", "W", "NW"][int(round(heading / 45.0)) % 8]


def current_ma(s, leg, joint, side):
    """mA for [leg][joint][side] (side 0 = R, 1 = L), or None when no data."""
    value = s["currents"][leg * 6 + joint * 2 + side]
    return value if value is not None and value >= 0 else None


def legs_reporting_current(s):
    return sum(1 for leg in range(4) if any(
        current_ma(s, leg, j, 0) is not None and current_ma(s, leg, j, 1) is not None for j in range(3)))


def route_message(s):
    total, index = s["wp_total"], s["wp_index"]
    if total == 0:
        msg = "No route. Add at least one waypoint to enable NAV MODE."
    elif index >= total:
        msg = "Route complete ({0}/{0}). Holding position.".format(total)
    else:
        msg = "Driving to waypoint {} of {}".format(index + 1, total)
    if s["nav_paused"] == 1:
        return "PAUSED: " + msg
    if s["nav_mode"] != 1:
        return "Nav off: " + msg
    return msg


# (label, palette color, detail). Must match AvoidState.CODES in vision_obstacle.py.
AVOID_STATES = {
    1: ("CLEAR", "good", "Path clear, navigation steering"),
    2: ("AVOIDING", "amber", "Obstacle ahead, committed to a detour"),
    3: ("CLEARING", "amber", "Driving past before turning back"),
    4: ("BLOCKED", "bad", "No gap, marching in place"),
    5: ("ESCAPE", "bad", "Arcing to find a way out"),
}

# Must match TerrainState.CODES in tof_terrain.py.
TERRAIN_STATES = {
    1: ("CLEAR", "good", "Every touchdown checked safe"),
    2: ("CAUTION", "amber", "Ground under the front feet not mapped yet, half stride"),
    3: ("SLOWED", "amber", "Hazard ahead, stride shortened to land short of it"),
    4: ("BLOCKED", "bad", "No safe stride, marching in place"),
}

# Wire codes from Foothold.SEVERITY, as stream_server.py names them.
FOOTHOLDS = ["safe", "unknown", "rough", "slope", "edge", "step up", "swing blocked", "drop", "hole"]


def avoid_info(code):
    return AVOID_STATES.get(code, ("OFF", "muted", "Not running"))


def terrain_info(code):
    return TERRAIN_STATES.get(code, ("OFF", "bad", "No depth frames, walking unchecked"))


def foothold_text(s):
    return "  ".join("{} {}".format(LEG_NAMES[i], FOOTHOLDS[c] if 0 <= c < len(FOOTHOLDS) else "?")
                     for i, c in enumerate(s["terrain_legs"][:4]))


# ---------------------------------------------------------------- waypoints

def parse_coord(text, limit):
    try:
        value = float(str(text).strip())
    except ValueError:
        return None
    return value if -limit <= value <= limit else None


def split_pair(text):
    """Google Maps "copy coordinates" gives "lat, lon" as one string."""
    parts = [p for p in str(text).replace(",", " ").split() if p]
    if len(parts) != 2:
        return None
    try:
        float(parts[0])
        float(parts[1])
    except ValueError:
        return None
    return parts[0], parts[1]


# ---------------------------------------------------------------- formatting
# for /api/state, where every value may be null or missing

def dig(obj, *path):
    for key in path:
        if not isinstance(obj, dict):
            return None
        obj = obj.get(key)
    return obj


def fmt(value, digits=2, unit=""):
    if value is None:
        return "--"
    return "{:.{}f}{}".format(value, digits, unit)


def yes_no(value):
    return "--" if value is None else ("Yes" if value else "No")


def up_down(value):
    return "--" if value is None else ("Online" if value else "Offline")


def whole(value):
    return "--" if value is None else str(int(round(value)))


def uptime(seconds):
    if seconds is None:
        return "--"
    t = int(seconds)
    h, m, s = t // 3600, (t % 3600) // 60, t % 60
    return "{}h {}m {}s".format(h, m, s) if h else "{}m {}s".format(m, s)


def linked(leg):
    age = leg.get("link_age_ms")
    return age is not None and age <= 1000


def link_text(leg):
    age = leg.get("link_age_ms")
    if age is None:
        return "never heard"
    return "{} ms".format(int(round(age))) if age < 10000 else "{} s ago".format(int(round(age / 1000.0)))


def firmware_text(leg):
    if leg.get("firmware") is not None:
        return whole(leg["firmware"])
    return "old" if linked(leg) else "--"


def joint_triple(joints):
    if not joints or any(joints.get(k) is None for k in ("roll", "pitch", "knee")):
        return "--"
    return "{:.1f} / {:.1f} / {:.1f}".format(joints["roll"], joints["pitch"], joints["knee"])


def throttle_text(pi):
    """Returns (text, palette color)."""
    if not pi or pi.get("throttle_flags") is None:
        return "--", "muted"
    now = [name for key, name in (("under_voltage_now", "under-voltage"), ("freq_capped_now", "freq capped"),
                                  ("throttled_now", "throttled"), ("soft_temp_limit_now", "temp limit"))
           if pi.get(key)]
    if now:
        return ", ".join(now), "bad"
    past = [name for key, name in (("under_voltage_since_boot", "under-voltage"),
                                   ("throttled_since_boot", "throttled")) if pi.get(key)]
    if past:
        return "earlier: " + ", ".join(past), "amber"
    return "none", "fg"


def distance_text(meters):
    if meters is None:
        return "--"
    return "{:.1f} m".format(meters) if meters < 1000 else "{:.2f} km".format(meters / 1000.0)


def clock_text(unix):
    if unix is None:
        return "--:--:--"
    try:
        return time.strftime("%H:%M:%S", time.localtime(unix))
    except (OverflowError, OSError, ValueError):
        return "--:--:--"


def flatten(obj, prefix=""):
    """/api/state as (dotted.name, value) rows for the All fields view."""
    rows = []
    if isinstance(obj, dict):
        for key, value in obj.items():
            rows += flatten(value, prefix + "." + str(key) if prefix else str(key))
    elif isinstance(obj, list):
        for i, value in enumerate(obj):
            name = value.get("name") if isinstance(value, dict) else None
            rows += flatten(value, "{}.{}".format(prefix, name or i))
        if not obj:
            rows.append((prefix, "[]"))
    else:
        rows.append((prefix, "null" if obj is None else str(obj)))
    return rows
