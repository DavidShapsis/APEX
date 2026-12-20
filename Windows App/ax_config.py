"""Constants shared by the app: name and version, colors, network details,
layout defaults and small font helpers."""

import os
import tkinter.font as tkfont

APP_NAME = "APEX Mission Control"
VERSION = "1.1"

# Robot network. The Pi hosts APEXWifi with NetworkManager "shared" mode and is
# 10.42.0.1 on it. stream_server.py listens on 5000, and also on 80 when it can.
APEX_SSID = "APEXWifi"
APEX_PI_IP = "10.42.0.1"
APEX_SUBNET = "10.42.0."
AUTO_HOSTS = [APEX_PI_IP, APEX_PI_IP + ":5000", "apex.local", "apex.local:5000",
              "robodog.local", "robodog.local:5000"]
AUTO = "auto"

# Pack thresholds. Keep in step with PACK_LOW_MV / PACK_CUTOFF_MV in pi5_main.py.
PACK_LOW_V = 10.5
PACK_CUTOFF_V = 9.9

# Motor current highlight, display only (same as the iOS app).
WARN_MA, HIGH_MA = 5000, 8000

LEG_NAMES = ["FL", "FR", "RR", "RL"]
JOINT_NAMES = ["Roll", "Pitch", "Knee"]
SUBSYSTEMS = ["IMU", "GPS", "Compass", "Power monitor", "Camera", "Audio", "ToF camera", "Game controller"]
# May be absent without being a fault (gamepad_node.py link, health bit 7).
OPTIONAL_SUBSYSTEMS = ["Game controller"]

# "night" matches Theme.swift in the iOS app.
PALETTES = {
    "night": {
        "bg": "#08080a", "panel": "#141417", "panel2": "#1c1c21", "well": "#0c0c0f",
        "line": "#2a2a31", "fg": "#e9e9ec", "muted": "#8b8b95", "accent": "#e01020",
        "accent_hi": "#ff2a3a", "amber": "#f0a020", "good": "#4ade80", "bad": "#ff3b30",
        "btn": "#17171b", "btn_hover": "#232329", "btn_line": "#2e2e36",
        "stop_bg": "#240a0d", "stop_line": "#7a1018", "stop_fg": "#ff9098",
        "go_bg": "#0c2a16", "go_line": "#1c7a3e", "go_fg": "#7ff0a8",
        "hold_bg": "#2a2406", "hold_fg": "#ffce7a", "deg_bg": "#2a1c06",
        "banner_red": "#9d0c17", "banner_amber": "#7a5c10", "disabled_fg": "#55555e",
    },
    "day": {
        "bg": "#eef0f3", "panel": "#ffffff", "panel2": "#e6e8ec", "well": "#f6f7f9",
        "line": "#d3d6dc", "fg": "#141418", "muted": "#5a5a66", "accent": "#c40c1c",
        "accent_hi": "#e01020", "amber": "#9a6700", "good": "#1a7f37", "bad": "#cf222e",
        "btn": "#f1f2f5", "btn_hover": "#e2e4e9", "btn_line": "#c8ccd3",
        "stop_bg": "#fde8ea", "stop_line": "#e5949b", "stop_fg": "#8f0b15",
        "go_bg": "#e3f6e9", "go_line": "#8fcea5", "go_fg": "#12602a",
        "hold_bg": "#fff3d6", "hold_fg": "#6e4a00", "deg_bg": "#fff3d6",
        "banner_red": "#b3111d", "banner_amber": "#8a6a14", "disabled_fg": "#a2a5ad",
    },
}

DEFAULT_LAYOUT = {"left": True, "right": True, "log": True, "left_w": 300, "right_w": 370,
                  "route_w": 370}

HERE = os.path.dirname(os.path.abspath(__file__))
ASSETS = os.path.join(HERE, "assets")


def _pick(names, fallback):
    families = set(tkfont.families())
    for name in names:
        if name in families:
            return name
    return fallback


def ui_font():
    return _pick(("Segoe UI", "Helvetica Neue", "DejaVu Sans", "Arial"), "TkDefaultFont")


def mono_font():
    return _pick(("Consolas", "Cascadia Mono", "DejaVu Sans Mono", "Courier New"), "TkFixedFont")
