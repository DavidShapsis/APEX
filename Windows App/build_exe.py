"""Builds dist/APEXMissionControl.exe with PyInstaller (run on Windows).

    python -m pip install -r requirements.txt pyinstaller==6.22.3
    python build_exe.py

The .exe holds the launcher (apex_launcher.py), Python, Tkinter, Pillow, ffmpeg
(from imageio-ffmpeg, for video recording) and a copy of the app code
("built-in code"). The app code is packed as plain files, not compiled in, so
"Update from repo" can swap it for newer code without rebuilding the .exe.
"""
import os
import sys

import PyInstaller.__main__

HERE = os.path.dirname(os.path.abspath(__file__))
NAME = "APEXMissionControl"
# every app module: apex_station.py plus all ax_*.py in this folder
APP_FILES = ["apex_station.py"] + sorted(f for f in os.listdir(HERE) if f.startswith("ax_") and f.endswith(".py"))

os.chdir(HERE)
args = [
    "apex_launcher.py",
    "--noconfirm", "--clean", "--onefile", "--windowed",
    "--name", NAME,
    "--collect-all", "imageio_ffmpeg",
    "--hidden-import", "PIL._tkinter_finder",
    "--add-data", "assets{}builtin_code/assets".format(os.pathsep),
    "--icon", os.path.join("assets", "logo.ico"),
]
for f in APP_FILES:
    args += ["--add-data", "{}{}builtin_code".format(f, os.pathsep)]
    args += ["--exclude-module", os.path.splitext(f)[0]]

print("PyInstaller", " ".join(args))
PyInstaller.__main__.run(args)
exe = os.path.join(HERE, "dist", NAME + (".exe" if sys.platform == "win32" else ""))
print("\nBuilt:", exe if os.path.exists(exe) else "(not found, check the output above)")
