# APEX Mission Control for Windows

The iOS app's features in a desktop layout modeled on the Rocket Ground Station.

## Build the .exe
1. Install 64-bit Python 3.12 from python.org (3.11 or newer works).
2. While on a network with internet, double-click `build_exe.bat`.
3. The result is `dist\APEXMissionControl.exe`. It does not need Python.

`run_apex.bat` runs it from source instead.

## If Windows blocks the app (Smart App Control)
The built `.exe` is not code-signed, so Windows 11 Smart App Control may block it,
and it has no way to allow a single app. Run the app from source instead: in this
folder, double-click `run_apex.bat`. It starts the app with Python (from the
`.venv` folder it creates on first run), not with the unsigned `.exe`. If the
`.bat` itself is blocked, open Terminal in this folder and run:

```
.venv\Scripts\python.exe apex_launcher.py
```

The other option is turning Smart App Control off (Windows Security, App &
browser control, Smart App Control settings, Off).

## Connect
Join `APEXWifi` and open the app. The `auto` address tries 10.42.0.1, apex.local
and robodog.local, each on port 80 and then 5000. The top bar shows whether the
laptop is on APEXWifi, and separately whether the robot answers. To reach it over
another network, type its address in Settings, Robot.

## Notes
- Copying text: drag to highlight any of the value tables or the log, then Ctrl+C,
  or right-click for Copy, Copy line and Copy all. Right-click any other text to copy it.
  All fields tab: right-click a row, or select rows and Ctrl+C.
- Depth view: Systems, Terrain Check (ToF), "Depth view". It streams only while on.
- Minimizing the app stops polling, so a manual walk settles to a stand after 3 s,
  the same as backgrounding the iOS app.
- Photos and videos: `Pictures\APEX`. Session logs and settings: next to the .exe.
- Map imagery needs internet. Street: OpenStreetMap. Satellite: NJ 2020 orthos.
- "+ Me" uses Windows location, which can be rough on a laptop without GPS.
- Update from repo works once this folder is pushed to GitHub as `Windows App`.
  It downloads the whole APEX repo, so it can take a while.
