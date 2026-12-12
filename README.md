**⚠️ This is an ongoing project. The code, CAD, and documentation are all actively being developed and are not final.**
 
---
 
# **A**.**P**.**E**.**X**. — **A**utonomous **P**recision **Ex**ploration
 
APEX is a fully custom-built quadruped robot dog designed and coded from scratch.

APEX is designed to walk across varied outdoor terrain using real-time inverse kinematics, stay balanced using an IMU, navigate to GPS waypoints autonomously, and stream live camera footage back to any device over WiFi. Onboard ML-based obstacle avoidance is built and awaiting tuning on the hardware, for fully autonomous terrain exploration.
 
![Status](https://img.shields.io/badge/status-in%20progress-yellow)
![Platform](https://img.shields.io/badge/SBC-Raspberry%20Pi%205-red)
![Firmware](https://img.shields.io/badge/MCU-RP2350%20%C3%974-blue)
![License](https://img.shields.io/badge/license-MIT-green)

![APEX render in the field](Photos/APEX_in_field.jpg)
 
---

## Features

- **Inverse Kinematics** — custom 3-link IK/FK engine computing joint angles for all four legs in real time
- **Body-Twist Steering** — the body yaws in place or arcs while walking, instead of tank-style steering
- **IMU Stabilization** — per-leg height correction keeps the body level on uneven ground
- **GPS Navigation** — follows waypoints entered live from the dashboard, then holds position at the end
- **ML Obstacle Avoidance** — a pretrained depth model turns the webcam feed into steering around obstacles
- **Live Video Streaming** — webcam feed to any device on the same network
- **Mission Control Dashboard** — web UI for homing, standing, walking, steering and navigation; works with no internet
- **Fault-Tolerant Sensors** — every sensor runs on its own thread, so a dead one degrades safely instead of freezing the robot
- **ROS 2 Integration** — dashboard and controller talk over ROS 2 topics
- **Per-Motor Current Sensing** — every motor driver's current is read and shown live on the dashboard; a mid-swing spike can be treated as an early foot touchdown and trigger recovery (off until its thresholds are calibrated on the bench)

For how all of this works, see **[TECHNICAL.md](TECHNICAL.md)**.

---

## Gallery

<table>
  <tr>
    <td align="center"><img src="Photos/APEX_isometric_view.jpg" width="400" alt="APEX isometric view"><br>Isometric</td>
    <td align="center"><img src="Photos/APEX_front_view.jpg" width="400" alt="APEX front view"><br>Front</td>
  </tr>
  <tr>
    <td align="center"><img src="Photos/APEX_side_view.jpg" width="400" alt="APEX side view"><br>Side</td>
    <td align="center"><img src="Photos/APEX_top_view.jpg" width="400" alt="APEX top view"><br>Top</td>
  </tr>
</table>

More renders are in [Photos/](Photos/).

---
 
## BOM
 
For the full, up-to-date bill of materials, see the [APEX BOM on Google Sheets](https://docs.google.com/spreadsheets/d/1m-T2-i6hj74-5jb7eDYWLMdHvXfgs2ABYw7gbwLl6ZI/edit?usp=sharing).

---
 
## Getting Started
 
> Full setup instructions are a work in progress.
 
### Pi 5 Requirements
 
```bash
pip install -r Code/Pi5/requirements.txt
```

ROS 2 (Humble or later) is a separate apt install, needed only for `pi5_main.py`. To test without ROS, use `single_leg_test.py`.

- **Optional pieces:** obstacle avoidance (`onnxruntime` + the depth model) and the status OLED (`luma.oled`). If either is missing, everything else still runs.
- **Missing hardware is OK:** a dead IMU, GPS, compass, camera, power monitor or speaker won't stop the boot. It shows as FAIL in the boot log and on the OLED, and the dashboard shows an amber "running degraded" banner.
- **Private settings:** copy `Code/Pi5/.env.example` to `Code/Pi5/.env` and fill it in (currently the Bluetooth speaker's MAC). `.env` is gitignored.
- **Wiring and `/boot/firmware/config.txt`:** every I2C bus, UART and header pin is in [HARDWARE.md](HARDWARE.md).
 
### Running the single-leg test
 
```bash
cd Code/Pi5
python3 single_leg_test.py
```
 
Then open `http://<pi-ip>:5000` in a browser for the control panel and live camera feed. Nothing moves until you place the leg in the home pose by hand (roll 90°, pitch 0°, knee 180°) and press **HOME**, then **START**, which ramps it into the gait. **RELAX** cuts motor drive without losing the home position.
 
### Running full production
 
```bash
cd Code/Pi5
source /opt/ros/<distro>/setup.bash      # e.g. humble, jazzy, lyrical
python3 pi5_main.py
```

On the robot this runs inside a ROS 2 Docker container (privileged, host networking) with a Python venv for the pip packages. Stop it with Ctrl+C or `pkill -f pi5_main`; either way it shuts down cleanly: a walking robot is settled to the stand pose and held there, and the OLED shows "stopped". If the process dies without cleaning up (`kill -9`, a crash, a pulled cable), each Pico notices the missing heartbeat within 1 s and stops walking.
 
### Pico Firmware
 
The leg controllers are Raspberry Pi Pico 2 boards (RP2350). Flash each one with the MicroPython build for the Pico 2, then copy the contents of `Code/Pico/` to the Pico filesystem. The main loop starts automatically on boot. **The legs do not move on their own** -- each Pico just holds its power-on position under light PID until it's homed. From the web dashboard: home each leg individually, then **Stand**, then **Go**. A **Stop** control cuts motor power without losing homing. Home is only accepted while the robot is stopped, and a Pico refuses all motion until it has been homed since it last powered up.
 
### ⚠ Before powering the motors
 
- **Re-flash all four Picos and update the Pi in the same session.** The Pi sends a heartbeat the firmware now requires, Stand ramps from the position each Pico reports, and the Pico refuses motion until homed, so old firmware with new Pi code (or the reverse) will not work. See the banners in `ENGINEERING_NOTES.md`.
- **`ENABLE_WATCHDOG = True` in `pico_main.py`** resets a board about 2 s after you stop the script in Thonny. Set it to `False` for bench sessions in the REPL, and back to `True` before the robot carries its weight.
- **Copy every file in `Code/Pico/`** to each board, including `mcp3208.py`, `current_sense.py` and `contact_detect.py`.
- **The touchdown abort ships disabled** (`TOUCHDOWN_AMPS` all `None` in `pico_main.py`); uncalibrated placeholders tripped on the first swing. To turn it on, log each joint's current on the stand with the foot swinging in the air and then pressed down, and set each threshold between the two. Do this after flashing the current-channel fix. See `ENGINEERING_NOTES.md` → *Ground contact — current sensing replaced the FSR*.
- **Set `LEG_ID`** on each board — all four currently ship as `0`.
- **Check the IMU roll/pitch signs on a stand.** Levelling assumes right-side-down is positive roll and nose-up is positive pitch. If either axis is bolted in backwards the correction is positive feedback and will drive the robot over. The dashboard's **Diagnostics** panel shows the live readings; steps are in `ENGINEERING_NOTES.md` → *Before you walk it*.
 
---
 
## iOS App

The new [`iOS App/`](iOS%20App/) folder holds **APEX Mission Control**, a native SwiftUI app for controlling the robot from an iPhone. It talks to the same Flask server as the web dashboard and covers driving with the live camera feed, homing / stand / go / stop, GPS route editing on a map, obstacle avoidance, subsystem health and motor currents.

More details, and a guide to installing it on your own phone, are coming soon.

---

## Windows App

The [`Windows App/`](Windows%20App/) folder holds **APEX Mission Control** for Windows, a desktop version of the iOS app. It talks to the same Flask server, shows whether the laptop is on the `APEXWifi` network, and finds the robot automatically. Double-click `build_exe.bat` to build `dist\APEXMissionControl.exe`; see the [Windows App README](Windows%20App/README.md) for details. If Windows Smart App Control blocks the `.exe`, double-click `run_apex.bat` in that folder instead, which runs the app with Python.

---

## Project Status
 
| Component | Status |
|---|---|
| IK / FK engine | Complete |
| Gait generation | Complete |
| Pico PID motor control | Complete |
| Pi-Pico serial protocol | Complete — frames stage on the Pico, re-sends rate-limited to 10 Hz, heartbeat with a 1 s timeout on each Pico |
| IMU stabilization | Complete — **verify the roll/pitch signs on a stand first** |
| GPS navigation | Complete |
| Camera streaming | Complete |
| Recovery path | Complete |
| Homing / Stand / Go / Stop dashboard workflow | Complete |
| ML obstacle avoidance | Built, needs hardware tuning |
| Motor stall protection (software) | Complete — trips when full duty accumulates with the encoder not turning, including while walking; needs a bench check |
| Per-motor current sensing (BTS7960 `IS`, MCP3208) | Built, not yet run on hardware |
| Foot-contact abort (current-based, replaces FSR) | Built, shipped disabled — thresholds need bench calibration |
| Motor Currents dashboard panel | Complete |
| Diagnostics panel (IMU, Pico link/firmware, angles and tracking error, Pi health, HDOP, waypoint distance, vision time, event log) | Complete — web dashboard, iOS app and Windows app |
| Manual-driving safety: client link watchdog (stops and stands if the dashboard/app goes quiet for 3 s), hold in place, re-identify legs | Complete — simulated, needs a bench check |
| Mechanical build | In progress |
| Custom PCB | In progress |
| CAD files | In progress |
| Structural FEA (ANSYS) | In progress — mounting bracket first |
 
---

## Future Upgrades

- **Terrain-aware foothold selection:** add a forward-facing time-of-flight depth camera (such as the Arducam ToF camera) on the front of the body, pitched down, to build a height map of the terrain ahead and choose accurate foothold locations. This requires registering each depth frame using the IMU and leg odometry, then feeding an elevation map into the gait planner. Setup steps are in [HARDWARE.md](HARDWARE.md#tof-depth-camera-arducam-b0410).
 
---
 
## Repo Structure
 
```
APEX/
├── Code/
│   ├── Pi5/             # Raspberry Pi 5 code (ROS 2 node, dashboard, sensors, vision)
│   └── Pico/            # RP2350 (Raspberry Pi Pico 2) MicroPython firmware (one copy runs on every leg)
├── CAD/                 # Fusion 360 leg and body models, PCB V1 design and Gerber files
├── ANSYS FEA/           # ANSYS Workbench structural rigidity analyses of components
├── Photos/              # CAD renders
├── iOS App/             # SwiftUI Mission Control app for iPhone
├── Windows App/         # Python Mission Control app for Windows, builds to an .exe
├── README.md            # This file
├── TECHNICAL.md         # How it works: architecture, protocol, gait, control loop, vision, dashboard
├── HARDWARE.md          # Pi 5 buses and pins, config.txt, OLED, Pico boards, speaker
└── ENGINEERING_NOTES.md # Open issues, bench checklists, resolved defects, planned work
```

### Downloading the CAD files

The Fusion 360 files (`.f3z`, `.f3d`) are stored with [Git LFS](https://git-lfs.com). GitHub's **Code → Download ZIP** does not include LFS content, so it gives you tiny (~130 byte) placeholder files that Fusion cannot open. To get the real files, either:

- **Clone with Git LFS:** install Git LFS, then

  ```bash
  git lfs install
  git clone https://github.com/DavidShapsis/APEX.git
  ```

  If you already cloned without LFS, run `git lfs pull` inside the repo.
- **Download a single file:** open the file on GitHub and click the download button.
 
---
 
## Contact
 
Questions or inquiries: [apex.quadrupedalrobot@gmail.com](mailto:apex.quadrupedalrobot@gmail.com)

**Want your own APEX?** Whether it's for educational, personal, commercial, or any other use, email [apex.quadrupedalrobot@gmail.com](mailto:apex.quadrupedalrobot@gmail.com) to purchase one.

---

## License

MIT
 
---