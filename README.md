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

<details>
<summary>Details (click to expand)</summary>

```bash
pip install -r Code/Pi5/requirements.txt
```

ROS 2 (Humble or later) is a separate apt install, needed only for `pi5_main.py`. To test without ROS, use `single_leg_test.py`.

- **Optional pieces:** obstacle avoidance (`onnxruntime` + the depth model) and the status OLED (`luma.oled`). If either is missing, everything else still runs.
- **Missing hardware is OK:** a dead IMU, GPS, compass, camera, power monitor or speaker won't stop the boot. It shows as FAIL in the boot log and on the OLED, and the dashboard shows an amber "running degraded" banner.
- **Private settings:** copy `Code/Pi5/.env.example` to `Code/Pi5/.env` and fill it in (the Bluetooth speaker's MAC and the game controller's MAC). `.env` is gitignored.
- **Wiring and `/boot/firmware/config.txt`:** every I2C bus, UART and header pin is in [HARDWARE.md](HARDWARE.md).

</details>

---

### Running the single-leg test

<details>
<summary>Details (click to expand)</summary>

```bash
cd Code/Pi5
python3 single_leg_test.py
```
 
Then open `http://<pi-ip>:5000` in a browser for the control panel and live camera feed. Nothing moves until you place the leg in the home pose by hand (roll 90°, pitch 0°, knee 180°) and press **HOME**, then **START**, which ramps it into the gait. **RELAX** cuts motor drive without losing the home position.

</details>

---

### Running full production
 
```bash
cd Code/Pi5
source /opt/ros/<distro>/setup.bash      # e.g. humble, jazzy, lyrical
python3 pi5_main.py
```

On the robot this runs inside a ROS 2 Docker container (privileged, host networking) with a Python venv for the pip packages. Stop it with Ctrl+C or `pkill -f pi5_main`; either way it shuts down cleanly: a walking robot is settled to the stand pose and held there, and the OLED shows "stopped". If the process dies without cleaning up (`kill -9`, a crash, a pulled cable), each Pico notices the missing heartbeat within 1 s and stops walking.

---

### Game controller (optional)

<details>
<summary>Details (click to expand)</summary>

A Gamesir T1d Bluetooth controller can drive the robot instead of the dashboard. It is a separate ROS 2 node, `Code/Pi5/gamepad_node.py`, that publishes the same command topics the dashboard does, so `pi5_main.py` has no controller-specific command code. The one addition is the link status: the node also publishes `/apex/gamepad/connected` (Bool, about once a second), which `pi5_main.py` shows as a **Game controller** entry next to IMU, GPS and the other subsystems (see below).

| Control | Action |
|---|---|
| Hold **left trigger** (L2) | Deadman. Heartbeats go out only while it is held |
| Left stick up | Walk (released: march in place) |
| Left stick angle | Steering, compass style: straight up 0, right +90, left -90, with a response curve (small angles steer gently, large angles steer hard; up-right gives about +25). The bottom half of the stick does nothing: steering holds +90 / -90 for a 15 degree margin below the horizontal, and is 0 below that |
| **Right trigger** (R2) | Go (deadman held) |
| **B** | Stand. Works without the deadman: stands up from rest, or stops and holds the stand pose if walking |
| Hold **R1**, press D-pad up / right / down / left | Home Front-Left / Front-Right / Rear-Right / Rear-Left |
| Hold **C1** and **C2** for 1.5 s | Stop: cuts holding torque, the legs sag |

Menu, A, X, Y, L1 and the right stick are unused. Engaging the deadman starts the robot marching in place, so Go never walks forward until the stick is pushed up.

**Safety.** The deadman is the existing client-link watchdog: while the robot walks in manual mode and no heartbeat has arrived for 3 s (`CLIENT_TIMEOUT_S`), it settles to the stand pose. Letting go of the deadman, or the controller disconnecting, stops the heartbeats and triggers that. The node also switches the robot to march in place at the same moment, so it stops advancing immediately instead of walking on for those 3 s. A dashboard or app left open sends heartbeats of its own and defeats this, so close them when testing the deadman. The robot refuses to home while standing or walking, as with the dashboard. Stop does not replace the hardware e-stops.

**Subsystem status.** The controller is health bit 7 (`gamepad`). It appears on the OLED status screen (`Pad: connected` or `Pad: not connected`), in the dashboard API (`health.subsystems.gamepad`), and as a "Game controller" row in the iOS and Windows Subsystems views. It is optional hardware, so an absent controller is never counted as degraded: it is left out of the amber "running degraded" banners, the OLED `DOWN:` list and `health.ok`. It reads as not connected when `gamepad_node.py` is not running, or when no status message has arrived for 3 s. The dashboard web page has no per-subsystem list, so it does not display the controller.

**Setup**
1. Put the controller's Bluetooth LE address in `Code/Pi5/.env` as `APEX_GAMEPAD_MAC` (template in `.env.example`). Find it with `bluetoothctl scan on` while the controller is advertising (LED blinking).
2. `pip install -r Code/Pi5/requirements.txt` installs `bleak`, the BLE library.
3. Try it without ROS first: `python3 gamepad_node.py --dry-run` prints each command instead of publishing it. Add `--debug` to print every held button and stick change, which shows which physical control is which.
4. Run it next to `pi5_main.py`: `python3 gamepad_node.py`.

**Notes on the controller**
- Do **not** pair it in `bluetoothctl`. In this mode it advertises only a vendor service (`0x8650`), no standard gamepad (HID) service, so Linux never creates a joystick device and a pairing attempt is cancelled. `gamesir_t1d.py` connects directly over BLE with `bleak` and reads the state packets instead.
- The controller sends a packet only when something changes, so a quiet controller is normal. Link health comes from the connection state, never from packet age. Any disconnect zeroes every input.
- State packets are 20 bytes on characteristic `0x8651`, header `a1 c5 80`: four 10-bit axes packed into bytes 2 to 6 (left X, left Y, right X, right Y, centre 512), byte 7 left trigger and byte 8 right trigger (analog, but they jump from 0 to full almost at once, so they are treated as buttons), bytes 9 and 10 buttons (A `0x01`, B `0x02`, X `0x08`, Y `0x10`, L1 `0x40`, R1 `0x80`, Menu `0x04` in byte 9; C1 `0x04` and C2 `0x08` in byte 10), and the D-pad as a hat value in the low nibble of byte 11 (1 up, 3 right, 5 down, 7 left). The 16-byte `0x8655` packets look random and are ignored.
- **Status:** on a Raspberry Pi 4 in `--dry-run` mode, with a real controller, the earlier mapping was confirmed there. The current mapping (left trigger deadman, right trigger Go, R1 homing chord, angle-based steering) has only been tested against a simulated controller so far, so re-check it on the real pad. Publishing to the robot's ROS topics, and running `bleak` inside the ROS Docker container (it needs the host's D-Bus socket mounted), are not yet tested on the Pi 5. The status bit was checked with a stubbed controller and by compiling and logic tests only; the iOS changes were not built in Xcode, and the Windows app was not launched. Test with the robot supported until they are.

</details>

---

### Hardware diagnostic tool

<details>
<summary>Details (click to expand)</summary>

`python3 Code/Pi5/apex_diag.py` is a menu-driven terminal check for the whole robot. A summary table (PASS, WARN, FAIL, SKIP) stays at the top; type a number to run one check and see its full detail underneath (for example 4 for the IMU, then 5 for the accelerometer). `a` runs every non-interactive check, `v N` re-shows a stored detail, `s` saves a text report to `Code/Pi5/diag_out/`, and `--all` prints the whole report without the menu. The checks cover the Pi (temperature, throttling), packages and config, I2C scan, IMU (orientation, accelerometer, gyro, magnetometer, tilt sign test), compass (and a rotation test), GPS, the INA226 5 V rail, the four leg Picos, both cameras, the speaker, the game controller and the running robot's dashboard.

It never moves a motor and only listens to the Picos. Most checks need exclusive use of a bus or port, so they are skipped while `pi5_main.py` is running (`--force` overrides this and can disturb a running robot). Status: logic tested against simulated GPS and Pico serial streams and with missing hardware; not yet run on the real robot, so treat the thresholds (for example the 5 V rail limits) as starting points.

</details>

---

### Pico Firmware
 
The leg controllers are Raspberry Pi Pico 2 boards (RP2350). Each one is flashed with a single UF2 that contains MicroPython and all of `Code/Pico/` with that leg's number set: hold BOOTSEL, plug it in, and copy that leg's UF2 (`apex_leg0_FL`, `apex_leg1_FR`, `apex_leg2_RR` or `apex_leg3_RL`, from the latest Release or `Code/Pico/firmware/uf2/`) onto the drive. The Python files then appear on the Pico and can be edited in Thonny. See `Code/Pico/README_UF2.md`. The main loop starts automatically on boot. **The legs do not move on their own** -- each Pico just holds its power-on position under light PID until it's homed. From the web dashboard: home each leg individually, then **Stand**, then **Go**. A **Stop** control cuts motor power without losing homing. Home is only accepted while the robot is stopped, and a Pico refuses all motion until it has been homed since it last powered up.

---

### ⚠ Before powering the motors
 
- **Re-flash all four Picos and update the Pi in the same session.** Both sides changed (link protocol 3, firmware `20261224`: every frame and Stop is acknowledged), so old firmware with new Pi code (or the reverse) will not work. See *2026-12-21 review fixes* in `ENGINEERING_NOTES.md`.
- **The watchdog resets a running board about 2 s after you stop it in Thonny**, so Thonny shows "connection lost". This is expected. To open a board, click Thonny's red Stop/restart button (it works even after "connection lost" has appeared); see "Getting into the REPL" in `Code/Pico/README_UF2.md`. For bench sessions set `ENABLE_WATCHDOG = False` in that board's `leg_config.py`, and back to `True` before the robot carries its weight.
- **Copy every file in `Code/Pico/`** to each board, including `mcp3208.py`, `current_sense.py` and `contact_detect.py`.
- **The touchdown abort ships disabled** (`TOUCHDOWN_AMPS` all `None` in `pico_main.py`); uncalibrated placeholders tripped on the first swing. To turn it on, log each joint's current on the stand with the foot swinging in the air and then pressed down, and set each threshold between the two. Do this after flashing the current-channel fix. See `ENGINEERING_NOTES.md` → *Ground contact — current sensing replaced the FSR*.
- **Flash the matching UF2 on each board.** The leg number is set in each `apex_leg0_FL` through `apex_leg3_RL`, so a wrong file puts two boards on the same leg. The Pi logs the leg map it detects; check it before any powered walking. Per-board settings such as joint reverse go in that board's `leg_config.py` (see `Code/Pico/README_UF2.md`).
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
| Pi-Pico serial protocol | Complete (frames stage on the Pico, re-sends rate-limited to 10 Hz, heartbeat with a 1 s timeout on each Pico, every frame and Stop acknowledged and resent if lost) |
| IMU stabilization | Complete (**verify the roll/pitch signs on a stand first**) |
| GPS navigation | Complete |
| Camera streaming | Complete |
| Recovery path | Complete |
| Homing / Stand / Go / Stop dashboard workflow | Complete |
| ML obstacle avoidance | Built, needs hardware tuning |
| Motor stall protection (software) | Complete (trips when full duty accumulates with the encoder not turning, including while walking; needs a bench check) |
| Per-motor current sensing (BTS7960 `IS`, MCP3208) | Built, not yet run on hardware |
| Foot-contact abort (current-based) | Built, shipped disabled (thresholds need bench calibration) |
| Motor Currents dashboard panel | Complete |
| Diagnostics panel (IMU, Pico link/firmware, angles and tracking error, Pi health, HDOP, waypoint distance, vision time, event log) | Complete (web dashboard, iOS app and Windows app) |
| Manual-driving safety: client link watchdog (stops and stands if the dashboard/app goes quiet for 3 s), hold in place, re-identify legs | Complete (simulated, needs a bench check) |
| Mechanical build | In progress |
| Custom PCB | Complete |
| CAD files | Complete |
| Structural FEA (ANSYS) | In progress (mounting bracket first) |
 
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

<details>
<summary>Details (click to expand)</summary>

The Fusion 360 files (`.f3z`, `.f3d`) are stored with [Git LFS](https://git-lfs.com). GitHub's **Code → Download ZIP** does not include LFS content, so it gives you tiny (~130 byte) placeholder files that Fusion cannot open. To get the real files, either:

- **Clone with Git LFS:** install Git LFS, then

  ```bash
  git lfs install
  git clone https://github.com/DavidShapsis/APEX.git
  ```

  If you already cloned without LFS, run `git lfs pull` inside the repo.
- **Download a single file:** open the file on GitHub and click the download button.

</details>

---
 
## Contact
 
Questions or inquiries: [apex.quadrupedalrobot@gmail.com](mailto:apex.quadrupedalrobot@gmail.com)

**Want your own APEX?** Whether it's for educational, personal, commercial, or any other use, email [apex.quadrupedalrobot@gmail.com](mailto:apex.quadrupedalrobot@gmail.com) to purchase one.

---

## License

MIT
 
---