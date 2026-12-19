# APEX simulator

A visual simulator for APEX that runs on the Windows laptop. It drives the real
gait from `Code/Pi5/inverse_kinematics/ik_and_gait.py`, runs a Pico-style PID per
joint, and feeds fake ToF, current, voltage, GPS, compass and IMU data. It also
speaks the same HTTP API as `stream_server.py`, so the Windows app can connect to it.

## Run

1. Double-click `run_sim.bat` (Python 3 required, no extra packages).
2. Open http://127.0.0.1:5000/sim in a browser.
3. Press **Home all**, then **Stand**, then **Go**.

Optional: point the Windows app at `127.0.0.1` port 5000 to see the same data there.
Pillow is optional; without it the camera and ToF video feeds are skipped.

Requirement: `Code/Sim` must sit beside `Code/Pi5` so the simulator can import the
production gait. Otherwise set the `APEX_IK_DIR` environment variable to the folder
that holds `ik_and_gait.py`.

Options: `--port N`, `--speed X` (time multiplier), `--selftest` (72 automatic checks).

## What the page shows

- **Robot, 3D:** the real gait, planted feet, support polygon, centre of mass, trail, footprints, boxes. Drag to orbit.
- **Joints table:** target, encoder angle, physical angle, duty, motor current, and per-joint reverse flags.
- **PID scope**, **motor current** (12 joints plus pack), **pack voltage / IMU / compass error / ToF range**.
- **ToF depth camera** (ray-cast from the boxes and floor), top-down map, status chips, health bits.
- **Faults:** GPS loss, IMU/compass/power/camera/ToF failure, low battery, knee stall, link loss, hot Pi, and more.

## Rough terrain

Pick a terrain in the header (Rubble, Curb 7 cm, Stairs 3 x 5 cm, Slope 8 degrees) and press
**Place ahead**. It is laid 1 m in front of the robot along its heading. **Clear terrain** removes it.

- The ground is a height field. The body rests on its planted feet, so it rises, pitches and
  rolls over the terrain, and the IMU shows the tilt. A swinging foot that meets a ledge higher
  than it has been lifted is a **stub**: the foot stops, pitch and knee push at stall current,
  and a leg that keeps stubbing trips STALL and ABORTED like a real jam.
- The ToF depth image is ray-cast over the terrain. The **ToF ground profile** panel shows what
  the camera reads (median per 10 cm, plus noise) against the true ground, and the ledge it found.
- **Terrain assist (ToF)** is the existing terrain check. With it on, the simulated ToF pipeline
  measures ledge height and distance, slope and roughness, and the gait responds: a higher swing
  before a ledge (ledge height plus 5 cm, up to 13 cm), a shorter stride on rough ground or
  slopes, and body leveling from the IMU through `attitude_height_offsets` in `ik_and_gait.py`.
  It also reports a foothold class per leg (safe, rough, slope, step_up, drop and so on) in the
  same `/api/state` fields the app already shows. With it off, the gait is blind, so you can
  compare the two.

Limits: the ToF analysis and the gait response are this simulator's own policy, written to use
the real gait knobs. They are not copied from the Pi code, so treat the thresholds (4 cm ledge,
1.2 cm roughness, 5 degree slope) as placeholders to tune against the real camera. The camera is
modeled 20 cm above the ground under the body and follows only the body pitch. Rear feet use
footholds remembered from where the front feet looked. On the presets, assist cut stubs on
rubble, stairs and the curb in testing but walked about 10 to 25 percent slower.

## Reverse flags

Each joint has two checkboxes:

- **reverse** is the firmware flag (`reverse` in `pico_main.py`, all False today).
- **hw** is what the real hardware needs. The default assumption is all False.

When the two differ, the joint moves opposite to the command while the PID still looks
healthy (as on the real robot, because the flag flips the encoder and the drive together).
The joint is marked R, the physical angle goes negative, the body leaves the support
polygon and the page shows UNSTABLE. Match the two boxes to see the fix.

## Limits

The motor, current, battery and sensor models are indicative, not calibrated to
measurements. Use the simulator to check logic, gait, flags and fault handling, not to
predict exact amps or speeds.
