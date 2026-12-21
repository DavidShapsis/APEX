# A.P.E.X. — Technical Overview

How APEX works under the hood. For what it is and how to run it, see the [README](README.md). Open issues and bench checklists are in [ENGINEERING_NOTES.md](ENGINEERING_NOTES.md); pin wiring is in [HARDWARE.md](HARDWARE.md).

## Contents

- [Software Architecture](#software-architecture)
- [Pi to Pico Protocol](#pi-to-pico-protocol)
- [Kinematics](#kinematics)
- [Gait](#gait)
- [Control Loop](#control-loop)
- [Obstacle Avoidance](#obstacle-avoidance)
- [Dashboard](#dashboard)
- [Motor Stall Protection](#motor-stall-protection)
- [Current Sensing and Foot Contact](#current-sensing-and-foot-contact)

---

## Software Architecture
 
```
Code/
├── Pi5/                       Raspberry Pi 5 (ROS 2)
│   ├── pi5_main.py            main control loop and robot state
│   ├── sensor_hub.py          threaded sensor polling
│   ├── imu.py                 BNO085 roll/pitch
│   ├── navigation.py          GPS, compass, waypoints
│   ├── power_monitor.py       INA226 5 V rail voltage + current
│   ├── pi_health.py           Pi CPU temperature + throttling, for the dashboard
│   ├── webcam.py              USB camera
│   ├── vision_obstacle.py     depth-model obstacle avoidance
│   ├── stream_server.py       Flask dashboard server
│   ├── dashboard_page.py      dashboard HTML/CSS/JS
│   ├── dashboard_preview.py   dashboard mock, no hardware
│   ├── boot_display.py        optional status OLED
│   ├── audio.py               speaker alerts (+ *.wav sounds)
│   ├── apex_diag.py           Menu-driven hardware diagnostic (see README)
│   ├── gamepad_node.py        Gamesir T1d game controller to the dashboard's ROS topics (see README)
│   ├── gamesir_t1d.py         BLE reader and packet decoder for the T1d
│   ├── .env.example           template for the gitignored .env (speaker and game controller MACs)
│   ├── single_leg_test.py     one-leg test, no ROS needed
│   ├── system_sim.py          software-in-the-loop sim: real Pico firmware x4 + real Pi controller on simulated hardware
│   ├── test_pi_quadruped.py   unit tests
│   ├── stream_tester.py       camera bench script
│   ├── requirements.txt       pip dependencies
│   ├── ros_development.txt    ROS workflow cheat sheet
│   ├── inverse_kinematics/
│   │   ├── ik_and_gait.py     IK/FK and gait generation
│   │   ├── quadruped_sim.py   PC gait simulator
│   │   └── gait_testing2.py, gait_testing3.py   old gait plots
│   ├── static/
│   │   ├── bootstrap.min.css  vendored Bootstrap
│   │   └── README.md          why it's vendored
│   └── vision_test/
│       └── obstacle_avoidance_test.ipynb   vision tuning notebook
│
└── Pico/                      RP2350 (Pico 2) leg controllers (MicroPython, x4)
    ├── pico_main.py           UART receiver + PID loop
    ├── motor_control.py       BTS7960 PID joint control
    ├── mcp3208.py             MCP3208 SPI ADC driver
    ├── current_sense.py       per-joint motor current from the BTS7960 IS pins
    ├── contact_detect.py      early-touchdown detection from motor current
    ├── BTS7960_Test.py        bench test: one H-bridge
    └── single_motor_test.py   bench test: one motor
```
 
## Pi to Pico Protocol
 
The Pi sends gait data over UART to each Pico using a binary protocol:
 
- **Start:** `0xAA 0xAA`, then a sequence number, the step count and the age of the walking cycle in ms (2 bytes, big-endian, `0xFFFF` = unknown), so a leg that gets a frame late still joins in step
- **Home, Stop and Heartbeat** are 4 bytes: the two shown plus their CRC-16. A damaged one is ignored
- **Home leg:** `0xAB 0xAB` -- zero this leg's encoders to the current physical pose, no payload
- **Stop leg:** `0xAC 0xAC` -- cut motor holding torque, keep encoder tracking, no payload. The Pi repeats it until the leg answers `RELAXED`
- **Heartbeat:** `0xAD 0xAD` -- "the Pi is alive", no payload, changes nothing. Sent to every leg every 200 ms whenever no frame is being sent, and only while `pi5_main`'s control loop is running. A Pico that hears nothing valid for 1 s stops stepping a cyclic gait and holds its pose until a new frame arrives
- **Payload:** one frame of 16-byte steps (`struct.pack('ffff', roll, pitch, knee, is_swing)`): a 26-step gait cycle (`GAIT_STEPS`), or a 41-entry Stand/Go ramp (`RAMP_STEPS + 1`). The Pico rejects frames longer than 48 steps
- **End (cycle):** `0xFF × 16` -- Pico loops the buffer indefinitely (the walking gait)
- **End (one-shot):** `0xFE × 16` -- Pico holds the final step (startup/recovery ramps)
- **Check:** a CRC-16 after the end marker. A damaged frame is dropped whole; the Pi resends any frame that is not acknowledged

A Pico that has not been homed since it powered up drops every motion frame and replies `NOTHOMED,<id>`: its angles are measured from wherever it booted, so a frame would drive the leg somewhere meaningless. A frame is always written to the wire whole and drained before the next one starts, even when a recovery is staged part-way through it.
 
Each Pico steps through the gait buffer at 90 ms per step (`STEP_TICK_MS`, set by the 188:1 knee's 180 deg/s free speed), so a 26-step cycle takes 2.34 s and the robot walks at about 5.3 cm/s. It's a **crawl gait, one leg airborne at a time** rather than a trot, lifting in the order FL → RR → FR → RL with three feet always planted. The phase offsets are uneven on purpose (`ik_and_gait.phase_offsets`, see [Gait](#gait)). Each Pico also announces `LEG,<id>,<homed 0/1>` over UART until it's identified (and again whenever the Pi link drops, so a restarted Pi can find it), and reports asynchronously:

- Every line ends in `*HH`, the XOR of the bytes before it; the Pi drops a line that fails it
- `HOMED,<id>` -- homing done
- `ACK,<id>,<seq>` -- frame accepted; `RELAXED,<id>` -- Stop carried out
- `RUNAWAY,<id>,<joint>` -- the joint moved 20° the wrong way at full power (motor and encoder disagree). The leg is switched off and must be homed again
- `JUMP,<id>,<joint>,<deg>` -- a new trajectory started more than 35° from where the leg is
- `ABORTED,<angles>` -- leg stopped, Pi runs recovery; preceded by `STALL,<id>,<joint>` (jammed joint) or `CONTACT,<id>,<joint>` (early touchdown) saying why
- `ADCFAULT,<id>` -- the current-sense ADC reads as dead; that leg has no touchdown check
- `CUR,<id>,<roll R>,<roll L>,<pitch R>,<pitch L>,<knee R>,<knee L>` -- motor currents in mA every 200 ms, `-1` for a dead channel
- `VBAT,<id>,<mV>` -- battery pack voltage, every 200 ms alongside `CUR`, only from Picos whose CH6 has the divider (one per board; a grounded CH6 reads below `VBAT_PRESENT_V` and sends nothing). 8-sample average, smoothed; `-1` if the ADC reads as dead
- `POS,<id>,<roll>,<pitch>,<knee>,<encoder errors>,<homed 0/1>,<fw version>,<roll err>,<pitch err>,<knee err>,<state>` -- measured joint angles in degrees every 200 ms, plus the firmware version (`FW_VERSION`, which must equal `EXPECTED_PICO_FW` in `pi5_main.py`) and each joint's tracking error (target minus measured), for the dashboard's Diagnostics panel. `<state>` adds up 1 = aborted, 2 = powered, 4 = walking; the Pi compares it with what it told the leg. Stand ramps from these, and a `homed` of 0 from a leg the Pi believed homed means that Pico reset: the Pi stops the walk and parks the other three at the stand pose. A `homed` of 1 from a leg the Pi does not know as homed means the Pi restarted; it keeps that zero
- `PILOST,<id>` -- the Pico heard nothing from the Pi for 1 s and dropped its walking gait
- `NOTHOMED,<id>` -- the Pico dropped a motion frame because it is not homed
- `FAULT,<id>` -- the Pico's main loop raised an exception; it has zeroed its PWMs and is restarting (with `ENABLE_WATCHDOG`)
 
---
 
## Kinematics
 
The IK engine uses a 3-link chain (hip abductor, thigh, shin) solving for roll, pitch, and knee angles given a target foot position in (X, Y, Z):
 
1. **Roll** — solved in the X-Z plane using `atan2` + `acos` geometry on the abductor link
2. **Pitch/Knee** — solved in the virtual leg plane using law of cosines
Forward kinematics is used for the recovery path, reconstructing foot position from joint angles to interpolate back to home stance.
 
Segment lengths (cm): `a = 9.65` (abductor), `b = 26.84` (thigh), `c = 24.37` (shin)
 
---
 
## Gait
 
The gait is a 26-step cycle (`GAIT_STEPS`) with a 5-sample swing (`SWING_STEPS`), one leg airborne at a time so three feet are always planted. Both numbers are set in one place, `inverse_kinematics/ik_and_gait.py`, which `pi5_main`, `quadruped_sim` and `system_sim` all read. The 5-sample swing keeps the 188:1 knee at ~60% of its free speed, which leaves torque in hand on loaded knees. 26 steps gives each diagonal crossing 3 ticks, enough by the friction check below even while turning. 24 steps is a little faster (5.8 cm/s) but only passes that check walking straight -- try it once the robot has walked on the real floor; 20 steps with a 4-sample swing (swing 0.20) walks 6.9 cm/s with the knee at ~71%.
 
- **Swing phase** (the first 5 samples of each leg's cycle): a true half-ellipse -- the foot sweeps forward and up together as matched cos/sin of the same angle, easing into liftoff and touchdown instead of slamming into them
- **Stance phase** (the remaining 21 samples): the foot travels backward at constant velocity (deliberately linear, not elliptical, so all three planted feet move at the same rate and don't scrub against the ground)
- **Body shift**: while a leg is up the body leans toward the diagonally-opposite hip, to keep the center of mass off the edge of the support triangle (2 cm, ramped to 4 cm as a turn tightens). FL→RR and FR→RL are diagonal pairs, so between them the lean has to cross the diagonal, and it can only do that with all four feet down; RR→FR and RL→FL are not, so the lean passes beside the body during the swings and needs no four-feet-down time. `phase_offsets` therefore gives all the four-feet-down time to the two crossings (3 ticks each at 26 steps), and `body_shift_profile` moves the lean in straight lines between those points instead of jumping. Checked between ticks in `system_sim.py gait`: the body center is never outside the feet actually on the ground (the old even 20-step spacing had it outside 60–78 ms per cycle), the margin stays above 2.4 cm straight through spin, and the largest one-tick lean change falls from 4–8 cm to 1.3–2.7 cm. The friction check asks whether the body can physically make each lean move in the time it is given with 0.5 g of foot grip (an assumption): at 26 steps it can, straight and turning
- **IMU levelling**: differential per-leg foot-height correction, not a common offset, driven by an integrating controller: every 0.2 s 15% of the measured roll/pitch is added to a running correction, so it keeps growing until the body reads level (feeding the raw tilt back proportionally left ~62% of a slope uncorrected). If the correction sits at its limit for 3 s with more than 4° of tilt still in the same direction -- what an inverted IMU axis looks like -- levelling switches itself off until restart
 
### Steering
 
A **body twist**, not stride differencing. `build_gait()` takes a forward stride and a yaw-per-cycle; each planted foot arcs about the body center (`body_twist_xy_path`), its neutral hip position rotated `± yaw/2` across the stroke, so the four feet phased together rotate the body -- the hip-roll joint carrying the lateral part of each arc. `yaw == 0` is the straight gait, unchanged term for term.
 
`pi5_main` maps the turn command (+ = right; a dashboard control or the GPS heading error) to a yaw rate plus a forward stride that tapers to zero by 90°, so a ±90° command spins in place while a smaller heading error arcs and still advances. On the dashboard the **LEFT / RIGHT** buttons send ±45° (a moderate arc at about half stride) and the slider spans the full −90°…+90°, its ends being a spin in place; the slider tracks the buttons so it always shows the active command. `quadruped_sim.py --report` checks the straight gait *and* a turn sweep: a full spin is ~12.3°/cycle (~5.3°/s, a 90° turn in ~17 s) with the stability margin, joint rate, and one-leg-airborne crawl all holding.
 
Before any of this runs, the robot must be homed, stood up, and started from the web dashboard -- see `ENGINEERING_NOTES.md` for that flow.
 
---
 
## Control Loop
 
`pi5_main.py` runs a ~100 Hz loop that fuses heading, chooses a steering command (manual, GPS, or the avoidance override), and rebuilds the gait only when the command or attitude actually changes. Everything that could block it is pushed onto its own thread:
 
| Thread | Job |
|---|---|
| Control loop | Steering decision, gait rebuild, Pico ack/recovery handling, status publish |
| Gait serial worker | The single writer to the four Pico UARTs -- gait frames, home/stop commands, recovery |
| `SensorHub` pollers | One each for IMU (50 Hz, I2C0), GPS (USB serial) + compass (I2C3) at 10 Hz, INA226 (I2C3, 1 Hz) |
| Vision worker | Depth inference + costmap, 1-3 fps; not started if the ONNX model isn't installed |
| Flask / ROS executor | Dashboard requests and ROS 2 callbacks |
 
The sensor split matters: those reads are synchronous I2C/UART transactions, and a NAKing or wedged bus blocks the kernel for its timeout. Inline, that used to stall steering and the IMU reflex with it. Now each poller owns its device and publishes a timestamped snapshot; the loop reads the snapshot with a staleness cutoff, so a dead sensor degrades to a safe default (flat attitude, hold last heading, skip the battery check) and a watchdog logs which poller is stuck. `python3 sensor_hub.py` runs a self-test with fake sensors, including a hung-bus case.

The compass reads *true* north — `MAGNETIC_DECLINATION_DEG` in `pi5_main.py` (currently `-13` for northern NJ; change it for your area) is added to every heading, and the reading is tilt-compensated with the live IMU attitude so it doesn't wobble with each stride. Bad samples (I2C error, magnetic overflow, dead chip) return `None`; a compass that stops reading for more than 3 s makes the robot hold position under GPS nav rather than drive on a frozen bearing, and lights the degraded banner. Hard/soft-iron calibration is available (`compass_cal.py`) but has not been run on the robot yet; without it, absolute accuracy near the motors is poor, but the nav loop re-derives the bearing from GPS every pass so it still converges.

The GPS is guarded the same way: `GPSReader` timestamps its last positional fix, and a receiver that goes quiet (fix older than 5 s) counts as *no fix* even though `has_fix` is still latched — autonomous nav then holds position instead of driving toward a frozen waypoint bearing. A camera that fails to open raises at boot (marked down, degrade banner) rather than reading as healthy while returning nothing.

The INA226 (2 mΩ shunt, on the **5 V rail**) reports voltage and current; the low-voltage alarm uses voltage only (`LOW_VOLT_THRESHOLD = 4.75` V, a sag on the regulated rail) and the dashboard shows the 5 V rail current in a pill. It is not battery telemetry.

The 3S motor pack is measured separately: a 30k (3 x 10k) / 10k divider, ratio 0.25, so a full pack reads ~3.15 V at the pin and the ADC tops out at ~13.2 V, into CH6 of one MCP3208 per board (the other's CH6 is grounded), reported by those two Picos as `VBAT` (see above). The Pi keeps each leg's latest reading, averages the valid ones from the last 1 s, and appends it as `pack_mV` (`-1` = no data) to the end of the status message; the web dashboard and iOS app show it in a **Pack** pill (amber when low, red at the cutoff), and the iOS app adds a Battery pack group on the Systems tab and a Drive-tab banner. Below `PACK_LOW_MV` (10.5 V, 3.5 V/cell) it plays `low_battery.wav` every 10 s, on its own timer separate from the 5 V rail alarm. Below `PACK_CUTOFF_MV` (9.9 V, 3.3 V/cell) the sound repeats every 3 s, and once the pack has stayed that low for 3 s a walking robot stops and holds the stand pose under power (`settle_to_stand()`, not STOP, so it does not collapse). Go is refused until the pack reads above the cutoff again.

Every hardware handle is brought up through `_bring_up()`, which reports FAIL (boot log, OLED `DOWN:` line, dashboard degraded banner) whenever the constructor raises — so the IMU, compass, INA226, camera and speaker classes all raise on a device that does not answer rather than returning a half-working object. The optional game controller is the exception: health bit 7 (`gamepad`) follows the `/apex/gamepad/connected` messages from `gamepad_node.py` (stale after 3 s) and is excluded from every degraded banner, the OLED `DOWN:` line and `health.ok`. Repeated main-loop warnings go through `_log_every()`, at most once per 2 s each.

Audio runs inside the ROS container but plays through the host: `audio.py` sends it to the host's PipeWire over local TCP (`PULSE_SERVER=tcp:127.0.0.1:4713`; the container shares the host network but mounts no sockets), and the host keeps the Bluetooth speaker paired. `QuadrupedAudio` checks that the speaker is the default output and fails otherwise. Its MAC comes from `APEX_SPEAKER_MAC` in the gitignored `Code/Pi5/.env`. Setup is in [HARDWARE.md](HARDWARE.md).
 
---
 
## Obstacle Avoidance
 
Camera-only, using a **pretrained** monocular depth model (Depth-Anything-V2-Small, ONNX) — nothing is trained here. Each frame becomes a relative depth map; a band in front of the feet is sliced into 9 angular bins, and each bin is scored by how much of it reads **nearer than the ground does at that image row**. The planner then takes whatever direction the robot wants to travel and returns the nearest one that is actually passable.
 
That row-relative comparison is the important detail. On flat ground the distance to the ground at image row `r` goes as `1/(r - horizon)`, so depth ramps smoothly from far at the top of the frame to near at the bottom — a single absolute threshold flags the ground itself as an obstacle. An upright object instead occupies rows that would otherwise show ground far away, so it stands out sharply against its own row. A uniform slope shifts a whole row together and is correctly ignored.
 
It runs on its own worker thread at 1–3 fps on the Pi 5 CPU, which is ample — the crawl gait only moves at ~5.3 cm/s. No AI accelerator needed.
 
The planner is a committed state machine, not a per-frame reaction:
 
| State | Behavior |
|---|---|
| `CLEAR` | Corridor open. Navigation steers, full stride |
| `AVOIDING` | Obstacle ahead. Committed to one side, steering to the passable heading nearest the goal, 0.6x stride |
| `CLEARING` | Corridor reopened. Keeps turning while the obstacle is still in frame, then drives straight until the body is past |
| `BLOCKED` | No gap anywhere. Stride drops to zero — the robot **marches in place**, still standing (unlike STOP, which cuts torque) |
| `ESCAPE` | Still blocked. Slow committed arc toward the least-obstructed side |
 
**Why commitment matters:** the naive version oscillates. Steer away from an obstacle, it leaves the field of view, GPS points straight back at it, repeat forever. Latching a side until the detour completes is what prevents that.
 
**Getting back on track is automatic** — `Navigator.calculate_nav` recomputes the bearing from the live GPS fix every pass, so there is no route line to rejoin. Within a detour the planner always picks the passable heading *closest to the goal bearing*, so it drifts back toward the waypoint as soon as the geometry allows.
 
Verified in simulation against the real `Navigator`: obstacles struck by 0.95 m with avoidance off were cleared by 0.25–0.50 m with it on, with zero steering oscillations, at a 3–19% cost in route time.
 
```bash
cd Code/Pi5
python3 vision_obstacle.py --download    # fetch the ~100MB depth model, once
python3 vision_obstacle.py               # planner self-test, no camera needed
python3 vision_obstacle.py --live 0      # live decisions from the camera
```
 
Then toggle **AVOIDANCE** on the dashboard. While it is on, the video feed is overlaid with the detection bins (red = blocked), so the thresholds can be tuned by eye. `Code/Pi5/vision_test/obstacle_avoidance_test.ipynb` is a standalone notebook for the same tuning against still images.
 
**Not yet verified on hardware** — see `ENGINEERING_NOTES.md` for what needs measuring first.
 
---
 
## Dashboard
 
Open `http://<pi-ip>:5000`. Top to bottom: live camera feed, **Steering** (direction readout, LEFT / FWD / RIGHT, the −90…+90 slider), **Startup** (Home ×4 → STAND → GO → STOP), **Navigation** (collapsible GPS routing + obstacle avoidance), then **Debug** per-leg deactivation, a collapsed **Diagnostics** panel (live IMU roll/pitch for the sign check; per leg, time since its Pico was last heard, its firmware version -- red if it is not the version `pi5_main` expects, *old* if too old to report one -- encoder errors, measured joint angles and tracking error; Pi CPU temperature and throttling flags (`pi_health.py`, polled every 5 s on its own thread), vision inference time, GPS HDOP, distance to the next waypoint, and the last 20 STALL / CONTACT / ABORTED events with time, leg and joint), and a collapsed **Motor Currents** panel at the bottom: all 12 motors as right-side / left-side driver current (`R A/L A`), `--` for a leg not reporting. Each card's wordy explanation is tucked behind a small **i** button. STAND and GO stay disabled, with a warning banner, until all four legs are homed, and the Home buttons are disabled while the robot is standing or walking (the controller refuses Home then as well). STAND ramps each leg from the position its Pico last reported, so pressing it again while standing, or after STOP has let the legs sag, is a small move rather than a slam. GO returns at once: it ramps into the gait built from the live steering/stride command and the walk starts when the ramp finishes, unless STOP, STAND or a recovery cancels it first. GO is refused until every leg has acknowledged STAND and is measured at the stand pose. **Hold in place** (Steering card) makes the robot march in place -- the same direction-0 / stride-0 command avoidance uses when BLOCKED -- in manual mode, ignoring steering until it is released. **Client link watchdog:** every `/status` or `/api/state` poll from the dashboard or the iOS app is a heartbeat (`/apex/client/heartbeat`, at most twice a second); if the robot is walking or starting to walk in **manual** mode and none has arrived for 3 s (`CLIENT_TIMEOUT_S`), it settles to the stand pose and holds. A locked phone, a closed tab or a Wi-Fi drop therefore stops a manual walk; autonomous runs are exempt, since they may have no client at all. A browser tab left in the background polls much less often, so it will stop a manual walk too. **Re-identify legs** (Debug card) rebuilds the leg-to-UART map without power-cycling the Picos: the Pi pauses its heartbeat for 2.5 s (`REID_WINDOW_S`), every Pico times out after 1 s and announces `LEG,<id>` again, and the fresh map replaces the old one in a single step. The old map stays in force meanwhile, so STOP still reaches the right boards; a leg that does not re-announce keeps its old port unless another leg now claims that port. It is refused while walking, starting or recovering, and Home, STAND and GO are refused until it finishes. A standing robot keeps holding its pose throughout. Status pills up top show homed count / standing / walking.
 
The **Navigation** card holds two collapsible sections, both closed on load. *GPS Waypoints & Routing* opens with a live readout — current position, true-north heading with its compass point, and satellite count, showing *no fix* / *no compass* when either is missing — then the NAV MODE master toggle, a waypoint editor (one latitude box and one longitude box per point — paste a Google Maps "lat, lng" coordinate string into either box and it splits across both — ▲/▼ to reorder, × to remove, **+ Add point**, **Send route** — nothing reaches the robot until pressed), and a **Start / Pause / Stop** transport row greyed out by state: Start runs the route from the first point, Pause holds position without advancing, Stop brings the robot to a stand, returns to manual and rewinds (press GO to walk again; switching NAV MODE off does the same). NAV MODE and Start are refused until at least one waypoint has been sent — the toggle greys out and reads *add a waypoint first* — and the controller rejects the switch to autonomous the same way, so a lost or spoofed message can't put the robot in nav mode with nowhere to go. On reaching the last point the robot holds position. *Obstacle Avoidance* has the avoidance toggle and its live state readout.
 
The markup lives in one place — `dashboard_page.py`, a plain string with no imports — so `stream_server.py` (the real node) and `dashboard_preview.py` (a hardware-free mock for working on the UI) render the identical page. Styling is an APEX red/black theme over Bootstrap 5, and Bootstrap is **vendored** at `Code/Pi5/static/bootstrap.min.css` rather than pulled from a CDN, so the page is fully functional when the Pi is its own access point with no route to the internet.
 
---

## Motor Stall Protection

A jammed joint is caught in software: `JointController` zeroes that joint's PWM and raises the existing `ABORTED` path, so the Pi runs its recovery. Before this the joint simply held 100% duty until something burned out.

The only thing that counts as progress is the encoder turning 5° (more than belt stretch and gearbox backlash allow against a jam). Time at full duty with the shaft still is *accumulated*, and counts back down at an eighth of that rate while the output is not saturated; the stall latches at 1.5 s net, or after 0.5 s at full power with no encoder count at all. That matters while walking: the gait target sweeps back past a jammed joint every stride, so depending on where it jams, a knee may be at full duty for only a quarter of each stride. An earlier detector that reset on any fall in the error never fired while walking (1 of 8 jam points in `system_sim.py stall`). This one alone catches 7 of 8 on the 26-step gait: a knee jammed near the middle of its stride is at full duty only ~15% of the time. A second test therefore compares movement: if the target has covered 12° while the shaft stayed within 5°, for 0.6 s, the joint is stalled. Together they catch every position tried, within 5 s, with no false trip in simulated walking, arcing and spinning. **Bench-check it** by holding a knee during a walk on the stand (`STALL`, then `ABORTED`). If it ever trips during normal walking, go back to a quarter (`dt >> 2` in `_update_stall`) or raise `STALL_FOLLOW_DEG`.

**PID deadband.** Inside 1° of the target the output is 0. With `kp = 0.8` the output used to jump straight to 80% at the edge of that band, and a loaded joint limit-cycled on it: a standing knee sagged to the edge, got the kick, fell back inside, and repeated ~36 times a second (`system_sim.py hold`). The output now ramps from 0 at 1° to the full PID value at 1.5° (`DEADBAND_RAMP_DEG`), so a loaded joint settles at a steady duty instead -- ~1.1° of sag on a standing knee in simulation. Walking tracking was unchanged and time at full duty fell from 11% to 9% (measured on the 24-step gait; 8% at 26).

Encoder edges are counted in a hard interrupt (`hard=True`), so a garbage-collection pause can no longer drop counts. Invalid transitions are counted, reported to the Pi in the `POS` line, and logged; the count should stay at 0.

---

## Current Sensing and Foot Contact

Each BTS7960 has two current-sense outputs (`R_IS`, `L_IS`), each a current source at about 1/8500 of the motor current, from whichever side of the driver is conducting. Every leg's Pico reads its six through an **MCP3208** 12-bit ADC on SPI0 (DOUT GP16, CS GP17, CLK GP18, DIN GP19). Each line is loaded by a 680 Ω to ground, which sets the scale and keeps every case, including the chip's 7 mA fault current, inside the ADC's range, then divided by 5.1 kΩ / 10 kΩ. A 9.5 A motor reads about 0.48 V. Wiring is in [HARDWARE.md](HARDWARE.md).

The code is split by job:

- `mcp3208.py` -- `MCP3208`, the SPI driver.
- `current_sense.py` -- `CurrentSense`, one joint: zeroed at boot with the motors off, smoothed (the 1 kHz PWM chops the signal), reported per side and summed, and flagged invalid if it reads full scale (a dead ADC).
- `contact_detect.py` -- `TouchdownDetector`. It assumes a normal gait, upright, so a sustained current spike while a leg should be in the air means its foot touched down early. It ignores the first 40 ms after liftoff and needs the spike to last 10 ms. These are absolute times, unchanged by the 90 ms tick; the slower 188:1 knee may need a longer blank, and the thresholds are still uncalibrated. It does not tell a touchdown from walking into something.

On a detected touchdown the Pico sends `CONTACT` then `ABORTED`, the same recovery path the foot sensor (FSR) used to drive. The FSR itself is gone; its pin is now the ADC's data line. **The abort ships disabled** (`TOUCHDOWN_AMPS` all `None` in `pico_main.py`): the old uncalibrated 3.0 A placeholders tripped on the first swing in simulation, because the PID is at full duty for any error over ~1.25° and a normal swing draws close to stall current. Calibrate it on the stand -- log each joint's current with the foot swinging in the air, then pressed down mid-swing, and set the threshold between the two. See `ENGINEERING_NOTES.md`.
