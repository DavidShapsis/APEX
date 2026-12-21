# Flashing a leg Pico

Each leg has its own UF2. One file contains MicroPython for the Pico 2 (RP2350), all of the Python files in this folder, and that leg's number. Flash it once and the Python files are on the board, visible and editable in Thonny.

| Leg | File |
|---|---|
| 0 Front Left | `apex_leg0_FL.uf2` |
| 1 Front Right | `apex_leg1_FR.uf2` |
| 2 Rear Right | `apex_leg2_RR.uf2` |
| 3 Rear Left | `apex_leg3_RL.uf2` |

## Flash
1. Download the UF2 for that leg from the latest Release, or from `Code/Pico/firmware/uf2/`.
2. Hold BOOTSEL on the Pico 2, plug in USB, release. A drive named RP2350 appears.
3. Copy the UF2 onto that drive. The board reboots by itself and the leg controller starts.

Flash the right file on the right board. The Pi logs the leg map it detects; check it before any powered walking.

Flashing replaces everything on the board's filesystem, including any edits you made there. That is what keeps old files from lingering. Copy edits worth keeping back into the repo first.

## Getting into the REPL (Thonny): read this first
The controller starts by itself at power-up, and its watchdog cannot be turned off once it is running. If Thonny connects to a board that is already running, you see the files for about 2 seconds, then the board resets and Thonny says **"connection lost"**. This is expected, not a fault.

To get a stable `>>>` prompt:
1. Plug in the board and open Thonny with the Pico's port selected.
2. **Click Thonny's red Stop/restart button.** This works even after "connection lost" has already appeared, so there is no need to be fast. Each boot waits 6 seconds before it starts anything (it prints `controller starts in 6 s`), and Stop catches the board inside that window. You get a `>>>` prompt that stays up.
3. If it does not catch it, the board resets again after about 2 seconds. Click Stop again.
4. At the `>>>` prompt, edit files in the Pico file panel, then reset the board.

For long bench sessions put `ENABLE_WATCHDOG = False` in `leg_config.py` (you need the steps above once to add it). Set it back, or delete the line, before the robot carries its weight.

## Changing a setting on one board
`leg_config.py` on the Pico already holds this board's `LEG_ID`. Add a line for anything you want to override, save, and reset:

```python
LEG_ID = 2
KNEE_REVERSE = True
```

`leg_config.example.py` lists every setting: joint reverse, gear and belt ratios, `VBAT_CAL`, touchdown thresholds, the watchdog and the startup window. Remove a line to return to the default.

## What is on the board
`main.py` (starts the controller), `leg_config.py`, `pico_main.py` and the other firmware modules, and the bench tests. Run a test from the Thonny shell with `import motor_encoder_test`.

## Changing the firmware
Edit `Code/Pico/*.py` in the repo, push a tag such as `pico-v1.1`, and the GitHub Action publishes new UF2s. To build locally on Linux or WSL: `pip install littlefs-python`, then `bash Code/Pico/firmware/build.sh` (all four legs) or `bash Code/Pico/firmware/build.sh 2` (one leg). On any OS you can skip compiling MicroPython: run `python Code/Pico/firmware/make_uf2.py STOCK.uf2 Code/Pico 2 OUT.uf2` with the official Pico 2 `v1.29.0` UF2 as `STOCK.uf2`. Bump `FW_VERSION` in `pico_main.py` and `EXPECTED_PICO_FW` in `pi5_main.py` together.
