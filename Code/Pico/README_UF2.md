# Flashing a leg Pico (one UF2, all the code)

`apex_pico_firmware.uf2` contains MicroPython for the Pico 2 (RP2350) and all the leg firmware. Use it for all four legs.

## Flash
1. Download `apex_pico_firmware.uf2` from the latest Release.
2. Hold BOOTSEL on the Pico 2, plug in USB, release. A drive named RP2350 appears.
3. Copy the UF2 onto that drive. The board reboots by itself.

## Set the leg (once per board)
The firmware refuses to run until the board knows which leg it is, so a missing setting can never put two boards on the same leg.
1. Open Thonny, select "MicroPython (Raspberry Pi Pico)". The board prints `NO VALID leg_config.py`; press Stop.
2. Create a file with one line and save it to the Pico as `leg_config.py`:
   ```
   LEG_ID = 0
   ```
   0 = Front Left, 1 = Front Right, 2 = Rear Right, 3 = Rear Left. See `leg_config.example.py` for the optional `VBAT_CAL` and `ENABLE_WATCHDOG`.
3. Unplug and replug. The leg starts on its own.

Updating the firmware later: repeat Flash only. `leg_config.py` should survive a UF2 reflash.

## Changing the code
The Python files are frozen into the UF2, so editing them on the Pico does nothing. Edit `Code/Pico/*.py` in the repo, push a tag such as `pico-v1.1`, and the GitHub Action publishes a new UF2. Bump `FW_VERSION` in `pico_main.py` and `EXPECTED_PICO_FW` in `pi5_main.py` together.
