# Per-board settings. Each apex_legN UF2 puts a leg_config.py on the Pico that already
# contains LEG_ID. Add any line below to that file (Thonny file panel), save, and reset.
# Anything left out keeps the firmware default. Reflashing a UF2 resets this file.

LEG_ID = 0                   # 0 FL, 1 FR, 2 RR, 3 RL. Already set by the UF2; do not change.

# Joint direction: set True for a joint that moves the wrong way but holds its position
# properly. It flips motor and encoder together. A joint that runs away from its target
# (RUNAWAY) has a motor and encoder that disagree: swap that encoder's A and B wires, or the
# two motor wires, instead.
# ROLL_REVERSE = False
# PITCH_REVERSE = False
# KNEE_REVERSE = False

# Ratios (see comments in pico_main.py)
# ROLL_GEAR_RATIO = 99.5
# PITCH_GEAR_RATIO = 99.5
# KNEE_GEAR_RATIO = 188.6
# ROLL_BELT_RATIO = 1.0
# PITCH_BELT_RATIO = 1.0
# KNEE_BELT_RATIO = 1.0

# Battery voltage calibration: meter volts / reported volts, per board.
# VBAT_CAL = 1.0

# Touchdown (currents in amps; None = off for that joint)
# TOUCHDOWN_AMPS = {"roll": None, "pitch": None, "knee": None}
# AUTO_TOUCHDOWN = True
# TOUCHDOWN_ABORT = False
# CURRENT_LOG = False

# Safety. Bench sessions only: with the watchdog on, stopping the script in Thonny
# resets the board about 2 s later. Set back to True before the robot carries weight.
# ENABLE_WATCHDOG = False

# Seconds after power-up during which Stop (Ctrl-C) in Thonny reaches the REPL before the
# controller starts. 0 skips the wait.
# BOOT_WINDOW_S = 6
# PI_TIMEOUT_MS = 1000
# A move that starts further than this (degrees) from where the leg is gets refused.
# MAX_START_JUMP_DEG = 35.0
# Largest motor duty (0 to 1) before the leg has been homed.
# UNHOMED_POWER = 0.25
