import sys
import time
import struct
import machine
from machine import UART, Pin
from motor_control import JointController
from mcp3208 import MCP3208
from current_sense import CurrentSense, INVALID_RAW, SMOOTHING
from contact_detect import TouchdownDetector
from touchdown_learn import TouchdownLearner

# ==============================================================================
# LEG IDENTITY -- SET THIS BEFORE FLASHING. EVERY BOARD NEEDS A DIFFERENT VALUE.
# ==============================================================================
#   0 = Front Left     1 = Front Right     2 = Rear Right     3 = Rear Left
#
# The Pi reads this over UART at startup to learn which port drives which corner,
# so the UART wiring order stops mattering. But two boards sharing a value, or one
# set to the wrong corner, produces a wrong gait phase and the robot falls over.
# The Pi logs the map it detects -- check it before any powered walking.
# Where the values come from. Each apex_legN UF2 puts a leg_config.py on the Pico
# containing that board's LEG_ID. Edit that file to override ANY setting named
# below (joint reverse, gear ratios, ...). See leg_config.example.py.
try:
    import leg_config as _usr
except ImportError:
    _usr = None


def _cfg(name, default=None):
    """leg_config.py on the Pico if it sets the name, else the default."""
    if _usr is not None and hasattr(_usr, name):
        return getattr(_usr, name)
    return default


try:
    LEG_ID = int(_cfg("LEG_ID"))
    if LEG_ID not in (0, 1, 2, 3):
        raise ValueError("LEG_ID must be 0, 1, 2 or 3")
except Exception as _e:
    import time as _t
    while True:
        print("NO VALID LEG_ID in leg_config.py:", _e)
        print("Reflash an apex_legN UF2, or put this in leg_config.py: LEG_ID = 0  (0 FL, 1 FR, 2 RR, 3 RL)")
        _t.sleep(2)

# Startup window. The hardware watchdog (below) cannot be stopped once it starts, so
# a board that boots straight into the controller cannot be reached from Thonny: it
# resets itself ~2 s after you press Stop. For BOOT_WINDOW_S seconds nothing has
# started yet, so Stop (Ctrl-C) here drops to a stable REPL, where leg_config.py can
# be edited. Set BOOT_WINDOW_S = 0 in leg_config.py to skip it.
BOOT_WINDOW_S = _cfg("BOOT_WINDOW_S", 6)
if BOOT_WINDOW_S:
    print("APEX leg %d: controller starts in %d s. Press Stop (Ctrl-C) now to stay in the REPL."
          % (LEG_ID, BOOT_WINDOW_S))
    for _i in range(int(BOOT_WINDOW_S * 10)):
        time.sleep_ms(100)
# ==============================================================================

# ==============================================================================
# SAFETY SWITCHES
# ==============================================================================
# Hardware watchdog. If the main loop stops running for WATCHDOG_MS (a hang, or
# an exception that escaped), the chip resets. A reset returns every GPIO to an
# input, so the PWM lines stop driving and the driver module's own pull-downs
# take the motors off. Without this, a crashed loop leaves each PWM at whatever
# duty it last had -- a motor running open-loop with nothing watching it.
#
# Once started the watchdog CANNOT be stopped, so with it enabled, stopping the
# script from Thonny resets the board about two seconds later. Set this to False
# for bench sessions where you want to stay in the REPL; set it back to True
# before the robot carries its own weight.
ENABLE_WATCHDOG = _cfg("ENABLE_WATCHDOG", True)   # leg_config.py may set False for bench work
WATCHDOG_MS = 2000          # inside the watchdog's range on RP2350 (and RP2040)

# Pi-link timeout. The Pi sends a 2-byte heartbeat (HEARTBEAT_MARKER) every
# 200 ms whenever it is not sending a frame. If nothing valid arrives for this
# long while a CYCLIC gait is playing, the leg stops stepping and holds the pose
# it is in. Without this the buffer loops forever: a crashed Pi, a pulled UART
# connector or a dead 5 V rail on the Pi side leaves the robot walking with
# nobody steering it.
#
# Requires the matching pi5_main.py (or single_leg_test.py), which send the
# heartbeat. Against older Pi code, set this to 0 to disable the check.
PI_TIMEOUT_MS = _cfg("PI_TIMEOUT_MS", 1000)

# Firmware version, sent in every POS line and shown on the dashboard.
# pi5_main.EXPECTED_PICO_FW must match: a board that was missed in a reflash
# then shows up as the wrong version instead of misbehaving quietly. Bump both
# together whenever this firmware changes.
# 20261220: link protocol 2 (frame header, CRC-16 and sequence number, see
# Pi5/link_frame.py). It is NOT compatible with Pi code that sends protocol 1.
# 20261221: Home, Stop and the heartbeat are 4 bytes (marker + CRC-16 of it).
# 20261222: link protocol 3. The frame header carries the age of the walking
# cycle, every accepted frame is answered with ACK and every Stop with RELAXED
# (the Pi repeats both until it hears the answer), a trajectory that starts far
# from where the leg is gets refused (JUMP), and a joint running away from its
# target cuts the leg (RUNAWAY).
# 20261223: every line to the Pi ends in a checksum (*HH), POS lines also carry
# what the leg is doing, and an un-homed leg holds with reduced power.
# 20261224: a joint jammed near the middle of its stride is now noticed too.
FW_VERSION = 20261224
# ==============================================================================

# Belt reduction between each gearbox shaft and its joint: joint pulley teeth /
# motor pulley teeth. 1.0 means equal pulleys. If a joint's pulleys differ, put
# the real ratio here -- otherwise every angle on that joint is scaled wrong.
ROLL_BELT_RATIO = _cfg("ROLL_BELT_RATIO", 1.0)
PITCH_BELT_RATIO = _cfg("PITCH_BELT_RATIO", 1.0)
KNEE_BELT_RATIO = _cfg("KNEE_BELT_RATIO", 1.0)

# Gearbox ratio of each joint's goBILDA 5203 motor = encoder pulses per output
# shaft revolution / 28 (the spec sheets give 2786.2 for the 60 RPM motor and
# 5281.1 for the 30 RPM motor).
#   roll, pitch: 5203-2402-0100, 99.5:1,  60 RPM, 133.2 kg.cm stall
#   knee:        5203-2402-0188, 188.6:1, 30 RPM, 250 kg.cm stall
# The knee carries the body weight through the longest lever arm: on the 99.5:1
# it peaked at 122% of stall in the crawl gait, on the 188:1 at 65%.
# If a joint is fitted with a different motor, change its ratio here -- a wrong
# ratio scales every angle on that joint (a 99.5:1 motor driven as 188.6:1
# moves 1.9x too far).
ROLL_GEAR_RATIO = _cfg("ROLL_GEAR_RATIO", 99.5)
PITCH_GEAR_RATIO = _cfg("PITCH_GEAR_RATIO", 99.5)
KNEE_GEAR_RATIO = _cfg("KNEE_GEAR_RATIO", 188.6)

print("Imports successful")

# Set True (in leg_config.py) for a joint that moves the wrong way but holds its
# position properly. It flips the motor AND the encoder together, so it cannot
# fix a motor and encoder that disagree with EACH OTHER (the joint runs away from
# its target, reported as RUNAWAY): for that, swap that encoder's A and B wires,
# or the two motor wires.
ROLL_REVERSE = _cfg("ROLL_REVERSE", False)
PITCH_REVERSE = _cfg("PITCH_REVERSE", False)
KNEE_REVERSE = _cfg("KNEE_REVERSE", False)

# --- Setup Joints ---
roll_j  = JointController(rpwm_pin=3, lpwm_pin=2, en_pin=6, enc_a_pin=4, enc_b_pin=5,
                          gear_ratio=ROLL_GEAR_RATIO, ppr=28, reverse=ROLL_REVERSE, initial_angle=0,
                          external_reduction=ROLL_BELT_RATIO)
pitch_j = JointController(rpwm_pin=11, lpwm_pin=10, en_pin=7, enc_a_pin=8, enc_b_pin=9,
                          gear_ratio=PITCH_GEAR_RATIO, ppr=28, reverse=PITCH_REVERSE, initial_angle=0,
                          external_reduction=PITCH_BELT_RATIO)
knee_j  = JointController(rpwm_pin=15, lpwm_pin=14, en_pin=22, enc_a_pin=12, enc_b_pin=13,
                          gear_ratio=KNEE_GEAR_RATIO, ppr=28, reverse=KNEE_REVERSE, initial_angle=0,
                          external_reduction=KNEE_BELT_RATIO)
JOINTS = (roll_j, pitch_j, knee_j)
# Until it is homed a leg only holds the place it powered up in, while somebody is
# moving it into the home pose by hand. Full power there is dangerous to fingers.
UNHOMED_POWER = _cfg("UNHOMED_POWER", 0.25)
for j in JOINTS:
    j.max_power = UNHOMED_POWER
print("Joint Controllers setup successful")
if not (roll_j.hard_irq and pitch_j.hard_irq and knee_j.hard_irq):
    print("WARNING: this MicroPython build has no hard pin IRQs; encoder counts "
          "can be lost under load. Update the firmware.")


def all_motors_off():
    """Zero every PWM. Used on the way out of the main loop, whatever the reason."""
    for j in JOINTS:
        try:
            j.all_off()
        except Exception:
            pass


# --- Motor current sensing (BTS7960 IS pins, via this leg's MCP3208) ---
# The early-touchdown signal (step 2b in the main loop), and reported to the Pi
# for the dashboard.
adc = MCP3208()            # SPI0: DOUT GP16, CS GP17, CLK GP18, DIN GP19
# Each IS pin -> 5.1k -> ADC node -> 10k -> GND, bringing the 5 V-side signal
# down to the ADC's 3.3 V (x0.662).
DIV_TOP_OHMS = 5100
DIV_BOTTOM_OHMS = 10000
DIVIDER_RATIO = DIV_BOTTOM_OHMS / (DIV_TOP_OHMS + DIV_BOTTOM_OHMS)
# IS is a current source, so its voltage is set by everything from IS to GND,
# all in parallel. The 680R is what keeps it in range: without it the divider
# alone lets IS climb toward the battery voltage. With it, a 9.5 A motor reads
# ~0.48 V at the ADC and even the 7 mA worst-case fault current only ~3.0 V.
IS_GND_OHMS = 680
# The driver module's own IS-to-GND resistor, or None. IBT-2 boards usually
# carry a 10k ("103") here -- UNCONFIRMED on ours; it shifts the scale ~6%.
DRIVER_IS_OHMS = None
_loads = [IS_GND_OHMS, DIV_TOP_OHMS + DIV_BOTTOM_OHMS]
if DRIVER_IS_OHMS is not None:
    _loads.append(DRIVER_IS_OHMS)
SENSE_OHMS = 1 / sum(1 / r for r in _loads)
# (R_IS, L_IS) channel pair per joint's BTS7960. CH6 is the pack-voltage
# divider on one ADC per board and tied to GND on the other (see the pack
# voltage block below). CH7 is not connected.
#
# Taken from the PCB_V1 netlist, for BOTH Picos on a board:
#     roll  driver (GP2/GP3,  EN GP6):   R_IS -> CH4,  L_IS -> CH5
#     pitch driver (GP10/GP11, EN GP7):  R_IS -> CH2,  L_IS -> CH3
#     knee  driver (GP14/GP15, EN GP22): R_IS -> CH0,  L_IS -> CH1
# The earlier (0,1)/(2,3)/(4,5) order had roll and knee swapped relative to the
# board. Still worth one bench check -- command a single joint and confirm it is
# that joint's reading that moves -- because the harness could differ from the
# schematic.
roll_i  = CurrentSense(adc, channels=(4, 5), load_ohms=SENSE_OHMS, divider_ratio=DIVIDER_RATIO)
pitch_i = CurrentSense(adc, channels=(2, 3), load_ohms=SENSE_OHMS, divider_ratio=DIVIDER_RATIO)
knee_i  = CurrentSense(adc, channels=(0, 1), load_ohms=SENSE_OHMS, divider_ratio=DIVIDER_RATIO)
# Every PWM is still 0 here, so this is the true zero-load offset.
for s in (roll_i, pitch_i, knee_i):
    s.tare()

# Early-touchdown abort: a joint whose current stays above its threshold
# mid-swing means the foot met the ground early (see contact_detect.py for the
# assumptions). None leaves a joint out of the check.
#
# DISABLED UNTIL CALIBRATED. The old 3.0 A placeholders tripped on the first
# swing in simulation: the PID is at full duty for any error over ~1.25 deg,
# which draws close to the 9.2 A stall current in a normal swing. To calibrate,
# on the stand with the current-channel fix flashed (older readings went to the
# wrong joints): set CURRENT_LOG = True, log each joint's current while the leg
# swings with its foot in the air, then again with the foot pressed down
# mid-swing, and set each threshold between the two. Knee note (188:1 motor):
# the same motor current is 1.9x the joint torque it was on the 99.5:1.
TOUCHDOWN_AMPS = _cfg("TOUCHDOWN_AMPS", {"roll": None, "pitch": None, "knee": None})
touchdown = TouchdownDetector(
    sensors={"roll": roll_i, "pitch": pitch_i, "knee": knee_i},
    thresholds_amps=TOUCHDOWN_AMPS)

# Self-calibrating touchdown detection (touchdown_learn.py). Nothing to set by
# hand: the leg learns its own normal knee/pitch current and tracking error at
# every gait tick from its first few clean steps, then keeps adapting. Reports
# to the Pi (foothold_feedback.py reads them):
#   TD,<leg>,<E|P|M>,<feature>,<roll>,<pitch>,<knee>,<ref roll>,<ref pitch>,<ref knee>
#   TDCAL,<leg>,<steps learned>,<loaded knee A>        once, when warm-up ends
# E = early contact mid-swing, P = plant (first tick on the ground ended
# normally), M = miss (knee never took its usual load: no ground). <roll..knee>
# are the measured angles; <ref ...> the commanded angles they should be
# compared with, so the Pi can work out where the ground really was.
#
# TOUCHDOWN_ABORT False = report only: the leg keeps walking exactly as before.
# Set it True to also abort on an early contact (same path as CONTACT above),
# after the TD reports have been checked against reality.
AUTO_TOUCHDOWN = _cfg("AUTO_TOUCHDOWN", True)
TOUCHDOWN_ABORT = _cfg("TOUCHDOWN_ABORT", False)
learner = TouchdownLearner(
    features=(("knee_i", 0.3, False), ("pitch_i", 0.3, False),
              ("knee_err", 2.0, True), ("pitch_err", 2.0, True)),
    load_feature="knee_i")
learner_buf = None      # the gait_buffer the learner's layout was taken from

# Current report to the Pi (dashboard), over the gait UART:
#   CUR,<leg>,<roll R>,<roll L>,<pitch R>,<pitch L>,<knee R>,<knee L>   in mA,
# -1 for a joint whose ADC reads as dead.
CURRENT_REPORT_MS = 200
last_current_report = time.ticks_ms()
# Position report to the Pi, on the same cadence:
#   POS,<leg>,<roll>,<pitch>,<knee>,<encoder errors>,<homed 0/1>,<fw version>,
#       <roll err>,<pitch err>,<knee err>,<state>
# <state> is what the leg is doing: 1 = it aborted and is switched off, 2 = powered
# (0 after a Stop), 4 = playing a walking cycle, added together. ABORTED and PILOST
# are sent once and can be lost; this lets the Pi notice anyway.
# Angles are the measured joint angles in degrees. This is what lets the Pi
# ramp a leg from where it actually IS (after a Stop, a stall, a second Stand)
# instead of from where it assumes it is. <homed> is 0 until a HOME command has
# been received since power-up, so a board that reset mid-run is visible to the
# Pi within one report. <encoder errors> is the total of invalid quadrature
# transitions across the three joints; it should stay 0. <fw version> is
# FW_VERSION, and the three errors are target minus measured, in degrees --
# both for the dashboard. Fields are only ever appended, so an older Pi that
# reads the first seven still works.
POSITION_REPORT_MS = 200
# Offset half a period from the current report so the two lines do not queue
# behind each other on the UART.
last_position_report = time.ticks_add(time.ticks_ms(), POSITION_REPORT_MS // 2)
# Same readings to USB (Thonny) for bench calibration. Off for real runs: a USB
# host that holds the port open without reading can block print().
CURRENT_LOG = _cfg("CURRENT_LOG", False)
CURRENT_LOG_MS = 100
last_current_log = time.ticks_ms()
adc_fault_reported = False

# --- Pack voltage ---
# On each board, one ADC's CH6 has B+ -> 3 x 10k in series -> CH6 -> 10k -> GND
# (1 uF at the pin) and the other ADC's CH6 is tied straight to GND. Every Pico
# reads CH6; a grounded one reads ~0 and stays quiet, so no per-leg setting is
# needed. 12.6 V (3S full) reads ~3.15 V at the ADC; the 3.3 V scale tops out
# at ~13.2 V of pack. Sent on the CURRENT_REPORT_MS schedule as
# VBAT,<leg>,<mV>, or -1 when the ADC reads as dead (or the pack is over
# ~13.2 V, which also hits INVALID_RAW).
VBAT_CHANNEL = 6
VBAT_DIVIDER = 10.0 / 40.0      # R_bottom / (R_top + R_bottom)
# Multiplier for resistor tolerance and vref error. Set it from a multimeter
# reading of the pack: VBAT_CAL = meter volts / reported volts. Per Pico, since
# each divider has its own resistors.
VBAT_CAL = _cfg("VBAT_CAL", 1.0)   # per-Pico, set in leg_config.py
# Below this the channel counts as grounded (no divider on this ADC) or the pack
# as disconnected, and nothing is sent. Well under a flat 3S pack (~9 V).
VBAT_PRESENT_V = 5.0
VBAT_SAMPLES = 8
vbat_volts = None           # smoothed. None until the first valid reading.
print("Current sense setup successful")

uart = UART(0, baudrate=115200, tx=Pin(0), rx=Pin(1), rxbuf=1024, txbuf=1024)


def say(text):
    """Send one line to the Pi as TEXT*HH, HH being the XOR of every byte of TEXT
    (as in NMEA). The Pi drops a line that fails it (link_frame.check_line)."""
    text = text.strip()
    check = 0
    for b in text.encode():
        check ^= b
    uart.write("%s*%02X\n" % (text, check))


print("UART setup successful")
print("--------------------")

# --- Protocol ---
START_MARKER = b'\xAA\xAA'
HOME_MARKER = b'\xAB\xAB'           # web UI "Home this leg" command, no payload
RELAX_MARKER = b'\xAC\xAC'          # web UI "Stop" command, no payload
HEARTBEAT_MARKER = b'\xAD\xAD'      # "the Pi is alive", no payload, changes nothing
CYCLE_END_MARKER = b'\xFF' * 16     # gait: loop the buffer indefinitely
ONESHOT_END_MARKER = b'\xFE' * 16   # recovery: hold on the final step
PAYLOAD_SIZE = 16
ANGLE_LIMIT = 360.0

# Link protocol 3 (the Pi's copy is Pi5/link_frame.py, keep them identical):
#
#     AA AA | seq | count | age (2 bytes) | step x count | end marker | crc16
#
# age and crc16 are big endian. age is how many ms into the walking cycle the
# robot is when the frame has arrived, or AGE_UNKNOWN. A leg that got its first
# walking frame late uses it to join in step with the other three.
#
# crc16 is CRC-16/CCITT-FALSE over seq, count, age, every step and the end marker.
# A frame whose length or CRC is wrong is dropped whole and counted; the leg
# keeps playing what it already had. Before this a bit error inside a step
# could become a wrong but plausible angle that went straight to the motors.
def _make_crc_table():
    table = []
    for i in range(256):
        c = i << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x1021) & 0xFFFF if c & 0x8000 else (c << 1) & 0xFFFF
        table.append(c)
    return table


_CRC_TABLE = _make_crc_table()


def crc16(data, crc=0xFFFF):
    for b in data:
        crc = ((crc << 8) & 0xFFFF) ^ _CRC_TABLE[(crc >> 8) ^ b]
    return crc


def cmd_check(marker):
    c = crc16(marker)
    return bytes(((c >> 8) & 0xFF, c & 0xFF))


# Standard check value for CRC-16/CCITT-FALSE. A wrong table must stop the
# board at boot, not quietly reject every frame the Pi ever sends.
if crc16(b"123456789") != 0x29B1:
    raise RuntimeError("CRC table is wrong")
# Desync guard, not a design limit: an overlong frame means the stream lost
# sync mid-payload, and this stops the buffer growing until MemoryError.
# It MUST stay above every frame the Pi legitimately sends, and the biggest of
# those is the Stand/Go Cartesian ramp -- pi5_main.build_ramp(steps=40) emits
# steps+1 = 41 entries. This was 32, which silently threw the Stand and Go
# ramps away: the leg never left its homed pose and the robot could not stand.
# pi5_main.PICO_MAX_FRAMES mirrors this number and refuses to send past it.
MAX_GAIT_STEPS = 48
# A frame that stops arriving part-way (Pi died mid-frame, a dropped byte) used
# to leave the parser in is_receiving for good -- and Stop, Home and the
# heartbeat are only recognised OUTSIDE a frame, so a stuck parser ignored Stop.
# If no complete payload arrives for this long, the partial frame is dropped
# and the parser goes back to scanning for markers. The slowest legitimate
# sender is the recovery path at one payload per 10 ms.
RX_FRAME_TIMEOUT_MS = 250
AGE_UNKNOWN = 0xFFFF
HEADER_SIZE = 4
# A new trajectory (ramp, recovery, first walking frame) has to begin near where
# the leg is. One that starts further away than this at any joint is refused and
# reported as JUMP,<leg>,<joint>,<deg>; the leg keeps what it was doing. The Pi
# always ramps from the measured pose, so this only trips when the two disagree
# about where the leg is. The largest legitimate jump is a walking leg being
# sent straight to the stand pose, 16 deg plus tracking lag.
MAX_START_JUMP_DEG = _cfg("MAX_START_JUMP_DEG", 35.0)
# A ramp waits while a joint is further than this from its target. With the motor
# power off (e-stop) the target used to run on without the leg, up to 45 deg ahead
# before the stall check cut in, and the leg lunged there if power came back.
# A normal ramp lags less than 9 deg.
RAMP_LAG_DEG = 20.0

# Must match ik_and_gait.HOME_POSE on the Pi. Zeroing here only redefines what
# "current position" means -- it does not move the leg -- so this has to be the
# exact pose the leg was physically placed in by hand before homing.
HOME_POSE = (90.0, 0.0, 180.0)

# How often the step clock is re-aligned to a frame boundary.
#
# Every leg's end marker lands within a millisecond or two of the others, so
# resetting last_step_time there is a perfect cross-leg sync -- but it also
# throws away the partially-elapsed tick, and the Pi re-sends far more often
# than every 40 ms. Doing it on EVERY frame meant the tick never expired at all:
# measured 0 gait steps in 20 s for any re-send faster than 69 ms (29.3 ms of
# wire time + the 40 ms tick). The robot stood still while the Pi believed it
# was walking.
#
# So sync on a timer instead. Between syncs each board free-runs on its own
# crystal; at a worst-case 100 ppm spread that is 0.5 ms of drift over 5 s,
# against the 90 ms tick and the one-tick guard band between each leg's swing
# window. The sync steers the step clock toward the cycle age in the frame, by at
# most half a tick, so it no longer cuts a tick short.
RESYNC_INTERVAL_MS = 5000

# --- State Management ---
gait_buffer = []
# Frames land HERE while a new one is arriving, and are swapped into
# gait_buffer only once its end marker is parsed. gait_buffer used to be
# cleared at START_MARKER and refilled in place, which meant step 3 had nothing
# to play for the whole ~29.3 ms a frame takes on the wire -- so every steering
# or IMU update froze the gait for the duration, on top of the step-clock reset
# above. Staging lets the leg keep walking the previous cycle until the new one
# is complete, which is also what makes a desynced or truncated frame harmless.
rx_buffer = []
is_receiving = False
# Protocol 2 frame parser state. rx_stage: 0 = header (seq, count), 1 = steps
# and the end marker, 2 = the two CRC bytes.
rx_stage = 0
rx_seq = 0
rx_count = 0
rx_age = AGE_UNKNOWN
rx_crc = 0
rx_end = b''
# Link health, reported as LINK,<id>,<ok>,<bad>,<gaps>,<last reason> whenever
# bad or gaps changes (at most once a second). `gaps` counts frames that never
# arrived at all, i.e. the sequence number skipped.
last_seq = -1
# Sequence number and CRC of the last frame that was acted on. The Pi resends a
# frame with the same number if it missed the ACK; that copy is acknowledged
# again but not played again. -1 = nothing to compare with.
done_seq = -1
done_crc = 0
ok_frames = 0
bad_frames = 0
seq_gaps = 0
last_bad_reason = "-"
link_reported = (0, 0)
last_link_report = time.ticks_ms()
has_aborted = False
cycle_buffer = True
current_step_index = 0
# Web UI "Stop": no active holding torque, but the encoder ISR keeps counting
# regardless of this flag, so position (and homing) survives being unpowered.
# Resumes automatically the moment a real command arrives -- see HOME_MARKER
# and the end-of-frame handling below -- no separate "resume" command exists.
powered = True
# True once a HOME command has been received since power-up. Reported in every
# POS and LEG line so the Pi can tell a board that has lost its encoder zero
# (a reset) from one that still has it.
homed = False
# 90 ms, set by the knee. The crawl gait asks the knee for 10.6 deg per tick
# through liftoff and touchdown (pitch 6.9, roll 3.9). The knee motor is the
# 188:1 5203: 30 RPM = 180 deg/s free speed at 12 V, less on a 3S pack below
# 12 V. At 90 ms the knee peaks at 118 deg/s (66% of free speed), pitch at
# 76 deg/s and roll at 44 deg/s (21% and 12% of their 360 deg/s).
#   tick   knee peak        walking speed (old 20-step gait, 13.33 cm per cycle)
#   40 ms  266 deg/s 148%   the knee cannot follow -- do not use
#   80 ms  133 deg/s  74%   8.3 cm/s
#   90 ms  118 deg/s  66%   7.4 cm/s   <- default tick
# The gait is now 26 steps with a 5-sample swing (GAIT_STEPS / SWING_STEPS in
# Pi5/inverse_kinematics/ik_and_gait.py): at 90 ms the knee peaks at ~60% of
# free speed and the robot walks ~5.3 cm/s. Frames are 26 entries, well under
# MAX_GAIT_STEPS.
# If the knee motors are ever swapped back to 99.5:1, 40 ms is valid again.
# Raising STAND_HEIGHT raises the knee rate (11.6 deg per tick at 40 cm).
# Lower the tick only after checking on the bench that the legs still track
# their targets. Must match STEP_TICK_S in pi5_main.py.
STEP_TICK_MS = 90
last_step_time = time.ticks_ms()
last_resync = time.ticks_ms()
prev_byte = b''
# A command marker was seen; its two CRC bytes are still arriving.
cmd_pending = None
cmd_got = b''
cmd_ms = 0

# --- Pi link supervision ---
# Time of the last VALID thing heard from the Pi: a marker or a well-formed
# payload. Line noise does not count.
last_pi_ms = time.ticks_ms()
# Time of the last payload-level progress inside a frame (RX_FRAME_TIMEOUT_MS).
last_rx_ms = time.ticks_ms()
# True while the link is considered down. Starts True: nothing has been heard
# yet, and there is no gait to stop.
pi_lost = True

# --- Leg Identity Announcement ---
# Repeats until the Pi sends a first complete frame, so the Pi still learns the
# map when it boots after the Picos rather than before them. It also resumes
# whenever the Pi link drops, so a Pi that RESTARTS mid-session can rebuild its
# port map -- these boards used to stay silent after their first frame, which
# left a restarted Pi unable to identify any leg.
#   LEG,<id>,<homed 0/1>
ANNOUNCE_INTERVAL_MS = 500
identified = False
last_announce = time.ticks_ms()

# Holds at 0,0,0 -- wherever the leg physically is at power-on -- until either
# a HOME command or a gait frame arrives. move_to() drives toward this every
# loop regardless, so an unhomed leg just sits under light PID hold, not slack.
current_targets = [0.0, 0.0, 0.0]
# True while the zero-PWM branch is holding drive off, so PID state can be reset
# once on the transition back rather than every pass.
drive_was_cut = False

# Started last, after every slow one-off (ADC tare, UART setup), so boot itself
# cannot trip it.
wdt = machine.WDT(timeout=WATCHDOG_MS) if ENABLE_WATCHDOG else None

_crashed = False
try:
    while True:
        if wdt is not None:
            wdt.feed()

        # 1. READ UART (Binary Protocol Parser)
        # Drains everything buffered each pass; a single read per loop falls behind
        # the 16-byte-per-1.4ms arrival rate and overruns the RX buffer.
        while True:
            if not is_receiving:
                # Scan a byte at a time. Reading in 2-byte pairs can never recover
                # from an odd-byte misalignment, because the marker and the payload
                # are both even-length so the pairing parity never shifts.
                if not uart.any():
                    if cmd_pending is not None and time.ticks_diff(
                            time.ticks_ms(), cmd_ms) > RX_FRAME_TIMEOUT_MS:
                        cmd_pending = None      # the CRC bytes never came
                    break
                byte = uart.read(1)
                if cmd_pending is not None:
                    # Home, Stop and the heartbeat are marker + CRC-16 of the
                    # marker. Act only when both CRC bytes match; anything else
                    # is line noise and is dropped without effect.
                    cmd_got += byte
                    if len(cmd_got) < 2:
                        continue
                    candidate = cmd_pending if cmd_got == cmd_check(cmd_pending) else b''
                    cmd_pending = None
                    prev_byte = b''
                else:
                    candidate = prev_byte + byte
                    if candidate == HOME_MARKER or candidate == RELAX_MARKER \
                            or candidate == HEARTBEAT_MARKER:
                        cmd_pending = candidate
                        cmd_got = b''
                        cmd_ms = time.ticks_ms()
                        prev_byte = b''
                        continue
                if candidate == START_MARKER:
                    rx_buffer = []
                    is_receiving = True
                    rx_stage = 0
                    # Nothing is cleared here any more. This used to reset the
                    # abort latch, the stall latches and the touchdown detector
                    # on EVERY start marker -- but the Pi re-sends the walking
                    # cycle as often as every 100 ms while it steers or levels,
                    # and the stall timer needs 1.5 s. Each re-send restarted
                    # that timer, so a jammed joint could sit at full duty for
                    # as long as the robot kept turning. Those latches are now
                    # cleared only when a genuinely NEW trajectory is committed
                    # (see the end-marker handling), which is the Pi's actual
                    # answer to a fault.
                    last_pi_ms = time.ticks_ms()
                    last_rx_ms = last_pi_ms
                    pi_lost = False
                    prev_byte = b''
                elif candidate == HOME_MARKER:
                    # Manual homing: the leg was positioned by hand, so "current
                    # position" IS HOME_POSE now -- redefine the encoder zero to
                    # match without commanding any motion, then hold there.
                    roll_j.zero_at(HOME_POSE[0])
                    pitch_j.zero_at(HOME_POSE[1])
                    knee_j.zero_at(HOME_POSE[2])
                    current_targets = list(HOME_POSE)
                    gait_buffer = []
                    rx_buffer = []
                    is_receiving = False
                    has_aborted = False
                    touchdown.reset()
                    powered = True   # a Home command means "now hold here"
                    homed = True
                    for j in JOINTS:
                        j.max_power = 1.0
                    done_seq = -1
                    last_pi_ms = time.ticks_ms()
                    pi_lost = False
                    say("HOMED,%d\n" % LEG_ID)
                    prev_byte = b''
                elif candidate == RELAX_MARKER:
                    # Stop: cut active holding torque and forget the gait, so
                    # only a new ramp can move this leg again. Does not touch the
                    # encoder, so position tracking carries on and nothing needs
                    # re-homing once power resumes. The Pi repeats Stop until it
                    # hears RELAXED.
                    powered = False
                    gait_buffer = []
                    done_seq = -1
                    say("RELAXED,%d\n" % LEG_ID)
                    last_pi_ms = time.ticks_ms()
                    pi_lost = False
                    prev_byte = b''
                elif candidate == HEARTBEAT_MARKER:
                    last_pi_ms = time.ticks_ms()
                    pi_lost = False
                    prev_byte = b''
                else:
                    prev_byte = byte
            else:
                # Frame body (link protocol 3). Anything wrong -- a bad count, a
                # step that is not a plausible angle, an end marker in the wrong
                # place, a CRC mismatch, or the frame stopping part-way -- drops
                # the staged copy and goes back to scanning for a start marker.
                # The leg keeps playing whatever it already had.
                bad_reason = None
                frame_done = False
                need = PAYLOAD_SIZE if rx_stage == 1 else (HEADER_SIZE if rx_stage == 0 else 2)
                if uart.any() < need:
                    if time.ticks_diff(time.ticks_ms(), last_rx_ms) > RX_FRAME_TIMEOUT_MS:
                        bad_reason = "timeout"
                    else:
                        break
                else:
                    chunk = uart.read(need)
                    last_rx_ms = time.ticks_ms()
                    if rx_stage == 0:
                        rx_seq = chunk[0]
                        rx_count = chunk[1]
                        rx_age = (chunk[2] << 8) | chunk[3]
                        rx_crc = crc16(chunk)
                        rx_stage = 1
                        if rx_count > MAX_GAIT_STEPS:
                            bad_reason = "count"
                    elif rx_stage == 1:
                        if chunk == CYCLE_END_MARKER or chunk == ONESHOT_END_MARKER:
                            if len(rx_buffer) != rx_count:
                                bad_reason = "length"
                            else:
                                rx_crc = crc16(chunk, rx_crc)
                                rx_end = chunk
                                rx_stage = 2
                        elif len(rx_buffer) >= rx_count:
                            bad_reason = "length"      # no end marker where it belongs
                        else:
                            rx_crc = crc16(chunk, rx_crc)
                            try:
                                parts = list(struct.unpack('ffff', chunk))
                            except Exception:
                                parts = None
                            # Non-finite or out-of-range angles are never valid.
                            if parts is not None and all(-ANGLE_LIMIT <= v <= ANGLE_LIMIT for v in parts[:3]):
                                rx_buffer.append(parts)
                            else:
                                bad_reason = "value"
                    else:
                        if ((chunk[0] << 8) | chunk[1]) != rx_crc:
                            bad_reason = "crc"
                        else:
                            frame_done = True

                if bad_reason is not None:
                    # A frame whose header arrived still uses up its number, so
                    # `gaps` only counts frames that never arrived at all.
                    if rx_stage > 0:
                        last_seq = rx_seq
                    rx_buffer = []
                    is_receiving = False
                    prev_byte = b''
                    bad_frames += 1
                    last_bad_reason = bad_reason
                    continue
                if not frame_done:
                    continue

                # A complete, verified frame.
                ok_frames += 1
                # The same number again is a resend, not a gap.
                if last_seq >= 0 and rx_seq != last_seq and rx_seq != (last_seq + 1) & 0xFF:
                    seq_gaps += (rx_seq - last_seq - 1) & 0xFF
                last_seq = rx_seq
                full_payload = rx_end
                last_rx_ms = time.ticks_ms()

                if full_payload == CYCLE_END_MARKER or full_payload == ONESHOT_END_MARKER:
                    is_receiving = False
                    last_pi_ms = last_rx_ms
                    pi_lost = False
                    if not homed:
                        # Every angle is measured from the HOME zero. A board
                        # that has not been homed since it powered up -- or
                        # that reset mid-run -- measures from wherever it
                        # happened to boot, so any motion frame would send the
                        # leg to a meaningless pose at full duty. The Pi only
                        # learns of a reset from the next POS line, up to
                        # ~300 ms later, and a steering re-send can land first.
                        # So drop it here and say why; the leg keeps holding.
                        rx_buffer = []
                        prev_byte = b''
                        say("NOTHOMED,%d\n" % LEG_ID)
                        continue
                    new_frame = rx_buffer
                    rx_buffer = []
                    prev_byte = b''
                    new_cyclic = full_payload == CYCLE_END_MARKER
                    # ACKed but not played: a second copy of the frame already
                    # playing, an empty frame, and a walking cycle for a leg that
                    # has aborted or been stopped. Only a ramp or recovery (a
                    # one-shot) is an answer to those two; a steering re-send that
                    # crossed the ABORTED on the wire must not restart the leg.
                    if (rx_seq == done_seq and rx_crc == done_crc) or not new_frame \
                            or (new_cyclic and (has_aborted or not powered)):
                        say("ACK,%d,%d\n" % (LEG_ID, rx_seq))
                        continue
                    same_cycle = (new_cyclic and cycle_buffer
                                  and len(gait_buffer) == len(new_frame))
                    # Where a new trajectory starts: a one-shot at its first entry,
                    # a walking cycle at the point the other legs have reached.
                    start_index = 0
                    start_ms = 0
                    if new_cyclic and rx_age != AGE_UNKNOWN:
                        start_index = (rx_age // STEP_TICK_MS) % len(new_frame)
                        start_ms = rx_age % STEP_TICK_MS
                    if not same_cycle:
                        jump_joint = None
                        jump = MAX_START_JUMP_DEG
                        first = new_frame[start_index]
                        for i, name in enumerate(("roll", "pitch", "knee")):
                            d = abs(first[i] - JOINTS[i].current_angle)
                            if d > jump:
                                jump = d
                                jump_joint = name
                        if jump_joint is not None:
                            say("JUMP,%d,%s,%d\n" % (LEG_ID, jump_joint, int(jump)))
                            continue
                    say("ACK,%d,%d\n" % (LEG_ID, rx_seq))
                    done_seq = rx_seq
                    done_crc = rx_crc
                    cycle_buffer = new_cyclic
                    gait_buffer = new_frame

                    # KEEP THE PHASE across a re-send of the same walking cycle.
                    # The Pi rebuilds and re-sends the whole gait whenever steering
                    # or the IMU tilt changes, which is often. Restarting at index 0
                    # every time teleports the foot from wherever it was in the
                    # stroke to the start of swing -- measured worst case 25.6 deg
                    # at a joint / 17.6 cm at the foot, and kp saturates above
                    # 1.25 deg, so that is a full-duty slam several times a second.
                    # Continuing at the same index leaves only the geometry
                    # difference: 7.1 deg / 4.2 cm for a hard turn, and exactly zero
                    # for an IMU-only nudge.
                    #
                    # Same length + both cyclic is the test for "this is the same
                    # walking cycle, re-rendered". A one-shot ramp starts at 0,
                    # because it genuinely has to run from its first entry.
                    if same_cycle:
                        # Step clock deliberately left alone -- see
                        # RESYNC_INTERVAL_MS. Re-aligning here on every frame is
                        # what used to freeze the gait outright.
                        now_ms = time.ticks_ms()
                        if rx_age != AGE_UNKNOWN \
                                and time.ticks_diff(now_ms, last_resync) > RESYNC_INTERVAL_MS:
                            # Error between the cycle age in the frame and this
                            # leg's own position in the cycle, shortest way round.
                            period = len(gait_buffer) * STEP_TICK_MS
                            here = current_step_index * STEP_TICK_MS \
                                + time.ticks_diff(now_ms, last_step_time)
                            off = (rx_age - here + period // 2) % period - period // 2
                            off = max(-(STEP_TICK_MS // 2), min(STEP_TICK_MS // 2, off))
                            last_step_time = time.ticks_add(last_step_time, -off)
                            last_resync = now_ms
                        # A re-send of the cycle already playing is NOT a fault
                        # response, so the abort, stall and touchdown state all
                        # carry on untouched.
                    else:
                        # A genuinely new trajectory (ramp, recovery, the start of
                        # a walk): this IS the moment to re-align all four boards.
                        current_step_index = start_index
                        last_resync = time.ticks_ms()
                        last_step_time = time.ticks_add(last_resync, -start_ms)
                        # ...and it is the Pi's answer to whatever went wrong,
                        # so give the joints another go. If the jam is still
                        # physical they re-latch.
                        has_aborted = False
                        touchdown.reset()
                        roll_j.clear_stall()
                        pitch_j.clear_stall()
                        knee_j.clear_stall()
                        # Aim at the first entry straight away. The old code
                        # left current_targets on whatever the PREVIOUS buffer
                        # last commanded until the first tick expired, so
                        # every new trajectory began with a tick of driving
                        # toward a stale pose.
                        current_targets = gait_buffer[current_step_index]
                    identified = True   # the Pi is talking to us; stop announcing
                    powered = True      # a real frame arrived -- go drive it

        # 1a. PI LINK CHECK
        # Nothing valid from the Pi for PI_TIMEOUT_MS: stop stepping a cyclic
        # gait and hold the current pose. One-shot moves (ramps, recovery) are
        # left to finish -- they end in a hold on their own. The buffer is
        # dropped, not paused, on purpose: a Pi that comes back has to send a
        # new frame before this leg moves again, so walking can never resume by
        # itself just because heartbeats did.
        if PI_TIMEOUT_MS and not pi_lost \
                and time.ticks_diff(time.ticks_ms(), last_pi_ms) > PI_TIMEOUT_MS:
            pi_lost = True
            done_seq = -1           # a restarted Pi counts from 0 again
            identified = False      # start announcing again (see above)
            if gait_buffer and cycle_buffer:
                gait_buffer = []
                say("PILOST,%d\n" % LEG_ID)

        # 1a-2. LINK STATS. Only when something went wrong since the last report.
        if (bad_frames, seq_gaps) != link_reported \
                and time.ticks_diff(time.ticks_ms(), last_link_report) >= 1000:
            say("LINK,%d,%d,%d,%d,%s\n" % (
                LEG_ID, ok_frames, bad_frames, seq_gaps, last_bad_reason))
            link_reported = (bad_frames, seq_gaps)
            last_link_report = time.ticks_ms()

        # 1b. ANNOUNCE LEG IDENTITY until the Pi starts sending us gait frames
        if not identified and time.ticks_diff(time.ticks_ms(), last_announce) > ANNOUNCE_INTERVAL_MS:
            say("LEG,%d,%d\n" % (LEG_ID, 1 if homed else 0))
            last_announce = time.ticks_ms()

        # 2a-0. RUNAWAY CHECK
        # A joint going the wrong way at full duty (see motor_control.RUNAWAY_DEG).
        # Its measured angle is worthless, so the zero is thrown away with it: the
        # leg stays unpowered, refuses every motion frame, and the next POS line
        # tells the Pi it is no longer homed. Only homing it again clears this.
        for name, j in (("roll", roll_j), ("pitch", pitch_j), ("knee", knee_j)):
            if j.runaway and not has_aborted:
                say("RUNAWAY,%d,%s\n" % (LEG_ID, name))
                has_aborted = True
                homed = False
                gait_buffer = []

        # 2a. STALL CHECK (The Abort Logic, hardware-damage branch)
        # A joint whose PID has been pinned at full duty without closing its error
        # has met something it cannot move. JointController latches .stalled and has
        # already zeroed that joint's PWM; raise the same ABORTED path the touchdown check uses
        # so the Pi brings the whole robot to a safe pose instead of leaving three
        # legs walking. Without this the joint simply held 100% duty until something
        # burned out -- see ENGINEERING_NOTES.
        stalled_joint = None
        for name, j in (("roll", roll_j), ("pitch", pitch_j), ("knee", knee_j)):
            if j.stalled:
                stalled_joint = name
                break
        if stalled_joint is not None and not has_aborted:
            say("STALL,%d,%s\n" % (LEG_ID, stalled_joint))
            msg = "ABORTED,%.2f,%.2f,%.2f" % (roll_j.current_angle, pitch_j.current_angle, knee_j.current_angle)
            say(msg)
            has_aborted = True
            gait_buffer = []

        # 2b. GROUND CHECK (The Abort Logic)
        # A sustained motor-current spike while this leg should be airborne is read
        # as its foot touching down early (see contact_detect.py). Sampled first
        # so the check sees this pass's reading.
        roll_i.update()
        pitch_i.update()
        knee_i.update()
        adc_ok = roll_i.valid and pitch_i.valid and knee_i.valid
        if not adc_ok and not adc_fault_reported:
            # Not an abort: the leg still walks, it just has no touchdown check.
            say("ADCFAULT,%d\n" % LEG_ID)
            adc_fault_reported = True
        elif adc_ok:
            adc_fault_reported = False

        # 3. CHOOSE TARGETS (every STEP_TICK_MS)
        # `is_receiving` is NOT a condition here any more: gait_buffer is the last
        # COMPLETE frame (an arriving one lands in rx_buffer), so the leg keeps
        # walking normally while the next frame is on the wire.
        if gait_buffer and not has_aborted:
            current_step_swing = gait_buffer[current_step_index][3] > 0.5
            contact_joint = touchdown.update(current_step_swing)
            if contact_joint is not None:
                say("CONTACT,%d,%s\n" % (LEG_ID, contact_joint))
                msg = "ABORTED,%.2f,%.2f,%.2f" % (roll_j.current_angle, pitch_j.current_angle, knee_j.current_angle)
                say(msg)
                has_aborted = True
                gait_buffer = []

        # 2c. SELF-CALIBRATING TOUCHDOWN (touchdown_learn.py)
        # Only while a walking cycle plays under power with a working ADC;
        # anything else (ramps, recovery, Stop, an abort) drops the step in
        # progress so it is never learned from.
        if AUTO_TOUCHDOWN:
            if gait_buffer and cycle_buffer and powered and not has_aborted and adc_ok:
                if gait_buffer is not learner_buf:
                    learner.set_gait([e[3] > 0.5 for e in gait_buffer])
                    learner_buf = gait_buffer
                ev = learner.update(current_step_index, (
                    knee_i.amps, pitch_i.amps,
                    current_targets[2] - knee_j.current_angle,
                    current_targets[1] - pitch_j.current_angle))
                if ev is not None:
                    kind, feat = ev
                    if kind == "R":
                        say("TDCAL,%d,%d,%.2f\n" % (
                            LEG_ID, learner.steps_learned, learner.loaded_level()))
                    else:
                        ref = gait_buffer[learner.ref_index]
                        say("TD,%d,%s,%s,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f\n" % (
                            LEG_ID, kind, feat, roll_j.current_angle,
                            pitch_j.current_angle, knee_j.current_angle,
                            ref[0], ref[1], ref[2]))
                        if kind == "E" and TOUCHDOWN_ABORT:
                            say("CONTACT,%d,%s\n" % (LEG_ID, feat.split("_")[0]))
                            msg = "ABORTED,%.2f,%.2f,%.2f" % (roll_j.current_angle, pitch_j.current_angle, knee_j.current_angle)
                            say(msg)
                            has_aborted = True
                            gait_buffer = []
                            learner.pause()
            else:
                learner.pause()

        if gait_buffer and not has_aborted:
            elapsed = time.ticks_diff(time.ticks_ms(), last_step_time)
            if elapsed >= STEP_TICK_MS:
                # Advance by exactly one tick instead of resetting to now.
                # Resetting made the real cadence 40 ms PLUS however long the
                # pass took (~1-2 ms of loop, more while a frame is arriving),
                # so it tracked each board's own jitter -- tolerable while every
                # end marker re-synced the clock, but not now that a re-sync is
                # only every RESYNC_INTERVAL_MS. Fixed-step keeps the four legs
                # phase-locked to their crystals alone.
                if elapsed >= 2 * STEP_TICK_MS:
                    last_step_time = time.ticks_ms()      # fell behind; snap
                else:
                    last_step_time = time.ticks_add(last_step_time, STEP_TICK_MS)
                if cycle_buffer:
                    current_step_index = (current_step_index + 1) % len(gait_buffer)
                elif current_step_index < len(gait_buffer) - 1 and max(
                        [abs(current_targets[i] - JOINTS[i].current_angle)
                         for i in range(3)]) < RAMP_LAG_DEG:
                    # One-shot trajectory (ramp, recovery): advance to the end, then
                    # hold. It waits for a leg that is not following.
                    current_step_index += 1
                current_targets = gait_buffer[current_step_index]

        # 4. EXECUTE CLOSED LOOP PID UPDATES
        # FIX: Run loop if we aren't aborted, regardless of incoming background updates.
        if has_aborted or not powered:
            # Same zero-PWM fallback for both cases: an abort is a fault latch that
            # needs recovery, "not powered" is the deliberate Stop command -- either
            # way the joint gets no drive current. The encoder ISR is independent of
            # this branch and keeps counting, so current_angle stays valid.
            roll_j.forward_pwm.duty_u16(0)
            roll_j.backward_pwm.duty_u16(0)
            pitch_j.forward_pwm.duty_u16(0)
            pitch_j.backward_pwm.duty_u16(0)
            knee_j.forward_pwm.duty_u16(0)
            knee_j.backward_pwm.duty_u16(0)
            drive_was_cut = True
        else:
            if drive_was_cut:
                # Drive has been off for an unknown length of time (a Stop can last
                # minutes). Without this the first move_to() sees a dt spanning the
                # whole gap and dumps error*dt into the integrator, saturating it in
                # one call. Same stale-dt failure the out-of-range guard already fixes.
                roll_j.reset_pid()
                pitch_j.reset_pid()
                knee_j.reset_pid()
                drive_was_cut = False
            roll_j.move_to(current_targets[0])
            pitch_j.move_to(current_targets[1])
            knee_j.move_to(current_targets[2])

        # 5. REPORT MOTOR CURRENT (dashboard, and Thonny when CURRENT_LOG is on)
        if time.ticks_diff(time.ticks_ms(), last_current_report) >= CURRENT_REPORT_MS:
            last_current_report = time.ticks_ms()
            vals = []
            for s in (roll_i, pitch_i, knee_i):
                for a in s.channel_amps:
                    vals.append(int(a * 1000) if s.valid else -1)
            say("CUR,%d,%d,%d,%d,%d,%d,%d\n" % (LEG_ID, vals[0], vals[1],
                                                         vals[2], vals[3], vals[4], vals[5]))
            # Pack voltage: 8 conversions once per report, not every pass, so the
            # cost is a few hundred us every CURRENT_REPORT_MS.
            vbat_total = 0
            vbat_ok = True
            for _ in range(VBAT_SAMPLES):
                raw = adc.read_raw(VBAT_CHANNEL)
                if raw >= INVALID_RAW:
                    vbat_ok = False
                vbat_total += raw
            if not vbat_ok:
                vbat_volts = None
                say("VBAT,%d,-1\n" % LEG_ID)
            else:
                v = (vbat_total / VBAT_SAMPLES) * adc.vref / adc.FULL_SCALE / VBAT_DIVIDER * VBAT_CAL
                if v < VBAT_PRESENT_V:
                    # Grounded CH6 (no divider on this ADC): send nothing.
                    vbat_volts = None
                else:
                    # Seed with the first reading so the value doesn't ramp up from 0.
                    if vbat_volts is None:
                        vbat_volts = v
                    else:
                        vbat_volts += SMOOTHING * (v - vbat_volts)
                    say("VBAT,%d,%d\n" % (LEG_ID, int(vbat_volts * 1000)))
        if CURRENT_LOG and time.ticks_diff(time.ticks_ms(), last_current_log) >= CURRENT_LOG_MS:
            last_current_log = time.ticks_ms()
            swing = len(current_targets) > 3 and current_targets[3] > 0.5
            print("I swing=%d roll=%.2f pitch=%.2f knee=%.2f" % (
                swing, roll_i.amps, pitch_i.amps, knee_i.amps))

        # 6. REPORT JOINT POSITION (see POSITION_REPORT_MS)
        if time.ticks_diff(time.ticks_ms(), last_position_report) >= POSITION_REPORT_MS:
            last_position_report = time.ticks_ms()
            r_now = roll_j.current_angle
            p_now = pitch_j.current_angle
            k_now = knee_j.current_angle
            say("POS,%d,%.2f,%.2f,%.2f,%d,%d,%d,%.1f,%.1f,%.1f,%d\n" % (
                LEG_ID, r_now, p_now, k_now,
                roll_j.enc_errors + pitch_j.enc_errors + knee_j.enc_errors,
                1 if homed else 0, FW_VERSION,
                current_targets[0] - r_now, current_targets[1] - p_now,
                current_targets[2] - k_now,
                (1 if has_aborted else 0) | (2 if powered else 0)
                | (4 if gait_buffer and cycle_buffer and not has_aborted else 0)))

        time.sleep_ms(1)

except KeyboardInterrupt:
    print("Stopped from the REPL.")
except Exception as e:
    _crashed = True
    # Tell the Pi (best effort) and the USB console what happened.
    try:
        say("FAULT,%d\n" % LEG_ID)
    except Exception:
        pass
    sys.print_exception(e)
finally:
    # Whatever ended the loop, nothing is running the PID any more, so no PWM
    # may be left at a non-zero duty.
    all_motors_off()

if _crashed and ENABLE_WATCHDOG:
    # Restart cleanly rather than sitting dead. The board comes back up
    # un-homed and says so in its POS/LEG lines, so the Pi stops the walk and
    # asks for this leg to be homed again.
    time.sleep_ms(100)
    machine.reset()
