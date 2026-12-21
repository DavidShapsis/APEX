"""Bench test: spin all three leg motors at medium speed and read the encoders.

For ONE leg board (one Pico). Needs the motor modules powered (pack connected,
fuses in). Run it with the leg off the ground or the motors free to turn, because
it drives roll, pitch and knee at the same time and has no angle limits.

What it does:
  1. Ramps all three motors up to SPEED, holds RUN_SECONDS, ramps down.
  2. Does the same in the other direction.
  3. Counts encoder edges the whole time, prints live counts, and at the end
     reports each encoder as FOUND (with counts) or NOT FOUND (no edges seen).

Stop at any time with Ctrl+C. Every output is forced off on exit.

Pins are the same as pico_main.py (roll, pitch, knee).
"""
import time
from machine import Pin, PWM

# ---- settings ----
SPEED = 0.50          # medium speed: fraction of full duty (0 to 1)
RUN_SECONDS = 2.0     # hold time at speed, each direction
RAMP_SECONDS = 1.0    # time to ramp up or down
PRINT_EVERY_MS = 500  # live encoder printout interval
PWM_FREQ = 1000       # Hz, same as motor_control.py
ENABLED = ("roll", "pitch", "knee")   # remove a name to leave that motor off

# name: BTS7960 RPWM, LPWM, EN pins and encoder A, B pins (from pico_main.py)
PINS = {
    "roll":  dict(rpwm=3,  lpwm=2,  en=6,  a=4,  b=5),
    "pitch": dict(rpwm=11, lpwm=10, en=7,  a=8,  b=9),
    "knee":  dict(rpwm=15, lpwm=14, en=22, a=12, b=13),
}

# Quadrature table: index = (previous state << 2) | new state, state = (A << 1) | B.
# +1 / -1 valid step, 0 no change, 2 invalid (a missed edge).
_TABLE = (0, 1, -1, 2,
          -1, 0, 2, 1,
          1, 2, 0, -1,
          2, -1, 1, 0)


class Joint:
    def __init__(self, name, rpwm, lpwm, en, a, b):
        self.name = name
        # Outputs off first, then set up the bridge.
        self.en = Pin(en, Pin.OUT, value=0)
        self.fwd = PWM(Pin(rpwm))
        self.rev = PWM(Pin(lpwm))
        self.fwd.freq(PWM_FREQ)
        self.rev.freq(PWM_FREQ)
        self.fwd.duty_u16(0)
        self.rev.duty_u16(0)
        # Encoder
        self.a = Pin(a, Pin.IN)
        self.b = Pin(b, Pin.IN)
        self.state = (self.a.value() << 1) | self.b.value()
        self.count = 0      # net signed counts
        self.edges = 0      # valid steps seen, any direction
        self.errors = 0     # invalid transitions (missed edges)
        isr = self._isr     # create the bound method once
        self.a.irq(trigger=Pin.IRQ_RISING | Pin.IRQ_FALLING, handler=isr)
        self.b.irq(trigger=Pin.IRQ_RISING | Pin.IRQ_FALLING, handler=isr)

    def _isr(self, pin):
        new = (self.a.value() << 1) | self.b.value()
        step = _TABLE[(self.state << 2) | new]
        self.state = new
        if step == 2:
            self.errors += 1
        elif step:
            self.count += step
            self.edges += 1

    def drive(self, fraction):
        """fraction: -1 to 1. Positive = RPWM side, negative = LPWM side."""
        duty = int(abs(fraction) * 65535)
        if duty > 0:
            self.en.value(1)
        if fraction >= 0:
            self.rev.duty_u16(0)
            self.fwd.duty_u16(duty)
        else:
            self.fwd.duty_u16(0)
            self.rev.duty_u16(duty)

    def off(self):
        self.fwd.duty_u16(0)
        self.rev.duty_u16(0)
        self.en.value(0)


def live_line(joints):
    return "  ".join("%s=%d" % (j.name, j.count) for j in joints)


def ramp(joints, start, end, seconds, last_print):
    steps = max(1, int(seconds / 0.02))
    for i in range(1, steps + 1):
        level = start + (end - start) * i / steps
        for j in joints:
            j.drive(level)
        time.sleep(0.02)
        if time.ticks_diff(time.ticks_ms(), last_print) >= PRINT_EVERY_MS:
            last_print = time.ticks_ms()
            print(live_line(joints))
    return last_print


def hold(joints, level, seconds, last_print):
    end = time.ticks_add(time.ticks_ms(), int(seconds * 1000))
    while time.ticks_diff(end, time.ticks_ms()) > 0:
        for j in joints:
            j.drive(level)
        time.sleep(0.02)
        if time.ticks_diff(time.ticks_ms(), last_print) >= PRINT_EVERY_MS:
            last_print = time.ticks_ms()
            print(live_line(joints))
    return last_print


def main():
    joints = [Joint(n, **PINS[n]) for n in ENABLED]
    print("Motor + encoder test: %s at %d%% speed" % (", ".join(ENABLED), int(SPEED * 100)))
    print("Motors must be powered (pack connected, fuses in). Ctrl+C to stop.")
    time.sleep(1)
    try:
        last = time.ticks_ms()
        for direction in (1, -1):
            print("Direction:", "forward" if direction > 0 else "reverse")
            last = ramp(joints, 0.0, SPEED * direction, RAMP_SECONDS, last)
            last = hold(joints, SPEED * direction, RUN_SECONDS, last)
            last = ramp(joints, SPEED * direction, 0.0, RAMP_SECONDS, last)
            time.sleep(0.5)
    except KeyboardInterrupt:
        print("Stopped by user")
    finally:
        for j in joints:
            j.off()

    print("--- Encoder results ---")
    for j in joints:
        if j.edges > 0:
            print("%s: FOUND, net %d counts, %d edges, %d missed" % (j.name, j.count, j.edges, j.errors))
        else:
            print("%s: encoder NOT FOUND (no edges seen)" % j.name)
    print("Done. All motor outputs off.")


main()
