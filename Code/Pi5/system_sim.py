#!/usr/bin/env python3
"""
system_sim.py -- APEX software-in-the-loop (SIL) simulator.

Runs the REAL code, not a re-implementation of it:

  * four copies of Code/Pico/pico_main.py (and motor_control, mcp3208,
    current_sense, contact_detect), one per leg, each with its own LEG_ID;
  * the REAL Pi controller, pi5_main.PiQuadrupedController, including its
    serial worker thread, ramps, recovery path and leg identification;
  * a port of the parts of pi5_main.main()'s control loop that talk to the legs
    (steering re-send, HOMED / ABORTED / CUR handling) -- main() itself is one
    long function and cannot be called piecewise.

against simulated hardware on a shared virtual clock:

  * 115200-baud UART links with real byte timing, including tcflush() dropping
    bytes that have not left the kernel buffer yet;
  * a BTS7960 + goBILDA 5203 model per joint (linear DC motor, friction, a
    crude knee load while the foot is on the ground);
  * quadrature encoders that drive the firmware's OWN interrupt handler, in
    either ideal (hard IRQ) or MicroPython soft-IRQ mode with garbage-collector
    pauses and the scheduler's 4-deep queue;
  * an MCP3208 that decodes the firmware's real SPI frames, returning IS-pin
    current that is only present while the high side conducts (so the 1 kHz
    PWM chopping the firmware has to smooth is there too).

The motor/load model is deliberately crude. Trust it for protocol, timing,
phase, state-machine and safety-logic behavior; treat absolute tracking error
and currents as indicative only.

    python system_sim.py gait           # sub-tick gait stability (no threads, fast)
    python system_sim.py walk           # home -> stand -> go -> straight -> turn -> stand
    python system_sim.py stand-twice    # STAND pressed while already standing
    python system_sim.py stop-stand     # STOP, legs sag, then STAND
    python system_sim.py pi-dies        # pi5_main shuts down mid-walk
    python system_sim.py go-after-hold  # GO while the commanded stride is 0
    python system_sim.py stall          # one knee jams, walking and standing
    python system_sim.py pico-reset     # a Pico browns out mid-walk
    python system_sim.py home-while-walking
    python system_sim.py encoder-gc     # soft-IRQ encoder counting with GC pauses
    python system_sim.py all

Only the standard library is needed. Runs on a PC; nothing touches hardware.
"""

import argparse
import builtins
import math
import os
import random
import re
import struct
import sys
import threading
import time as _real_time
import types

HERE = os.path.dirname(os.path.abspath(__file__))
PICO_DIR = os.path.normpath(os.path.join(HERE, '..', 'Pico'))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

import inverse_kinematics.ik_and_gait as G  # noqa: E402

IK = G.InverseKinematics()

# =============================================================================
# Hardware model constants (assumptions -- edit to match measurements)
# =============================================================================
ENC_CPR = 28                 # goBILDA 5203 encoder counts per motor rev (x4 decoded)
STALL_AMPS = 9.2             # goBILDA 5203 stall current at 12 V
TAU_MECH_S = 0.025           # motor + gearbox mechanical time constant
FRICTION = 0.08              # static/coulomb friction, fraction of stall torque
KNEE_LOAD_3_LEGS = 0.30      # knee load per planted leg with three down, fraction of stall
GROUND_Z = G_STAND = 36.0    # body held at the nominal stand height (cm, z down)
CONTACT_EPS_CM = 0.6         # a foot within this of the ground counts as planted
PACK_V = 12.2
K_ILIS = 8500

# Pin map. PWM / EN / encoder pins match pico_main.py and CAD/PCB V1.fsch.
# The ADC channels are what the PCB ACTUALLY wires (traced from the schematic:
# CH0/1 = knee driver IS, CH4/5 = roll), which is NOT what pico_main.py's
# CurrentSense(channels=...) assumes (roll 0/1, knee 4/5).
JOINTS = (
    # name, rpwm, lpwm, en, enc_a, enc_b, gear, free_dps, adc (R_IS, L_IS)
    ('roll', 3, 2, 6, 4, 5, 99.5, 360.0, (4, 5)),
    ('pitch', 11, 10, 7, 8, 9, 99.5, 360.0, (2, 3)),
    ('knee', 15, 14, 22, 12, 13, 188.6, 180.0, (0, 1)),
)
VBAT_LEGS = (0, 2)           # which Picos' MCP3208 CH6 carries the pack divider

QUAD_SEQ = (0, 1, 3, 2)      # (A<<1)|B for increasing count, matching _QUAD_TABLE


class SimStopped(BaseException):
    """Raised inside every simulated thread when the run ends."""


# =============================================================================
# Virtual clock
# =============================================================================

class VClock:
    """Discrete-time clock shared by every simulated thread.

    A participating thread calls sleep(); time only advances once every live
    participant is asleep, so code runs in zero virtual time and waits cost
    exactly what they ask for. Hooks run on the driver thread, between
    quanta, while every participant is parked -- that is where the physics and
    the encoder interrupts happen.
    """

    def __init__(self, quantum=0.00025):
        self.now = 0.0
        self.q = quantum
        self._lock = threading.Lock()
        self._changed = threading.Condition(self._lock)
        self._threads = {}       # ident -> Thread
        self._wake = {}          # ident -> wake time, while asleep
        self._events = {}        # ident -> Event
        self.hooks = []          # fn(now, dt)
        self.stopped = False
        self._driver = None
        self._target = 0.0
        self._idle = threading.Condition(self._lock)

    def sleep(self, dt):
        me = threading.current_thread()
        ident = me.ident
        with self._lock:
            if self.stopped:
                raise SimStopped()
            self._threads[ident] = me
            ev = self._events.get(ident)
            if ev is None:
                ev = self._events[ident] = threading.Event()
            ev.clear()
            self._wake[ident] = self.now + max(dt, self.q * 0.5)
            self._changed.notify_all()
        ev.wait()
        if self.stopped:
            raise SimStopped()

    def time(self):
        return self.now

    def _all_asleep(self):
        dead = [i for i, t in self._threads.items() if not t.is_alive()]
        for i in dead:
            self._threads.pop(i, None)
            self._wake.pop(i, None)
        return all(i in self._wake for i in self._threads)

    def _drive(self):
        with self._lock:
            while not self.stopped:
                t0 = _real_time.monotonic()
                while not self._all_asleep() and not self.stopped:
                    self._changed.wait(timeout=0.25)
                    if _real_time.monotonic() - t0 > 3.0:
                        busy = [t.name for i, t in self._threads.items() if i not in self._wake]
                        print(f"[sim] warning: {busy} not sleeping after 3 s real time; advancing")
                        break
                if self.stopped:
                    break
                if self.now >= self._target - 1e-12:
                    self._idle.notify_all()
                    self._changed.wait(timeout=0.25)
                    continue
                wake_t = min(self._wake.values()) if self._wake else self.now + self.q
                step_to = min(max(wake_t, self.now + self.q), self._target)
                while self.now < step_to - 1e-12:
                    self.now = round(self.now + self.q, 9)
                    for h in self.hooks:
                        h(self.now, self.q)
                for i, w in list(self._wake.items()):
                    if w <= self.now + 1e-12:
                        del self._wake[i]
                        self._events[i].set()
            self._idle.notify_all()

    def start(self):
        self._driver = threading.Thread(target=self._drive, name='vclock', daemon=True)
        self._driver.start()

    def run_for(self, seconds):
        """Advance virtual time from a NON-participant thread."""
        with self._lock:
            self._target = self.now + seconds
            self._changed.notify_all()
            while self.now < self._target - 1e-12 and not self.stopped:
                self._idle.wait(timeout=0.5)

    def advance_to_infinity(self):
        with self._lock:
            self._target = float('inf')
            self._changed.notify_all()

    def stop(self):
        with self._lock:
            self.stopped = True
            for ev in self._events.values():
                ev.set()
            self._changed.notify_all()
            self._idle.notify_all()


class VTimeModule(types.ModuleType):
    """Stand-in for the `time` module inside pi5_main."""

    def __init__(self, clock, epoch=1.7e9):
        super().__init__('time')
        self._c = clock
        self._epoch = epoch

    def sleep(self, s):
        self._c.sleep(s)

    def time(self):
        return self._epoch + self._c.now

    def monotonic(self):
        return 1000.0 + self._c.now

    def perf_counter(self):
        return self.monotonic()


# =============================================================================
# UART link (Pi <-> one Pico)
# =============================================================================

class Link:
    BYTE_S = 10.0 / 115200.0      # 8N1

    def __init__(self, clock):
        self.c = clock
        self.lock = threading.Lock()
        self.to_pico = []         # [start, arrive, byte], oldest first
        self.head = 0
        self.wire_free = 0.0
        self.to_pi = bytearray()
        self.open = True
        self.bytes_dropped_by_flush = 0
        # Line noise, for the link-corruption scenario: probability per byte that
        # it is flipped or lost on the wire. `clean` keeps what the Pi really sent.
        self.flip_p = 0.0
        self.drop_p = 0.0
        self.noise_rng = random.Random(7 + id(self) % 1000)
        self.clean = bytearray()
        self.record_clean = False
        self.n_flipped = 0
        self.n_dropped = 0

    # Pi side
    def pi_write(self, data):
        with self.lock:
            now = self.c.now
            if self.record_clean:
                self.clean.extend(data)
            if self.flip_p > 0.0 or self.drop_p > 0.0:
                out = bytearray()
                for b in data:
                    r = self.noise_rng.random()
                    if r < self.drop_p:
                        self.n_dropped += 1
                        continue
                    if r < self.drop_p + self.flip_p:
                        b ^= 1 << self.noise_rng.randrange(8)
                        self.n_flipped += 1
                    out.append(b)
                data = bytes(out)
            for b in data:
                start = max(now, self.wire_free)
                arrive = start + self.BYTE_S
                self.wire_free = arrive
                self.to_pico.append((start, arrive, b))
        return len(data)

    def pi_reset_output(self):
        # tcflush(TCOFLUSH): bytes still queued in the kernel are discarded.
        with self.lock:
            now = self.c.now
            n0 = len(self.to_pico)
            while len(self.to_pico) > self.head and self.to_pico[-1][0] > now:
                self.to_pico.pop()
            self.bytes_dropped_by_flush += n0 - len(self.to_pico)
            self.wire_free = self.to_pico[-1][1] if len(self.to_pico) > self.head else now

    def pi_pending_tx_s(self):
        with self.lock:
            return max(0.0, self.wire_free - self.c.now)

    # Pico side
    def pico_any(self):
        with self.lock:
            now = self.c.now
            n = 0
            i = self.head
            while i < len(self.to_pico) and self.to_pico[i][1] <= now:
                n += 1
                i += 1
            return n

    def pico_read(self, n):
        with self.lock:
            now = self.c.now
            out = bytearray()
            while len(out) < n and self.head < len(self.to_pico) and self.to_pico[self.head][1] <= now:
                out.append(self.to_pico[self.head][2])
                self.head += 1
            if self.head > 4096:
                del self.to_pico[:self.head]
                self.head = 0
            return bytes(out) if out else None

    def pico_write(self, data):
        if isinstance(data, str):
            data = data.encode()
        with self.lock:
            self.to_pi += data
        return len(data)


class FakeSerial:
    """The slice of pyserial's Serial that pi5_main uses."""

    def __init__(self, port, link, clock):
        self.port = port
        self._l = link
        self._c = clock
        self.is_open = True

    @property
    def in_waiting(self):
        with self._l.lock:
            return len(self._l.to_pi)

    def read(self, n=1):
        with self._l.lock:
            out = bytes(self._l.to_pi[:n])
            del self._l.to_pi[:n]
            return out

    def write(self, data):
        if not self.is_open:
            raise IOError('port closed')
        return self._l.pi_write(bytes(data))

    def flush(self):          # tcdrain(): block until the wire is idle
        while True:
            pending = self._l.pi_pending_tx_s()
            if pending <= 0:
                return
            self._c.sleep(pending)

    def reset_output_buffer(self):
        self._l.pi_reset_output()

    def close(self):
        self.is_open = False


# =============================================================================
# One Pico + its leg hardware
# =============================================================================

class JointSim:
    def __init__(self, hw, spec, theta0):
        (self.name, self.rpwm, self.lpwm, self.en, self.enc_a, self.enc_b,
         self.gear, self.free, self.adc) = spec
        self.hw = hw
        self.tpd = ENC_CPR * self.gear / 360.0
        self.theta = theta0          # true angle, standardized degrees
        self.theta_boot = theta0
        self.omega = 0.0
        self.qpos = 0
        self.load = 0.0              # signed, fraction of stall torque
        self.jam = False
        self.amps = 0.0              # instantaneous motor current while driven

    def drive(self):
        hw = self.hw
        if not hw.levels.get(self.en, 0):
            return 0.0, 0.0, 0.0
        f = hw.pwm.get(self.rpwm, 0) / 65535.0
        b = hw.pwm.get(self.lpwm, 0) / 65535.0
        return f - b, f, b

    def step(self, dt):
        u, _, _ = self.drive()
        if self.jam:
            self.omega = 0.0
        else:
            net = u - self.omega / self.free + self.load
            if abs(self.omega) < 0.5 and abs(u + self.load) <= FRICTION:
                self.omega = 0.0
            else:
                net -= math.copysign(FRICTION, self.omega if abs(self.omega) >= 0.5 else (u + self.load))
                self.omega += self.free * net * min(1.0, dt / TAU_MECH_S)
        self.theta += self.omega * dt
        along = self.omega if u >= 0 else -self.omega
        self.amps = max(0.0, STALL_AMPS * (abs(u) - along / self.free))
        target = math.floor((self.theta - self.theta_boot) * self.tpd)
        while self.qpos != target:
            old = QUAD_SEQ[self.qpos % 4]
            self.qpos += 1 if target > self.qpos else -1
            new = QUAD_SEQ[self.qpos % 4]
            self.hw.levels[self.enc_a] = (new >> 1) & 1
            self.hw.levels[self.enc_b] = new & 1
            self.hw.edge(self.enc_a if (old ^ new) & 2 else self.enc_b)


class PicoSim:
    """Fake machine/time modules for one board, plus its leg's physics."""

    def __init__(self, sim, leg_id, link, irq_mode='hard', gc_hz=0.0, gc_ms=0.0,
                 ppm=0.0, pass_ms=1.5, touchdown=True, seed=0):
        self.sim = sim
        self.leg_id = leg_id
        self.link = link
        self.c = sim.clock
        self.levels = {}
        self.pwm = {}
        self.irq = {}
        self.pin_objs = {}
        self.irq_mode = irq_mode
        self.gc_hz = gc_hz
        self.gc_ms = gc_ms
        self.ppm = ppm
        self.pass_ms = pass_ms
        self.rng = random.Random(seed * 7919 + leg_id)
        self.pause_until = -1.0
        self.deferred = []
        self.irq_dropped = 0
        self.gc_pauses = 0
        self.killed = False
        self.log = []
        self.touchdown = touchdown
        self.joints = [JointSim(self, spec, home) for spec, home in zip(JOINTS, G.HOME_POSE)]
        self.g = None                # the firmware's globals, once running
        self.thread = None

    # --- interrupts -------------------------------------------------------
    def edge(self, pin):
        entry = self.irq.get(pin)
        if entry is None:
            return
        handler, pobj, hard = entry
        # A hard IRQ runs at once even mid-GC; only soft ones are deferred.
        if self.irq_mode == 'soft' and not hard and self.c.now < self.pause_until:
            # MicroPython soft IRQ during a GC pause: queued (4 deep, the
            # default MICROPY_SCHEDULER_DEPTH) and run afterwards, reading the
            # pin levels as they are THEN, not at the edge.
            if len(self.deferred) < 4:
                self.deferred.append((handler, pobj))
            else:
                self.irq_dropped += 1
            return
        handler(pobj)

    # --- fake MicroPython modules ----------------------------------------
    def make_machine(self):
        hw = self

        class Pin:
            IN, OUT = 0, 1
            IRQ_RISING, IRQ_FALLING = 1, 2
            PULL_UP, PULL_DOWN = 1, 2

            def __init__(self, n, mode=None, pull=None, value=None):
                self.n = n
                hw.pin_objs[n] = self
                if value is not None:
                    hw.levels[n] = int(bool(value))
                hw.levels.setdefault(n, 0)

            def value(self, v=None):
                if v is None:
                    return hw.levels.get(self.n, 0)
                hw.levels[self.n] = int(bool(v))

            __call__ = value

            def irq(self, trigger=None, handler=None, hard=False):
                hw.irq[self.n] = (handler, self, bool(hard))

        class PWM:
            def __init__(self, pin, freq=None, duty_u16=None):
                self.n = pin.n
                hw.pwm[self.n] = 0

            def freq(self, f=None):
                return 1000

            def duty_u16(self, d=None):
                if d is None:
                    return hw.pwm[self.n]
                hw.pwm[self.n] = max(0, min(65535, int(d)))

        class UART:
            def __init__(self, uid, baudrate=115200, tx=None, rx=None, rxbuf=256, **kw):
                pass

            def any(self):
                return hw.link.pico_any()

            def read(self, n=-1):
                return hw.link.pico_read(n if n and n > 0 else 1 << 16)

            def write(self, data):
                return hw.link.pico_write(data)

        class SPI:
            MSB, LSB = 0, 1

            def __init__(self, sid, baudrate=1000000, polarity=0, phase=0, bits=8,
                         firstbit=0, sck=None, mosi=None, miso=None):
                pass

            def write_readinto(self, tx, rx):
                start = (tx[0] >> 2) & 1
                sgl = (tx[0] >> 1) & 1
                ch = ((tx[0] & 1) << 2) | (tx[1] >> 6)
                raw = hw.adc_raw(ch) if (start and sgl) else 0xFFF
                rx[0] = 0
                rx[1] = (raw >> 8) & 0x0F
                rx[2] = raw & 0xFF

        class WDT:
            def __init__(self, id=0, timeout=5000):
                pass

            def feed(self):
                pass

        def reset():
            hw.sim.events.append((hw.c.now, f'Pico {hw.leg_id} called machine.reset()'))
            raise SimStopped()

        return types.SimpleNamespace(Pin=Pin, PWM=PWM, UART=UART, SPI=SPI, WDT=WDT,
                                     freq=lambda *a: 125000000, reset=reset,
                                     disable_irq=lambda: 0, enable_irq=lambda s=0: None)

    def make_time(self):
        hw = self

        def _t():
            return hw.c.now * (1.0 + hw.ppm * 1e-6)

        def sleep_ms(ms):
            hw.on_sleep(ms / 1000.0)

        return types.SimpleNamespace(
            ticks_ms=lambda: int(_t() * 1000.0),
            ticks_us=lambda: int(_t() * 1e6),
            ticks_diff=lambda a, b: a - b,
            ticks_add=lambda a, b: a + b,
            sleep_ms=sleep_ms,
            sleep_us=lambda us: hw.on_sleep(us / 1e6),
            sleep=lambda s: hw.on_sleep(s),
            time=lambda: _t(),
        )

    def on_sleep(self, s):
        if self.killed:
            raise SimStopped()
        period = s + self.pass_ms / 1000.0
        if self.gc_hz > 0 and self.rng.random() < self.gc_hz * period:
            self.gc_pauses += 1
            self.pause_until = self.c.now + self.gc_ms / 1000.0
            self.c.sleep(self.gc_ms / 1000.0)
            pending, self.deferred = self.deferred, []
            for handler, pobj in pending:
                handler(pobj)
        self.c.sleep(period)

    # --- ADC ----------------------------------------------------------------
    def adc_raw(self, ch):
        if ch == 6:
            if self.leg_id not in VBAT_LEGS:
                return self.rng.randint(0, 2)
            v = PACK_V * 0.25
            return max(0, min(4095, int(v / 3.3 * 4096) + self.rng.randint(-2, 2)))
        if ch == 7:
            return self.rng.randint(0, 4095)
        for j in self.joints:
            if ch in j.adc:
                _, f, b = j.drive()
                side_duty = f if ch == j.adc[0] else b
                on = self.rng.random() < side_duty            # random PWM phase at the sample
                i_is = (j.amps / K_ILIS) if on else 0.0
                v_node = i_is * 650.7 * (10000 / 15100)
                return max(0, min(4095, int(v_node / 3.3 * 4096) + 2 + self.rng.randint(-1, 1)))
        return 0

    # --- firmware loading --------------------------------------------------
    def _load_module(self, name, mods, bi):
        path = os.path.join(PICO_DIR, name + '.py')
        with open(path) as f:
            src = f.read()
        m = types.ModuleType(name)
        m.__dict__['__builtins__'] = bi
        exec(compile(src, path, 'exec'), m.__dict__)
        mods[name] = m
        return m

    def _builtins(self, mods):
        real_import = builtins.__import__

        def imp(name, glb=None, loc=None, fromlist=(), level=0):
            if name in mods:
                return mods[name]
            return real_import(name, glb, loc, fromlist, level)

        bi = dict(builtins.__dict__)
        bi['__import__'] = imp
        bi['print'] = lambda *a, **k: self.log.append((self.c.now, ' '.join(str(x) for x in a)))
        return bi

    def start(self):
        fake_sys = types.SimpleNamespace(
            print_exception=lambda e, *a: self.log.append((self.c.now, f'FIRMWARE EXCEPTION: {e!r}')))
        mods = {'machine': self.make_machine(), 'time': self.make_time(), 'struct': struct,
                'sys': fake_sys}
        bi = self._builtins(mods)
        for name in ('mcp3208', 'current_sense', 'contact_detect', 'touchdown_learn',
                     'motor_control'):
            self._load_module(name, mods, bi)
        path = os.path.join(PICO_DIR, 'pico_main.py')
        with open(path) as f:
            src = f.read()
        # pico_main.py reads LEG_ID and every per-board setting from a leg_config
        # module that each apex_legN UF2 puts on the Pico (see
        # Pico/leg_config.example.py). The sim plays that role: it hands the
        # firmware a leg_config module instead of patching the source text.
        cfg = types.ModuleType('leg_config')
        cfg.LEG_ID = self.leg_id
        cfg.BOOT_WINDOW_S = 0           # the 6 s Thonny window is not wanted here
        if type(self.touchdown) is float:
            # Test a threshold the firmware does not ship (e.g. the old 3.0 A).
            a = self.touchdown
            cfg.TOUCHDOWN_AMPS = {"roll": a, "pitch": a, "knee": a}
        elif not self.touchdown:
            cfg.TOUCHDOWN_AMPS = {"roll": None, "pitch": None, "knee": None}
        mods['leg_config'] = cfg
        self.g = {'__builtins__': bi, '__name__': '__main__'}
        code = compile(src, path, 'exec')

        def run():
            try:
                exec(code, self.g)
            except SimStopped:
                pass
            except Exception as e:      # firmware crash -- worth knowing
                self.log.append((self.c.now, f'FIRMWARE EXCEPTION: {e!r}'))
                self.sim.events.append((self.c.now, f'Pico {self.leg_id} firmware crashed: {e!r}'))

        self.thread = threading.Thread(target=run, name=f'pico{self.leg_id}', daemon=True)
        self.thread.start()

    # --- state the analysis reads (only while every thread is parked) -----
    def fw(self, name, default=None):
        return self.g.get(name, default) if self.g else default

    def fw_angles(self):
        out = []
        for jn in ('roll_j', 'pitch_j', 'knee_j'):
            j = self.fw(jn)
            out.append(j.current_angle if j is not None else float('nan'))
        return out


# =============================================================================
# Pi side: real controller + a port of the relevant part of main()'s loop
# =============================================================================

def install_pi_stubs(port_map):
    """Fake rclpy / std_msgs / hardware modules so pi5_main imports on a PC."""
    rclpy = types.ModuleType('rclpy')
    rclpy.init = lambda args=None: None
    rclpy.ok = lambda: True
    rclpy.shutdown = lambda: None
    node_mod = types.ModuleType('rclpy.node')

    class _Logger:
        def __init__(self, sim):
            self.sim = sim

        def _p(self, lvl, msg):
            SIM_LOG.append((CLOCK_REF[0].now if CLOCK_REF else 0.0, f'[{lvl}] {msg}'))

        def info(self, m):
            self._p('info', m)

        def warn(self, m):
            self._p('warn', m)

        warning = warn

        def error(self, m):
            self._p('ERROR', m)

    class _Pub:
        def publish(self, msg):
            pass

    class Node:
        def __init__(self, name, *a, **k):
            self._logger = _Logger(None)

        def get_logger(self):
            return self._logger

        def create_publisher(self, *a, **k):
            return _Pub()

        def create_subscription(self, *a, **k):
            return None

        def destroy_node(self):
            pass

    node_mod.Node = Node
    exe = types.ModuleType('rclpy.executors')
    exe.MultiThreadedExecutor = object
    rclpy.node = node_mod
    rclpy.executors = exe
    std = types.ModuleType('std_msgs')
    msg = types.ModuleType('std_msgs.msg')
    for n in ('Float32MultiArray', 'Float64MultiArray', 'Int32', 'Int32MultiArray', 'Bool'):
        setattr(msg, n, type(n, (), {'__init__': lambda self: setattr(self, 'data', None)}))
    std.msg = msg
    ser = types.ModuleType('serial')
    ser.Serial = lambda port, baudrate=115200, timeout=None: port_map[port]
    stubs = {'rclpy': rclpy, 'rclpy.node': node_mod, 'rclpy.executors': exe,
             'std_msgs': std, 'std_msgs.msg': msg, 'serial': ser, 'vision_obstacle': None}
    for name, attrs in (('power_monitor', ('INA219',)), ('audio', ('QuadrupedAudio',)),
                        ('webcam', ('USBWebcam',)), ('stream_server', ('RobodogStreamer',)),
                        ('navigation', ('GPSReader', 'CompassReader', 'Navigator')),
                        ('imu', ('IMU',)), ('boot_display', ('BootDisplay',))):
        m = types.ModuleType(name)
        for a in attrs:
            setattr(m, a, object)
        stubs[name] = m
    sys.modules.update(stubs)


SIM_LOG = []
CLOCK_REF = []


class Sim:
    PORTS = ('/dev/ttyAMA0', '/dev/ttyAMA2', '/dev/ttyAMA3', '/dev/ttyAMA4')
    # Deliberately NOT in leg order, so identification has to work.
    PORT_LEG = (2, 0, 3, 1)

    def __init__(self, irq_mode='hard', gc_hz=0.0, gc_ms=0.0, touchdown=True,
                 ppm=(0.0, 40.0, -35.0, 80.0), seed=1, verbose=False, hold_still=True):
        SIM_LOG.clear()
        self.use_hold_still = hold_still
        self.clock = VClock()
        CLOCK_REF[:] = [self.clock]
        self.verbose = verbose
        self.events = []
        self.td_lines = []          # (t, 'TD,...') from touchdown_learn
        self.links = {}
        self.picos = {}
        port_map = {}
        for port, leg in zip(self.PORTS, self.PORT_LEG):
            link = Link(self.clock)
            self.links[leg] = link
            port_map[port] = FakeSerial(port, link, self.clock)
            self.picos[leg] = PicoSim(self, leg, link, irq_mode=irq_mode, gc_hz=gc_hz,
                                      gc_ms=gc_ms, ppm=ppm[leg], touchdown=touchdown, seed=seed)
        install_pi_stubs(port_map)
        sys.modules.pop('pi5_main', None)
        import pi5_main
        self.P = pi5_main
        self.vtime = VTimeModule(self.clock)
        pi5_main.time = self.vtime
        self.clock.hooks.append(self._physics)
        self.clock.hooks.append(self._record)
        self.rec = []
        self._next_contact = 0.0
        self._next_rec = 0.0
        self.pi_alive = True
        self.stride_override = None     # None = 1.0 (manual); 0.0 = hold, like BLOCKED / nav pause
        self.client_alive = True        # a dashboard / app is polling (client heartbeat)
        self.ctl = None
        self.phase = ''
        # The control loop's stand-still governor (hold_still.py), when the Pi code has one.
        self.hold_gov = None
        orig_hook = threading.excepthook

        def hook(args):
            if issubclass(args.exc_type, SimStopped):
                return
            orig_hook(args)
        threading.excepthook = hook

    # --- lifecycle -----------------------------------------------------------
    def boot(self):
        self.clock.start()
        for p in self.picos.values():
            p.start()
        self.ctl = self.P.PiQuadrupedController()
        if self.use_hold_still:
            try:
                import hold_still
                self.hold_gov = hold_still.HoldStill(hold_after_s=getattr(
                    self.P, 'HOLD_STILL_AFTER_S', hold_still.HOLD_AFTER_S))
            except ImportError:
                self.hold_gov = None
        threading.Thread(target=self._pi_loop_entry, name='pi-loop', daemon=True).start()
        self.clock.advance_to_infinity()

    def shutdown(self):
        self.clock.stop()

    def note(self, msg):
        self.events.append((self.clock.now, msg))
        if self.verbose:
            print(f'  t={self.clock.now:7.3f}  {msg}')

    # --- port of pi5_main.main()'s leg-facing loop ------------------------
    def _pi_loop_entry(self):
        try:
            self._pi_loop()
        except SimStopped:
            pass

    def _pi_loop(self):
        P, c, t = self.P, self.ctl, self.vtime
        last_gait_send = 0.0
        while True:
            if not self.pi_alive:
                t.sleep(0.05)
                continue
            c = self.ctl                         # a scenario may restart the controller
            now = t.time()
            if hasattr(c, 'control_loop_t'):
                c.control_loop_t = t.monotonic()     # the heartbeat follows this
            if self.client_alive and hasattr(c, 'client_seen_t'):
                with c.serial_lock:
                    c.client_seen_t = t.monotonic()  # as stream_server's poll heartbeat
            with c.serial_lock:
                snap_target_dir = c.target_direction
                snap_last_dir = c.last_sent_direction
                snap_last_pitch = c.last_sent_pitch
                snap_last_roll = c.last_sent_roll
                snap_last_stride = c.last_sent_stride_scale
            roll_tilt = pitch_tilt = 0.0
            chosen_direction = snap_target_dir
            stride_scale = 1.0 if self.stride_override is None else self.stride_override
            if getattr(c, 'manual_hold', False) and c.current_mode == P.RobotMode.MANUAL:
                chosen_direction, stride_scale = 0, 0.0   # as main(): march in place
            if hasattr(c, 'cmd_direction'):
                with c.serial_lock:
                    c.cmd_direction = chosen_direction
                    c.cmd_stride_scale = stride_scale
            gov = self.hold_gov
            if gov is not None:
                with c.serial_lock:
                    g_standing, g_walking = c.standing, c.walking_enabled
                    g_pending = c.walk_pending is not None
                act = gov.update(now, chosen_direction, stride_scale, g_walking, g_standing, g_pending)
                if act == 'settle':
                    ok = c.request_stand()
                    gov.settled(ok, now)
                    self.note('HOLD: standing still' if ok else 'HOLD: settle refused')
                elif act == 'resume':
                    ok = c.engage_walking()
                    gov.resumed(ok, now)
                    self.note('HOLD: walking again' if ok else 'HOLD: resume refused')
            dir_delta = abs(chosen_direction - snap_last_dir) > 5
            pitch_delta = abs(pitch_tilt - snap_last_pitch) > 1.5
            roll_delta = abs(roll_tilt - snap_last_roll) > 1.5
            stride_delta = abs(stride_scale - snap_last_stride) > 0.05
            resend_due = (now - last_gait_send) >= P.MIN_GAIT_RESEND_S
            if (c.walking_enabled and resend_due and hasattr(c, 'gait_for_command')
                    and (dir_delta or pitch_delta or roll_delta or stride_delta)):
                c.send_entire_gait(c.gait_for_command(chosen_direction, stride_scale,
                                                      roll_tilt=roll_tilt, pitch_tilt=pitch_tilt))
                last_gait_send = now
                with c.serial_lock:
                    c.last_sent_direction = chosen_direction
                    c.last_sent_pitch = pitch_tilt
                    c.last_sent_roll = roll_tilt
                    c.last_sent_stride_scale = stride_scale
            elif (c.walking_enabled and resend_due
                    and (dir_delta or pitch_delta or roll_delta or stride_delta)):
                d = max(-90.0, min(90.0, float(chosen_direction)))
                spin_frac = min(1.0, abs(d) / P.YAW_FULL_SPIN_DEG)
                fwd_stride = 10.0 * stride_scale * (1.0 - spin_frac)
                yaw_deg = -P.MAX_YAW_PER_CYCLE * spin_frac * math.copysign(1.0, d)
                turn_frac = abs(yaw_deg) / P.MAX_YAW_PER_CYCLE
                body_shift_cm = (P.BODY_SHIFT_CM
                                 + (P.TURN_BODY_SHIFT_CM - P.BODY_SHIFT_CM) * turn_frac)
                new_angles = c.build_gait(fwd_stride, yaw_deg, roll_tilt=roll_tilt,
                                          pitch_tilt=pitch_tilt, body_shift_cm=body_shift_cm)
                c.send_entire_gait(new_angles)
                last_gait_send = now
                with c.serial_lock:
                    c.last_sent_direction = chosen_direction
                    c.last_sent_pitch = pitch_tilt
                    c.last_sent_roll = roll_tilt
                    c.last_sent_stride_scale = stride_scale
            for s, line in c.read_pico_lines():
                if hasattr(c, 'record_event_line'):
                    c.record_event_line(s, line)     # dashboard event log, as in main()
                if c.register_leg_announcement(s, line):
                    continue
                if c.record_motor_currents(line):
                    continue
                # Handlers that exist in some versions of pi5_main and not others.
                handled = False
                for name in ('record_pack_voltage', 'record_leg_pose', 'handle_pi_link_lost'):
                    fn = getattr(c, name, None)
                    if fn is not None and fn(line):
                        handled = True
                        break
                if handled:
                    if line.startswith('PILOST'):
                        self.note(f'{s.port}: {line}')
                    continue
                if line.startswith(('FAULT,', 'PILOST,', 'NOTHOMED,')):
                    self.note(f'{s.port}: {line}')
                    continue
                if line.startswith('HOMED,'):
                    leg = int(line.split(',')[1])
                    with c.serial_lock:
                        c.homed[leg] = True
                        if hasattr(c, 'moved_since_home'):
                            c.moved_since_home[leg] = False
                    self.note(f'{G.LEG_NAMES[leg]} homed')
                    continue
                if line.startswith(('STALL,', 'CONTACT,', 'ADCFAULT,', 'TDCAL,')):
                    self.note(f'{s.port}: {line}')
                    continue
                if line.startswith('TD,'):
                    # Self-calibrating touchdown reports (touchdown_learn.py).
                    self.td_lines.append((self.clock.now, line))
                    continue
                if line.startswith('ABORTED'):
                    self.note(f'{s.port}: {line[:60]}')
                    c.handle_recovery(line, s)
            if hasattr(c, 'check_client_link'):
                c.check_client_link()
                c.service_reidentify()
            t.sleep(0.01)

    # --- physics + recording hooks (driver thread, everything parked) ----
    def _physics(self, now, dt):
        for p in self.picos.values():
            for j in p.joints:
                j.step(dt)
        if now >= self._next_contact:
            self._next_contact = now + 0.002
            feet = {leg: self.foot_local(leg) for leg in self.picos}
            planted = [leg for leg, f in feet.items() if f[2] >= GROUND_Z - CONTACT_EPS_CM]
            n = len(planted)
            for leg, p in self.picos.items():
                knee = p.joints[2]
                knee.load = (-KNEE_LOAD_3_LEGS * 3.0 / n) if (leg in planted and n) else 0.0

    def foot_local(self, leg):
        r, pch, k = (j.theta for j in self.picos[leg].joints)
        return IK.calculate_fk(r, pch, k)

    def foot_body(self, leg):
        x, y, z = self.foot_local(leg)
        hx, hy = G.HIP_POSITIONS[leg]
        return (hx + x * G.LEG_SIGN_X[leg], hy + y * G.LEG_SIGN_Y[leg], z)

    def _record(self, now, dt):
        if now < self._next_rec:
            return
        self._next_rec = now + 0.002
        legs = {}
        for leg, p in self.picos.items():
            tgt = p.fw('current_targets') or [float('nan')] * 3
            legs[leg] = {
                'true': tuple(j.theta for j in p.joints),
                'tgt': tuple(tgt[:3]),
                'fw': tuple(p.fw_angles()),
                'idx': p.fw('current_step_index', -1),
                'buflen': len(p.fw('gait_buffer') or []),
                'cyc': bool(p.fw('cycle_buffer', False)),
                'powered': bool(p.fw('powered', True)),
                'aborted': bool(p.fw('has_aborted', False)),
                'duty': tuple(j.drive()[0] for j in p.joints),
                'foot': self.foot_body(leg),
            }
        self.rec.append((now, self.phase, legs))

    # --- scenario helpers --------------------------------------------------
    def wait(self, s):
        self.vtime.sleep(s)

    def home_all(self):
        assert self.ctl.identify_legs(timeout=5.0), 'legs not identified'
        for leg in G.LEG_ORDER:
            self.ctl.request_home_leg(leg)
        for _ in range(100):
            if all(self.ctl.homed.values()):
                self.wait_fw_confirmed()
                return
            self.wait(0.05)
        raise RuntimeError('homing never acknowledged')

    def wait_fw_confirmed(self, timeout=3.0):
        """The Pi only moves legs whose POS line has reported the expected
        firmware version; give the first POS lines time to arrive."""
        ready = getattr(self.ctl, '_legs_not_ready', None)
        if ready is None:
            return
        for _ in range(int(timeout / 0.05)):
            if not ready():
                return
            self.wait(0.05)

    def stand(self):
        ok = self.ctl.request_stand()
        self.wait((self.P.RAMP_STEPS + 2) * self.P.STEP_TICK_S)
        return ok

    def go(self, timeout=6.0):
        """Press GO and wait until the walk has actually started. (Older
        controllers blocked inside engage_walking for the ramp; newer ones
        return at once and start the walk from the serial worker.)"""
        if not self.ctl.engage_walking():
            return False
        for _ in range(int(timeout / 0.05)):
            if self.ctl.walking_enabled:
                return True
            self.wait(0.05)
        return False

    def run_scenario(self, fn, *args):
        """Run fn(self, *args) as a clock participant on its own thread."""
        out = {}

        def body():
            try:
                out['result'] = fn(self, *args)
            except SimStopped:
                pass
            except BaseException as e:
                out['error'] = e
                import traceback
                traceback.print_exc()
            finally:
                out['done'] = True
        self.boot()
        th = threading.Thread(target=body, name='scenario', daemon=True)
        th.start()
        th.join()
        self.shutdown()
        if 'error' in out:
            raise out['error']
        return out.get('result')


# =============================================================================
# Analysis
# =============================================================================

def convex_hull(pts):
    pts = sorted(set(pts))
    if len(pts) <= 2:
        return pts

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return lower[:-1] + upper[:-1]


def polygon_margin(pt, feet_xy):
    """Signed distance (cm) from pt to the support polygon; + inside."""
    if len(feet_xy) < 3:
        return -99.0
    hull = convex_hull(feet_xy)
    if len(hull) < 3:
        return -99.0
    inside = True
    dmin = float('inf')
    for i in range(len(hull)):
        a, b = hull[i], hull[(i + 1) % len(hull)]
        cr = (b[0] - a[0]) * (pt[1] - a[1]) - (b[1] - a[1]) * (pt[0] - a[0])
        if cr < 0:
            inside = False
        dx, dy = b[0] - a[0], b[1] - a[1]
        L2 = dx * dx + dy * dy
        t = max(0.0, min(1.0, ((pt[0] - a[0]) * dx + (pt[1] - a[1]) * dy) / L2))
        dmin = min(dmin, math.hypot(pt[0] - a[0] - t * dx, pt[1] - a[1] - t * dy))
    return dmin if inside else -dmin


def summarize_walk(rec, phases, tick_s=0.09):
    """Tracking, phase agreement, sub-tick stability and body acceleration."""
    rows = [r for r in rec if r[1] in phases]
    if not rows:
        return {}
    out = {}
    # tracking error, saturation
    err = {j: [] for j in range(3)}
    sat = 0
    tot = 0
    for _, _, legs in rows:
        for L in legs.values():
            if L['aborted'] or not L['powered']:
                continue
            for j in range(3):
                e = L['true'][j] - L['tgt'][j]
                if math.isfinite(e):
                    err[j].append(abs(e))
                tot += 1
                sat += abs(L['duty'][j]) > 0.98
    out['err_rms'] = [math.sqrt(sum(e * e for e in v) / len(v)) if v else 0 for v in err.values()]
    out['err_max'] = [max(v) if v else 0 for v in err.values()]
    out['sat_pct'] = 100.0 * sat / max(1, tot)
    # duty sign reversals per second per joint (chatter)
    rev = 0
    for leg in G.LEG_ORDER:
        for j in range(3):
            prev = 0
            for _, _, legs in rows:
                d = legs[leg]['duty'][j]
                s = (d > 0.05) - (d < -0.05)
                if s and prev and s != prev:
                    rev += 1
                if s:
                    prev = s
    dur = rows[-1][0] - rows[0][0]
    out['reversals_per_joint_s'] = rev / 12.0 / max(dur, 1e-9)
    # phase agreement: every leg plays the same buffer index (the Pi rotates
    # the buffers, so equal index == correct relative phase)
    mism = 0
    for _, _, legs in rows:
        idxs = {L['idx'] for L in legs.values() if L['cyc'] and L['buflen']}
        mism += len(idxs) > 1
    out['phase_mismatch_pct'] = 100.0 * mism / len(rows)
    # sub-tick stability and body acceleration
    margins = []
    neg_time = 0.0
    prev = None
    vel = []
    for t, _, legs in rows:
        planted = [leg for leg, L in legs.items() if L['foot'][2] >= GROUND_Z - CONTACT_EPS_CM]
        m = polygon_margin((0.0, 0.0), [legs[l]['foot'][:2] for l in planted])
        margins.append(m)
        if m < 0:
            neg_time += 0.002
        key = tuple(sorted(planted))
        if prev is not None and prev[1] == key and len(key) >= 3:
            cx = sum(legs[l]['foot'][0] for l in key) / len(key)
            cy = sum(legs[l]['foot'][1] for l in key) / len(key)
            px = sum(prev[2][l]['foot'][0] for l in key) / len(key)
            py = sum(prev[2][l]['foot'][1] for l in key) / len(key)
            dtt = t - prev[0]
            vel.append((t, -(cx - px) / dtt, -(cy - py) / dtt))     # body velocity, cm/s
        prev = (t, key, legs)
    out['margin_min'] = min(margins)
    out['unstable_ms_per_cycle'] = 1000.0 * neg_time / max(dur / (G.GAIT_STEPS * tick_s), 1e-9)
    # acceleration over 20 ms windows
    acc = 0.0
    win = 10
    for i in range(win, len(vel) - win):
        t0, vx0, vy0 = (sum(v[k] for v in vel[i - win:i]) / win for k in range(3))
        t1, vx1, vy1 = (sum(v[k] for v in vel[i:i + win]) / win for k in range(3))
        if t1 - t0 > 0.05:
            continue
        a = math.hypot(vx1 - vx0, vy1 - vy0) / 100.0 / (t1 - t0)
        acc = max(acc, a)
    out['peak_body_accel_g'] = acc / 9.81
    return out


# =============================================================================
# Scenarios
# =============================================================================

def _walk_body(sim, straight_s=8.0, turn_s=8.0):
    sim.phase = 'boot'
    sim.home_all()
    sim.phase = 'stand'
    assert sim.stand(), 'stand refused'
    sim.wait(1.0)
    sim.phase = 'go'
    assert sim.go(), "go refused"
    sim.phase = 'straight'
    sim.wait(straight_s)
    sim.phase = 'turn'
    with sim.ctl.serial_lock:
        sim.ctl.target_direction = 45
    sim.wait(turn_s)
    sim.phase = 'settle'
    with sim.ctl.serial_lock:
        sim.ctl.target_direction = 0
    sim.wait(2.0)
    sim.ctl.request_stand()
    sim.wait(2.0)


def scenario_walk(args):
    # Gait metrics with the touchdown abort off (it ships disabled until it is
    # calibrated, and one false trip turns the rest of the run into recovery)...
    sim = Sim(touchdown=False, verbose=args.verbose)
    sim.run_scenario(_walk_body)
    print('\n== walk: home -> stand -> go -> 8 s straight -> 8 s at +45 -> stand ==')
    if not args.no_touchdown:
        # ...then the same walk with the old uncalibrated 3.0 A threshold, to
        # show why it ships disabled.
        td = Sim(touchdown=3.0)
        td.run_scenario(_walk_body)
        trips = [(t, m) for t, m in td.events if 'CONTACT' in m]
        print(f'  touchdown abort at an uncalibrated 3.0 A on every joint: '
              + (f'{len(trips)} trip(s), first at t={trips[0][0]:.2f} s ({trips[0][1].split(": ")[-1]})'
                 if trips else 'no trips'))
        print('  (gait metrics below are from a run with the touchdown abort disabled)')
    for ph in ('straight', 'turn'):
        s = summarize_walk(sim.rec, (ph,))
        print(f'  [{ph}]')
        print(f'    tracking error rms  roll {s["err_rms"][0]:5.2f}  pitch {s["err_rms"][1]:5.2f}'
              f'  knee {s["err_rms"][2]:5.2f} deg   (max {max(s["err_max"]):.1f})')
        print(f'    time at full duty   {s["sat_pct"]:5.1f} %    duty reversals '
              f'{s["reversals_per_joint_s"]:.1f} /s per joint')
        print(f'    legs on different buffer index {s["phase_mismatch_pct"]:.1f} % of the time')
        print(f'    support margin (sub-tick, tracked feet): worst {s["margin_min"]:+.2f} cm, '
              f'COM outside support {s["unstable_ms_per_cycle"]:.0f} ms per '
              f'{G.GAIT_STEPS * 0.09:.2f} s cycle')
        print(f'    peak commanded body acceleration {s["peak_body_accel_g"]:.2f} g')
    _print_events(sim)
    return sim


def _print_events(sim, limit=25):
    ev = sim.events[:limit]
    if ev:
        print('  events:')
        for t, m in ev:
            print(f'    t={t:7.3f}  {m}')
    errs = [(t, m) for t, m in SIM_LOG if 'ERROR' in m or 'Refusing' in m]
    for t, m in errs[:10]:
        print(f'    t={t:7.3f}  pi: {m}')
    for p in sim.picos.values():
        for t, m in p.log:
            if 'EXCEPTION' in m:
                print(f'    t={t:7.3f}  pico{p.leg_id}: {m}')


def _slam_report(sim, t0, window=0.6, label=''):
    """Largest commanded joint error and foot travel just after t0.

    The error is the firmware's target minus the firmware's OWN measured angle,
    i.e. what its PID is driving. (After a reset the firmware measures from a
    different zero than the true joint angle, so target - true would report a
    frame offset as a slam.) Foot travel is real, from the physics."""
    worst_err, worst_foot = 0.0, 0.0
    base = None
    for t, _, legs in sim.rec:
        if t < t0:
            base = legs
            continue
        if t > t0 + window:
            break
        for leg, L in legs.items():
            if not L['powered'] or L['aborted']:
                continue                     # no drive, so no slam from this leg
            for j in range(3):
                e = abs(L['tgt'][j] - L['fw'][j])
                if math.isfinite(e):
                    worst_err = max(worst_err, e)
            if base is not None:
                worst_foot = max(worst_foot, math.dist(L['foot'], base[leg]['foot']))
    print(f'  {label}: worst commanded joint error {worst_err:.1f} deg, '
          f'foot moved {worst_foot:.1f} cm within {window:.1f} s')


def scenario_stand_twice(args):
    marks = {}

    def body(sim):
        sim.home_all()
        sim.stand()
        sim.wait(1.0)
        marks['t'] = sim.clock.now
        sim.ctl.request_stand()          # the dashboard leaves STAND enabled here
        sim.wait(2.0)
    sim = Sim(touchdown=False, verbose=args.verbose)
    sim.run_scenario(body)
    print('\n== stand-twice: STAND pressed while already standing (button is enabled) ==')
    _slam_report(sim, marks['t'], label='second STAND')
    return sim


def scenario_stop_stand(args):
    marks = {}

    def body(sim):
        sim.home_all()
        sim.stand()
        sim.wait(1.0)
        sim.ctl.request_stop()
        sim.wait(3.0)                    # torque off: the knees sag under load
        marks['t'] = sim.clock.now
        sim.ctl.request_stand()
        sim.wait(2.0)
    sim = Sim(touchdown=False, verbose=args.verbose)
    sim.run_scenario(body)
    print('\n== stop-stand: STOP while standing, wait 3 s, STAND again ==')
    _slam_report(sim, marks['t'], label='STAND after STOP')
    return sim


def scenario_pi_dies(args):
    print('\n== pi-dies: pi5_main stops mid-walk ==')
    for how in ('clean exit (Ctrl+C / pkill)', 'hard kill (kill -9 / crash)'):
        marks = {}

        def body(sim):
            sim.home_all()
            sim.stand()
            sim.go()
            sim.wait(3.0)
            marks['t'] = sim.clock.now
            sim.pi_alive = False
            if how.startswith('clean'):
                sim.ctl.close_hardware()     # what pi5_main's finally: block does
            else:
                sim.ctl.is_running = False   # the worker thread dies; nothing more is sent
            sim.wait(10.0)
        sim = Sim(touchdown=False, verbose=args.verbose)
        sim.run_scenario(body)
        t0 = marks['t']
        ticks = {leg: 0 for leg in G.LEG_ORDER}
        last = {}
        for t, _, legs in sim.rec:
            if t < t0 + 1.5:                 # allow the Pico-side timeout to act
                continue
            for leg, L in legs.items():
                if leg in last and L['idx'] != last[leg]:
                    ticks[leg] += 1
                last[leg] = L['idx']
        late = [r for r in sim.rec if r[0] > t0 + 1.5]
        travel = max(math.dist(late[-1][2][0]['foot'], r[2][0]['foot']) for r in late)
        print(f'  {how}: gait steps from 1.5 s to 10 s after: '
              + ', '.join(f'{G.LEG_NAMES[l]} {n}' for l, n in ticks.items())
              + f' -> {"STILL WALKING" if min(ticks.values()) > 20 else "legs stopped"}'
              f' (FL foot moved {travel:.1f} cm)')
    return None


def scenario_abort_mid_frame(args):
    """A leg aborts while the worker is part-way through writing a gait frame."""
    marks = {}

    def body(sim):
        sim.home_all()
        sim.stand()
        sim.go()
        sim.wait(3.0)
        knee = sim.picos[G.LEG_RL].joints[2]
        knee.jam = True
        with sim.ctl.serial_lock:
            sim.ctl.target_direction = 30          # forces a re-send
        # Wait until the worker has taken the frame and started writing it.
        for _ in range(400):
            sim.wait(0.0005)
            with sim.ctl.serial_lock:
                if sim.ctl.gait_update_queue is not None:
                    break
        for _ in range(400):
            sim.wait(0.0005)
            with sim.ctl.serial_lock:
                if sim.ctl.gait_update_queue is None:
                    break
        # The worker is now ~4 steps into the frame. Trip RL's stall latch and
        # hand the Pi its ABORTED exactly as the control loop would, so the
        # recovery request lands while the frame is still being written. (The
        # Pico's own ABORTED line arrives a few ms later and is handled too.)
        sim.wait(0.004)
        sim.picos[G.LEG_RL].fw('knee_j').stalled = True
        sim.wait(0.003)
        marks['t'] = sim.clock.now
        a = sim.picos[G.LEG_RL].fw_angles()
        sim.ctl.handle_recovery(f'ABORTED,{a[0]},{a[1]},{a[2]}', sim.ctl.port_by_leg[G.LEG_RL])
        sim.wait(1.5)
        knee.jam = False
    sim = Sim(touchdown=False, verbose=args.verbose)
    sim.run_scenario(body)
    print('\n== abort-mid-frame: RL aborts (jammed knee) while a gait frame is on the wire ==')
    t0 = marks['t']
    got = {}            # leg -> first buffer committed after the abort
    driving = 0.0
    prev_t = None
    steps = {leg: set() for leg in G.LEG_ORDER}
    for t, _, legs in sim.rec:
        if t < t0:
            continue
        for leg, L in legs.items():
            if leg not in got and (L['buflen'], L['cyc']) != (G.GAIT_STEPS, True) and L['buflen']:
                got[leg] = (t - t0, L['buflen'], L['cyc'])
            if t > t0 + 0.9 and L['cyc']:        # a one-shot (recovery) playing out is fine
                steps[leg].add(L['idx'])
        rl = legs[G.LEG_RL]
        if t < t0 + 0.8 and not rl['aborted'] and prev_t is not None and abs(rl['duty'][2]) > 0.98:
            driving += t - prev_t
        prev_t = t
    for leg in G.LEG_ORDER:
        g = got.get(leg)
        what = (f'{"cyclic" if g[2] else "one-shot"} {g[1]}-entry buffer at +{g[0] * 1000:.0f} ms'
                if g else 'NOTHING (recovery frame lost)')
        moving = 'STILL WALKING its gait' if len(steps[leg]) > 1 else 'not walking'
        print(f'  {G.LEG_NAMES[leg]:11s} received {what}; after 0.9 s: {moving}')
    print(f'  jammed RL knee driven at full duty with its abort latch cleared: {driving * 1000:.0f} ms')
    print(f'  Pi believes: standing={sim.ctl.standing} walking={sim.ctl.walking_enabled}')
    return sim


def hold_metrics(sim, t0, t1):
    """Chatter while holding a pose: per-joint on/off toggles and direction
    reversals per second, total |change in duty| per second, and the error."""
    rows = [(t, legs) for t, _, legs in sim.rec if t0 <= t <= t1]
    out = {}
    for j, name in enumerate(('roll', 'pitch', 'knee')):
        toggles = reversals = 0
        dduty = 0.0
        errs = []
        for leg in G.LEG_ORDER:
            prev_on = prev_sign = None
            prev_d = None
            for _, legs in rows:
                L = legs[leg]
                d = L['duty'][j]
                on = abs(d) > 0.02
                sign = (d > 0.02) - (d < -0.02)
                if prev_on is not None and on != prev_on:
                    toggles += 1
                if sign and prev_sign and sign != prev_sign:
                    reversals += 1
                if sign:
                    prev_sign = sign
                if prev_d is not None:
                    dduty += abs(d - prev_d)
                prev_on, prev_d = on, d
                e = L['tgt'][j] - L['fw'][j]
                if math.isfinite(e):
                    errs.append(abs(e))
        dur = max(1e-9, rows[-1][0] - rows[0][0]) * len(G.LEG_ORDER)
        out[name] = dict(toggles=toggles / dur, reversals=reversals / dur, dduty=dduty / dur,
                         err_mean=sum(errs) / max(1, len(errs)), err_max=max(errs or [0]))
    return out


def scenario_hold(args):
    """Standing still under load: does the PID sit quietly or limit-cycle?"""
    marks = {}

    def body(sim):
        sim.home_all()
        sim.stand()
        sim.wait(1.0)
        marks['t0'] = sim.clock.now
        sim.wait(6.0)
        marks['t1'] = sim.clock.now
    sim = Sim(touchdown=False, verbose=args.verbose)
    sim.run_scenario(body)
    print('\n== hold: standing still for 6 s, knees loaded ==')
    for name, m in hold_metrics(sim, marks['t0'], marks['t1']).items():
        print(f'  {name:5s}: drive on/off {m["toggles"]:5.1f}/s, reversals {m["reversals"]:4.1f}/s, '
              f'duty churn {m["dduty"]:5.2f}/s, error mean {m["err_mean"]:.2f} max {m["err_max"]:.2f} deg')
    return sim


def scenario_stop_during_go(args):
    """STOP pressed, or a leg aborting, while GO's ramp is still playing."""
    print('\n== stop-during-go: GO pressed, then 1 s into its ramp ... ==')
    for case in ('STOP pressed', 'RL knee stalls'):
        marks = {}

        def body(sim):
            sim.home_all()
            sim.stand()
            t_go = sim.clock.now
            # Called the way the ROS callback does it; an older controller
            # blocks here for the whole ramp, which is the bug being tested.
            sim.ctl.engage_walking()
            marks['blocked'] = sim.clock.now - t_go
            if sim.clock.now - t_go < 1.0:
                sim.wait(1.0 - (sim.clock.now - t_go))
            marks['t'] = sim.clock.now
            if case.startswith('STOP'):
                sim.ctl.request_stop()
            else:
                sim.picos[G.LEG_RL].fw('knee_j').stalled = True
            sim.wait(6.0)
        sim = Sim(touchdown=False, verbose=args.verbose)
        sim.run_scenario(body)
        t0 = marks['t']
        walked = [t for t, _, legs in sim.rec
                  if t > t0 and any(L['cyc'] and L['buflen'] == 20 and L['powered'] and not L['aborted']
                                    for L in legs.values())]
        print(f'  {case:15s}: GO call returned after {marks["blocked"]:.2f} s; '
              + (f'walk STARTED ANYWAY at +{walked[0] - t0:.2f} s' if walked else 'walk never started')
              + f'; Pi now walking={sim.ctl.walking_enabled}')
    return None


def scenario_pi_restart(args):
    """pi5_main is killed mid-walk and started again with the Picos still powered."""
    marks = {}

    def body(sim):
        sim.home_all()
        sim.stand()
        sim.go()
        sim.wait(3.0)
        sim.pi_alive = False
        sim.ctl.is_running = False           # kill -9: the old process is gone
        sim.wait(3.0)
        sim.ctl = sim.P.PiQuadrupedController()
        sim.pi_alive = True
        marks['identified'] = sim.ctl.identify_legs(timeout=5.0)
        sim.wait(0.5)
        marks['homed'] = dict(sim.ctl.homed)
        marks['t'] = sim.clock.now
        marks['stand'] = sim.ctl.request_stand()
        sim.wait(4.0)
    sim = Sim(touchdown=False, verbose=args.verbose)
    sim.run_scenario(body)
    print('\n== pi-restart: pi5_main killed mid-walk, restarted 3 s later, then STAND ==')
    print(f'  legs identified after restart: {marks["identified"]}; '
          f'homed kept: {sum(marks["homed"].values())}/4; STAND accepted: {marks["stand"]}')
    _slam_report(sim, marks['t'], window=1.0, label='STAND after restart')
    return sim


def scenario_client_drop(args):
    """The dashboard / app stops polling while the robot walks."""
    print('\n== client-drop: the dashboard / app stops reaching the robot mid-walk ==')
    for mode in ('MANUAL', 'AUTONOMOUS'):
        marks = {}

        def body(sim):
            sim.home_all()
            sim.stand()
            sim.go()
            sim.wait(2.0)
            if mode == 'AUTONOMOUS':
                with sim.ctl.serial_lock:
                    sim.ctl.current_mode = sim.P.RobotMode.AUTONOMOUS
            marks['t'] = sim.clock.now
            sim.client_alive = False
            for _ in range(200):
                sim.wait(0.05)
                if not sim.ctl.walking_enabled:
                    marks['stopped'] = sim.clock.now - marks['t']
                    break
            sim.wait(1.0)
        sim = Sim(touchdown=False, verbose=args.verbose)
        sim.run_scenario(body)
        if 'stopped' in marks:
            print(f'  {mode:10s}: walk stopped {marks["stopped"]:.2f} s after the last poll; '
                  f'standing={sim.ctl.standing}')
        else:
            print(f'  {mode:10s}: still walking 10 s after the last poll (expected for AUTONOMOUS)')
    return None


def scenario_manual_hold(args):
    """Hold-in-place while walking, then release."""
    marks = {}

    def body(sim):
        sim.home_all()
        sim.stand()
        sim.go()
        sim.wait(3.0)
        marks['walk'] = (sim.clock.now, sim.clock.now + 4.0)
        sim.wait(4.0)
        with sim.ctl.serial_lock:
            sim.ctl.manual_hold = True
        sim.wait(1.0)
        marks['hold'] = (sim.clock.now, sim.clock.now + 4.0)
        sim.wait(4.0)
        with sim.ctl.serial_lock:
            sim.ctl.manual_hold = False
        sim.wait(1.0)
        marks['free'] = (sim.clock.now, sim.clock.now + 4.0)
        sim.wait(4.0)
    sim = Sim(touchdown=False, verbose=args.verbose)
    sim.run_scenario(body)
    print('\n== manual-hold: walk, hold in place, release ==')

    def sweep(a, b):
        best = 0.0
        for leg in G.LEG_ORDER:
            ys = [L['foot'][1] for t, _, legs in sim.rec if a < t < b
                  for l2, L in legs.items() if l2 == leg and L['foot'][2] >= GROUND_Z - CONTACT_EPS_CM]
            if ys:
                best = max(best, max(ys) - min(ys))
        return best
    for k in ('walk', 'hold', 'free'):
        print(f'  {k:5s}: planted-foot fore/aft sweep {sweep(*marks[k]):5.1f} cm')
    print('  (~15 cm = full stride, ~4-5 cm = marching in place; still walking throughout:'
          f' {sim.ctl.walking_enabled})')
    return sim


def scenario_reidentify(args):
    """Re-identify legs after two boards' LEG_IDs are swapped (e.g. cables swapped)."""
    marks = {}

    def body(sim):
        sim.home_all()
        sim.stand()
        c = sim.ctl
        marks['before'] = {l: s.port for l, s in c.port_by_leg.items()}
        # Refused while walking:
        sim.go()
        marks['refused_walking'] = not c.request_reidentify()
        sim.ctl.request_stand()
        sim.wait(4.5)
        # Swap the IDs two boards announce, as if their cables had been swapped.
        a, b = sim.picos[G.LEG_FL], sim.picos[G.LEG_RR]
        a.g['LEG_ID'], b.g['LEG_ID'] = G.LEG_RR, G.LEG_FL
        marks['t'] = sim.clock.now
        marks['started'] = c.request_reidentify()
        sim.wait(0.5)
        marks['stand_refused'] = not c.request_stand()
        sim.wait(3.0)
        marks['after'] = {l: s.port for l, s in c.port_by_leg.items()}
        marks['active'] = c.reid_started is not None
    sim = Sim(touchdown=False, verbose=args.verbose)
    sim.run_scenario(body)
    print('\n== reidentify: FL and RR boards swap LEG_IDs, then Re-identify legs ==')
    print(f'  refused while walking: {marks["refused_walking"]}; started while standing: '
          f'{marks["started"]}; Stand refused during it: {marks["stand_refused"]}; '
          f'finished: {not marks["active"]}')
    for leg in G.LEG_ORDER:
        print(f'  {G.LEG_NAMES[leg]:11s} {marks["before"].get(leg)} -> {marks["after"].get(leg)}')
    _slam_report(sim, marks['t'], window=3.0, label='during re-identify')
    return sim


def scenario_pico_reset_fast(args):
    """Pico resets and a frame reaches it before the Pi has heard its first report."""
    marks = {}

    def body(sim):
        sim.home_all()
        sim.stand()
        sim.go()
        sim.wait(3.0)
        _reset_pico(sim.picos[G.LEG_FL])
        sim.note('FL Pico reset (brownout)')
        sim.wait(0.12)
        marks['t'] = sim.clock.now
        with sim.ctl.serial_lock:
            sim.ctl.target_direction = 30
        sim.wait(2.0)
    sim = Sim(touchdown=False, verbose=args.verbose)
    sim.run_scenario(body)
    print('\n== pico-reset-fast: FL Pico resets, a steering change follows 0.12 s later ==')
    print(f'  Pi believes FL homed: {sim.ctl.homed[G.LEG_FL]}, walking: {sim.ctl.walking_enabled}')
    _slam_report(sim, marks['t'], window=1.0, label='re-send just after the reset')
    _print_events(sim, limit=12)
    return sim


def scenario_go_after_hold(args):
    marks = {}

    def body(sim):
        sim.home_all()
        sim.stand()
        sim.go()
        sim.wait(2.0)
        sim.stride_override = 0.0        # avoidance BLOCKED / nav pause / no fix / route done
        sim.wait(3.0)
        sim.ctl.request_stand()          # operator presses STAND...
        sim.wait(2.0)
        sim.go()         # ...then GO, with the hold still in force
        marks['t'] = sim.clock.now
        sim.wait(6.0)
    sim = Sim(touchdown=False, verbose=args.verbose)
    sim.run_scenario(body)
    print('\n== go-after-hold: GO pressed while the control loop is commanding stride 0 ==')
    # How far does a planted foot sweep in the body frame per cycle? 0 = marching in place.
    sweep = 0.0
    for leg in G.LEG_ORDER:
        ys = [L['foot'][1] for t, _, legs in sim.rec if t > marks['t'] + 1.0
              for l2, L in legs.items() if l2 == leg and L['foot'][2] >= GROUND_Z - CONTACT_EPS_CM]
        if ys:
            sweep = max(sweep, max(ys) - min(ys))
    # Marching in place still sweeps ~5 cm (the body lean); full stride ~15 cm.
    print(f'  planted-foot fore/aft sweep after GO: {sweep:.1f} cm '
          f'({"WALKING at full stride although the loop says hold" if sweep > 10 else "marching in place, correct"}'
          f'; ~5 cm is the body lean, ~15 cm is full stride)')
    return sim


def scenario_stall(args):
    print('\n== stall: RL knee physically jammed for 6 s ==')
    # Walking: jam the knee at 8 points spread over one 1.8 s stride, because
    # whether a detector sees it depends on how much of the cycle the target
    # sits away from the jammed angle. Then one standing case.
    cases = [(True, k * 0.225) for k in range(8)] + [(False, 0.0)]
    for walking, phase_s in cases:
        marks = {}

        def body(sim):
            sim.home_all()
            sim.stand()
            if walking:
                sim.go()
                sim.wait(2.0 + phase_s)
            else:
                sim.wait(1.0)
                # A jam only matters if the joint is asked to move: lift RL a little.
                tgt = list(sim.ctl.stand_pose)
                tgt[2] += 15.0
                frame = [[list(sim.ctl.stand_pose) + [0.0] if leg != G.LEG_RL else tgt + [0.0]
                          for leg in G.LEG_ORDER] for _ in range(2)]
            knee = sim.picos[G.LEG_RL].joints[2]
            knee.jam = True
            marks['t'] = sim.clock.now
            if not walking:
                sim.ctl.send_entire_gait(frame, cycle=False)
            sim.wait(6.0)
            knee.jam = False
            sim.wait(1.0)
        sim = Sim(touchdown=False, verbose=args.verbose)
        sim.run_scenario(body)
        rows = [legs[G.LEG_RL] for t, _, legs in sim.rec if marks['t'] < t < marks['t'] + 6.0]
        sat = 100.0 * sum(abs(r['duty'][2]) > 0.98 for r in rows) / max(1, len(rows))
        hits = [t - marks['t'] for t, m in sim.events if 'STALL' in m and t > marks['t']]
        label = (f'walking, jam at +{phase_s:.2f} s' if walking else 'standing, one 15 deg move')
        print(f'  {label:26s}: knee at full duty {sat:3.0f}% of the jam -> '
              + (f'STALL after {hits[0]:.2f} s' if hits else 'NO STALL DETECTED'))
    print('  A jam the detector misses keeps the motor at full stall current for that share')
    print('  of every stride, indefinitely.')
    return None


def _reset_pico(p):
    """Brownout / watchdog reset: firmware restarts, encoders re-zero where the leg is."""
    p.killed = True
    p.c.sleep(0.01)                      # let the old firmware thread hit its next sleep and die
    p.thread.join(timeout=1.0)
    p.killed = False
    p.levels.clear()
    p.pwm.clear()
    p.irq.clear()
    for j in p.joints:
        j.theta_boot = j.theta
        j.qpos = 0
        j.omega = 0.0
    p.start()


def scenario_pico_reset(args):
    marks = {}

    def body(sim):
        sim.home_all()
        sim.stand()
        sim.go()
        sim.wait(3.0)
        _reset_pico(sim.picos[G.LEG_FL])
        sim.note('FL Pico reset (brownout)')
        sim.wait(2.0)
        marks['t'] = sim.clock.now
        with sim.ctl.serial_lock:
            sim.ctl.target_direction = 30          # any steering change re-sends the gait
        sim.wait(2.0)
    sim = Sim(touchdown=False, verbose=args.verbose)
    sim.run_scenario(body)
    print('\n== pico-reset: FL Pico resets mid-walk, then the operator steers ==')
    print(f'  Pi still believes FL homed: {sim.ctl.homed[G.LEG_FL]}, walking: {sim.ctl.walking_enabled}')
    _slam_report(sim, marks['t'], window=1.0, label='first re-send after the reset')
    return sim


def scenario_home_while_walking(args):
    marks = {}

    def body(sim):
        sim.home_all()
        sim.stand()
        sim.go()
        sim.wait(3.0)
        sim.ctl.request_home_leg(G.LEG_FR)         # Home buttons stay enabled while walking
        sim.wait(1.0)
        marks['t'] = sim.clock.now
        with sim.ctl.serial_lock:
            sim.ctl.target_direction = -30
        sim.wait(2.0)
    sim = Sim(touchdown=False, verbose=args.verbose)
    sim.run_scenario(body)
    print('\n== home-while-walking: "Home FR" pressed mid-walk, then a steering change ==')
    refused = any('Refusing to home' in m for _, m in SIM_LOG)
    print(f'  controller {"REFUSED the Home (robot is up)" if refused else "accepted the Home"}')
    _slam_report(sim, marks['t'], window=1.0, label='first re-send after the Home')
    return sim


def scenario_encoder_gc(args):
    rows = []
    for gc_ms in (1.0, 2.0, 4.0):
        def body(sim):
            sim.home_all()
            sim.stand()
            sim.go()
            sim.wait(args.seconds)
        sim = Sim(irq_mode='soft', gc_hz=args.gc_hz, gc_ms=gc_ms, touchdown=False,
                  verbose=args.verbose)
        sim.run_scenario(body)
        drift = []
        for p in sim.picos.values():
            fw = p.fw_angles()
            drift.append([fw[j] - p.joints[j].theta for j in range(3)])
        dropped = sum(p.irq_dropped for p in sim.picos.values())
        rows.append((gc_ms, drift, dropped, sum(p.gc_pauses for p in sim.picos.values())))
    print(f'\n== encoder-gc: soft-IRQ encoders, {args.gc_hz:g} GC pauses/s, '
          f'{args.seconds:g} s of walking ==')
    print('  firmware angle minus true angle after the walk (deg), per leg [roll pitch knee]:')
    for gc_ms, drift, dropped, pauses in rows:
        worst = max(abs(v) for d in drift for v in d)
        print(f'  GC {gc_ms:3.1f} ms: worst {worst:5.2f} deg   ' +
              '  '.join('[' + ' '.join(f'{v:+5.2f}' for v in d) + ']' for d in drift) +
              f'   ({pauses} pauses, {dropped} IRQs dropped)')
    print('  Ideal (hard-IRQ) counting gives 0.00 everywhere. A drifting encoder means the')
    print('  leg is no longer where homing said it was -- re-homing is the only fix.')


# --- pure kinematics: sub-tick stability of the commanded gait -------------

def gait_subtick(n=20, s=5, cmd=0.0, sub=30, stride=10.0):
    """Kinematic check of the commanded gait BETWEEN ticks (joint angles
    interpolated), for an n-tick cycle with an s-sample swing. Offsets and the
    lean profile come from ik_and_gait, so n=20, s=5 is the original layout and
    G.GAIT_STEPS / G.SWING_STEPS is the configured one."""
    d = max(-90.0, min(90.0, cmd))
    spin = min(1.0, abs(d) / 90.0)
    fwd = stride * (1.0 - spin)
    yaw = -10.0 * spin * math.copysign(1.0, d) if d else 0.0
    shift_cm = 2.0 + 2.0 * (abs(yaw) / 10.0)
    swing = s / n
    offsets = G.phase_offsets(n, s)
    paths = {}
    for leg in G.LEG_ORDER:
        paths[leg] = G.body_twist_xy_path(G.HIP_POSITIONS[leg], G.LEG_SIGN_X[leg], G.LEG_SIGN_Y[leg],
                                          num_steps=n, swing_fraction=swing, fwd_cm=fwd,
                                          yaw_rad=math.radians(yaw), center_height_z=36.0,
                                          swing_height=5.0)
    swing_steps = [i for i, st in enumerate(paths[G.LEG_FL]) if st[3]]
    prof = G.body_shift_profile(swing_steps, offsets, n, shift_cm)
    ang = {leg: G.GaitIK(IK, G.apply_body_shift(paths[leg], leg, offsets, prof, n)).get_gait_ik()
           for leg in G.LEG_ORDER}
    worst_tick, worst_sub, neg = 99.0, 99.0, 0
    peak_rate = 0.0
    for t in range(n):
        for k in range(sub):
            f = k / sub
            feet = []
            for leg in G.LEG_ORDER:
                i0 = (t + offsets[leg]) % n
                i1 = (i0 + 1) % n
                a0, a1 = ang[leg][i0], ang[leg][i1]
                jj = [a0[j] + (a1[j] - a0[j]) * f for j in range(3)]
                if k == 0:
                    peak_rate = max(peak_rate, max(abs(a1[j] - a0[j]) / (180.0 if j == 2 else 360.0)
                                                   for j in range(3)) / 0.09)
                x, y, z = IK.calculate_fk(*jj)
                hx, hy = G.HIP_POSITIONS[leg]
                if z >= 36.0 - 0.3:
                    feet.append((hx + x * G.LEG_SIGN_X[leg], hy + y * G.LEG_SIGN_Y[leg]))
            m = polygon_margin((0.0, 0.0), feet)
            if k == 0:
                worst_tick = min(worst_tick, m)
            worst_sub = min(worst_sub, m)
            neg += m < 0
    jump = max(math.dist(prof[i], prof[i - 1]) for i in range(n))
    # Friction: a lean move of D cm over T s needs a body acceleration of at
    # least 4D/T^2 (accelerate half way, brake half way). Feet on the ground
    # can supply about mu*g; 0.5 is a conservative rubber-on-outdoor figure.
    # Report the worst (time needed / time given); above 1 the body cannot keep
    # up with the commanded lean and the static margins above are optimistic.
    moves, dist_cm, ticks = [], 0.0, 0
    for i in range(n):
        step = math.dist(prof[(i + 1) % n], prof[i])
        if step > 1e-6:
            dist_cm, ticks = dist_cm + step, ticks + 1
        elif ticks:
            moves.append((dist_cm, ticks))
            dist_cm, ticks = 0.0, 0
    if ticks:
        moves.append((dist_cm, ticks))
    friction = max((2.0 * math.sqrt((dc / 100.0) / (0.5 * 9.81)) / (tk * 0.09)
                    for dc, tk in moves), default=0.0)
    return {'tick': worst_tick, 'sub': worst_sub, 'neg_ms': neg / sub * 90.0,
            'jump': jump, 'rate': peak_rate, 'cycle_s': n * 0.09, 'friction': friction,
            'speed': fwd / (1 - swing) / (n * 0.09)}


def scenario_gait(args):
    print()
    print('== gait: support margin sampled BETWEEN ticks (joint angles interpolated) ==')
    print('  quadruped_sim --report only samples at tick instants; the margin in between')
    print('  matters as much. The configured layout is ik_and_gait.GAIT_STEPS / SWING_STEPS.')
    print(f'  {"variant":36s} {"at ticks":>9s} {"sub-tick":>9s} {"COM out":>10s} {"lean step":>10s} '
          f'{"friction":>9s} {"peak rate":>10s} {"speed":>8s}')
    cfg = (G.GAIT_STEPS, G.SWING_STEPS)
    variants = [
        ('old: 20 steps, swing 5', dict(n=20, s=5)),
        ('old, +45 deg turn', dict(n=20, s=5, cmd=45)),
        ('old, spin in place', dict(n=20, s=5, cmd=90)),
        (f'NOW: {cfg[0]} steps, swing {cfg[1]}', dict(n=cfg[0], s=cfg[1])),
        ('NOW, +45 deg turn', dict(n=cfg[0], s=cfg[1], cmd=45)),
        ('NOW, spin in place', dict(n=cfg[0], s=cfg[1], cmd=90)),
    ]
    for n_opt, s_opt in ((26, 5), (24, 5)):
        if (n_opt, s_opt) != cfg:
            variants += [
                (f'option: {n_opt} steps, swing {s_opt}', dict(n=n_opt, s=s_opt)),
                (f'option: {n_opt}, +45 deg turn', dict(n=n_opt, s=s_opt, cmd=45)),
                (f'option: {n_opt}, spin in place', dict(n=n_opt, s=s_opt, cmd=90)),
            ]
    if cfg != (20, 4):
        variants.append(('option: 20 steps, swing 4 (0.20)', dict(n=20, s=4)))
    for name, kw in variants:
        r = gait_subtick(**kw)
        print(f'  {name:36s} {r["tick"]:+8.2f}  {r["sub"]:+8.2f}  {r["neg_ms"]:6.0f} ms  '
              f'{r["jump"]:7.2f} cm  {r["friction"]:8.2f}  {100 * r["rate"]:7.0f} %  {r["speed"]:5.1f} cm/s')
    print('  "COM out" = time per cycle the body center is outside the polygon of feet that')
    print('  are actually on the ground; "lean step" = largest one-tick change of the body')
    print('  lean; "friction" = time the largest lean move needs at 0.5 g of foot friction')
    print('  divided by the time it is given (above 1 the body lags the command); "peak')
    print('  rate" = worst joint rate as % of that motor\'s free speed.')


def scenario_touchdown(args):
    """Self-calibrating touchdown (touchdown_learn.py) on flat simulated
    ground: every leg must finish its warm-up, report a plant every step, and
    raise no early-contact or miss. The reports then go through
    foothold_feedback.py, which should read the ground as flat."""
    import collections
    from foothold_feedback import FootholdFeedback
    sim = Sim(touchdown=False, verbose=args.verbose)
    sim.run_scenario(lambda s: _walk_body(s, straight_s=35.0, turn_s=15.0))
    print('\n== touchdown: 35 s straight + 15 s at +45 on flat ground ==')
    cal = [m for t, m in sim.events if 'TDCAL' in m]
    print(f'  warm-up finished on {len(cal)}/4 legs')
    kinds = collections.Counter(line.split(',')[2] for t, line in sim.td_lines)
    print(f'  reports: plants {kinds.get("P", 0)}, early contacts {kinds.get("E", 0)}, '
          f'misses {kinds.get("M", 0)}  (flat ground: want 0 early contacts and misses)')
    fb = FootholdFeedback(ride_height_cm=getattr(sim.P, 'STAND_HEIGHT', 36.0),
                          logger=lambda m: None)
    for t, line in sim.td_lines:
        fb.handle_line(line, now=t)
    for leg in G.LEG_ORDER:
        print(f'  {G.LEG_NAMES[leg]:<12} ground {fb.ground_dz_cm(leg):+.2f} cm  '
              f'plant z {fb.plant_height_cm(leg):.2f} cm  (n={fb.samples(leg)})')
    _print_events(sim)
    return sim


def _clean_frames(clean, v2=True):
    """Parse every gait frame out of the bytes the Pi really sent (before line
    noise) into a set of step tuples. v2 = framed with seq/count/CRC."""
    out = set()
    if v2:
        import link_frame
    i, n = 0, len(clean)
    while i + 2 <= n:
        if clean[i] != 0xAA or clean[i + 1] != 0xAA:
            i += 1
            continue
        j = i + 2
        if v2:
            if j + 2 > n:
                break
            count = clean[j + 1]
            end = j + 2 + 16 * (count + 1)
            if end + 2 > n:
                break
            body = bytes(clean[j:end])
            crc = (clean[end] << 8) | clean[end + 1]
            if link_frame.crc16(body) == crc:
                steps = tuple(struct.unpack('<4f', body[2 + 16 * k:18 + 16 * k]) for k in range(count))
                out.add(tuple(tuple(round(v, 4) for v in st) for st in steps))
            i = end + 2
        else:
            steps = []
            while j + 16 <= n and bytes(clean[j:j + 16]) not in (b'\xff' * 16, b'\xfe' * 16):
                steps.append(struct.unpack('<4f', bytes(clean[j:j + 16])))
                j += 16
            out.add(tuple(tuple(round(v, 4) for v in st) for st in steps))
            i = j + 16
    return out


def scenario_link_corruption(args):
    """Line noise on the Pi -> Pico UART while walking. Every gait the Pico ends
    up using must be one the Pi really sent: a damaged frame has to be dropped
    whole, never run."""
    flip, drop = args.flip_p, args.drop_p
    sim = Sim(touchdown=False, verbose=args.verbose)
    v2 = hasattr(sys.modules.get('link_frame'), 'FrameBuilder')
    seen = [set() for _ in range(4)]
    legs = sorted(sim.picos)

    def snap(now, dt):
        for k, leg in enumerate(legs):
            buf = sim.picos[leg].fw('gait_buffer') or []
            if buf:
                seen[k].add(tuple(tuple(round(float(v), 4) for v in st[:4]) for st in buf))
    sim.clock.hooks.append(snap)
    for lk in sim.links.values():
        lk.record_clean = True

    def body(s):
        s.phase = 'boot'
        s.home_all()
        assert s.stand(), 'stand refused'
        s.wait(1.0)
        assert s.go(), 'go refused'
        for lk in s.links.values():
            lk.flip_p, lk.drop_p = flip, drop
        s.phase = 'straight'
        for d in (0, 30, -30, 60, 0, -45, 20, 0):      # new steering = a new gait frame each time
            with s.ctl.serial_lock:
                s.ctl.target_direction = d
            s.wait(2.0)
        for lk in s.links.values():
            lk.flip_p = lk.drop_p = 0.0
        with s.ctl.serial_lock:
            s.ctl.target_direction = 0
        s.wait(2.0)
    sim.run_scenario(body)
    print(f'\n== link-corruption: {"protocol 2 (seq+CRC)" if v2 else "old protocol (no check)"}, '
          f'flip {flip:g}/byte, drop {drop:g}/byte, 16 s walking ==')
    bad_total = 0
    for k, leg in enumerate(legs):
        lk = sim.links[leg]
        valid = _clean_frames(lk.clean, v2)
        rogue = [b for b in seen[k] if b not in valid]
        p = sim.picos[leg]
        okf, badf, gaps = p.fw('ok_frames'), p.fw('bad_frames'), p.fw('seq_gaps')
        print(f'  leg {leg}: bytes flipped {lk.n_flipped:3d}, dropped {lk.n_dropped:3d} | '
              f'frames sent {len(valid):3d} distinct | Pico ok {okf}, rejected {badf}, seq gaps {gaps} | '
              f'gaits run that the Pi never sent: {len(rogue)}')
        bad_total += len(rogue)
    print(f'  RESULT: {"PASS" if bad_total == 0 else "FAIL"}  ({bad_total} corrupted gait(s) reached a motor loop)')
    _print_events(sim)
    sim.rogue = bad_total
    return sim



def scenario_command_noise(args):
    """Stray or damaged command bytes on an idle Pi -> Pico line. A Stop or Home
    that fails its CRC (or whose CRC never arrives) must do nothing; the real,
    CRC-checked commands must still work. Needs firmware 20261221 or later."""
    sim = Sim(touchdown=False, verbose=args.verbose)
    legs = sorted(sim.picos)
    res = {}
    import link_frame as LF

    def inject(data):
        for lk in sim.links.values():
            lk.pi_write(data)

    def body(s):
        s.home_all()
        assert s.stand(), 'stand refused'
        s.wait(1.0)
        res['powered0'] = [s.picos[l].fw('powered') for l in legs]
        homed_msgs0 = sum('homed' in m for _, m in s.events)
        # 1. bare markers with the wrong or missing check bytes
        inject(b'\xAC\xAC\x00\x00')               # Stop, wrong CRC
        s.wait(0.5)
        inject(b'\xAB\xAB\x12\x34')               # Home, wrong CRC
        s.wait(0.5)
        inject(b'\xAC\xAC')                        # Stop, CRC never arrives
        s.wait(0.6)
        inject(LF.RELAX_CMD[:3] + bytes([LF.RELAX_CMD[3] ^ 1]))   # one bit off
        s.wait(0.5)
        res['powered1'] = [s.picos[l].fw('powered') for l in legs]
        res['homed_msgs'] = sum('homed' in m for _, m in s.events) - homed_msgs0
        # 2. the real Stop is still honoured
        inject(LF.RELAX_CMD)
        s.wait(0.5)
        res['powered2'] = [s.picos[l].fw('powered') for l in legs]
    sim.run_scenario(body)
    print('\n== command-noise: damaged Home / Stop bytes on an idle link ==')
    checks = [
        ('legs started powered', all(res['powered0'])),
        ('damaged Stop / Home commands changed nothing', all(res['powered1'])),
        ('no leg was re-homed by noise', res['homed_msgs'] == 0),
        ('a real Stop (marker + CRC) still works', not any(res['powered2'])),
    ]
    for name, ok in checks:
        print(f'  [{"PASS" if ok else "FAIL"}] {name}')
    print(f'  RESULT: {"PASS" if all(ok for _, ok in checks) else "FAIL"}')
    sim.checks_ok = all(ok for _, ok in checks)
    _print_events(sim)
    return sim


def scenario_hold_still(args):
    """Nothing to do for a few seconds: the robot must stand on all four feet
    (not march in place), and walk again when told to. A short pause must not
    trigger it, and a Stop during the hold must not be undone."""
    marks = {}

    def body(sim):
        sim.home_all()
        assert sim.stand(), 'stand refused'
        assert sim.go(), 'go refused'
        sim.wait(4.0)
        marks['walk'] = (sim.clock.now - 3.0, sim.clock.now)
        # 1. a 1.5 s pause is shorter than HOLD_AFTER_S: keep walking
        sim.stride_override = 0.0
        sim.wait(1.5)
        sim.stride_override = None
        sim.wait(2.0)
        marks['short_ok'] = (sim.ctl.walking_enabled, sum('standing still' in m for _, m in sim.events))
        # 2. a long hold: stand still
        with sim.ctl.serial_lock:
            sim.ctl.manual_hold = True
        t_hold = sim.clock.now
        sim.wait(8.0)
        marks['hold_t'] = t_hold
        marks['held'] = (sim.ctl.walking_enabled, sim.ctl.standing)
        marks['still'] = (sim.clock.now - 3.0, sim.clock.now)
        # 3. released: walk again
        with sim.ctl.serial_lock:
            sim.ctl.manual_hold = False
        t_rel = sim.clock.now
        sim.wait(9.0)
        marks['rel_t'] = t_rel
        marks['resumed'] = sim.ctl.walking_enabled
        marks['again'] = (sim.clock.now - 3.0, sim.clock.now)
        # 4. hold again, then Stop: the governor must not walk the robot back up
        with sim.ctl.serial_lock:
            sim.ctl.manual_hold = True
        sim.wait(6.0)
        sim.ctl.request_stop()
        with sim.ctl.serial_lock:
            sim.ctl.manual_hold = False
        sim.wait(4.0)
        marks['after_stop'] = (sim.ctl.walking_enabled, sim.ctl.standing)

    sim = Sim(touchdown=False, verbose=args.verbose)
    sim.run_scenario(body)
    print('\n== hold-still: walk, 1.5 s pause, 8 s hold, release, hold, Stop ==')

    def stats(a, b):
        sweep, lifted, move = 0.0, 0, 0.0
        for leg in G.LEG_ORDER:
            pts = [L['foot'] for t, _, legs in sim.rec if a < t < b
                   for l2, L in legs.items() if l2 == leg]
            if not pts:
                continue
            lifted += sum(1 for p in pts if p[2] < GROUND_Z - CONTACT_EPS_CM)
            move = max(move, max(p[1] for p in pts) - min(p[1] for p in pts))
            ys = [p[1] for p in pts if p[2] >= GROUND_Z - CONTACT_EPS_CM]
            if ys:
                sweep = max(sweep, max(ys) - min(ys))
        return sweep, lifted, move
    ev = [(t, m) for t, m in sim.events if m.startswith('HOLD')]
    for t, m in ev:
        print(f'  t={t:7.3f}  {m}')
    w = stats(*marks['walk'])
    h = stats(*marks['still'])
    r = stats(*marks['again'])
    print(f'  walking     : planted-foot sweep {w[0]:5.1f} cm, feet in the air {w[1]} samples')
    print(f'  held        : foot movement {h[2]:5.2f} cm, feet in the air {h[1]} samples')
    print(f'  walking again: planted-foot sweep {r[0]:5.1f} cm')
    settle_t = next((t for t, m in ev if 'standing still' in m and t > marks['hold_t']), None)
    resume_t = next((t for t, m in ev if 'walking again' in m and t > marks['rel_t']), None)
    checks = [
        ('1.5 s pause did not stop the walk', marks['short_ok'] == (True, 0)),
        ('long hold settled to standing',
         settle_t is not None and settle_t - marks['hold_t'] < 6.0
         and marks['held'] == (False, True)),
        ('standing still: every foot planted, nothing moving', h[1] == 0 and h[2] < 0.5),
        ('release resumed walking', resume_t is not None and marks['resumed'] is True),
        ('full stride again', r[0] > 10.0),
        ('Stop during a hold was not undone', marks['after_stop'] == (False, False)),
    ]
    for name, ok in checks:
        print(f'  [{"PASS" if ok else "FAIL"}] {name}')
    print(f'  RESULT: {"PASS" if all(ok for _, ok in checks) else "FAIL"}')
    sim.checks_ok = all(ok for _, ok in checks)
    _print_events(sim)
    return sim


SCENARIOS = {
    'hold-still': scenario_hold_still,
    'link-corruption': scenario_link_corruption,
    'command-noise': scenario_command_noise,
    'gait': scenario_gait,
    'touchdown': scenario_touchdown,
    'walk': scenario_walk,
    'stand-twice': scenario_stand_twice,
    'stop-stand': scenario_stop_stand,
    'pi-dies': scenario_pi_dies,
    'go-after-hold': scenario_go_after_hold,
    'stall': scenario_stall,
    'pico-reset': scenario_pico_reset,
    'pico-reset-fast': scenario_pico_reset_fast,
    'abort-mid-frame': scenario_abort_mid_frame,
    'hold': scenario_hold,
    'stop-during-go': scenario_stop_during_go,
    'pi-restart': scenario_pi_restart,
    'client-drop': scenario_client_drop,
    'manual-hold': scenario_manual_hold,
    'reidentify': scenario_reidentify,
    'home-while-walking': scenario_home_while_walking,
    'encoder-gc': scenario_encoder_gc,
}


def main():
    ap = argparse.ArgumentParser(description='APEX software-in-the-loop simulator')
    ap.add_argument('scenario', choices=list(SCENARIOS) + ['all'])
    ap.add_argument('--verbose', action='store_true', help='print events as they happen')
    ap.add_argument('--no-touchdown', action='store_true',
                    help='walk: skip the extra run with the (uncalibrated) touchdown abort on')
    ap.add_argument('--flip-p', type=float, default=1e-3, help='link-corruption: bit-flip probability per byte')
    ap.add_argument('--drop-p', type=float, default=3e-4, help='link-corruption: byte-loss probability per byte')
    ap.add_argument('--gc-hz', type=float, default=4.0, help='encoder-gc: GC pauses per second')
    ap.add_argument('--seconds', type=float, default=30.0, help='encoder-gc: walking time')
    args = ap.parse_args()
    names = list(SCENARIOS) if args.scenario == 'all' else [args.scenario]
    for n in names:
        t0 = _real_time.monotonic()
        SCENARIOS[n](args)
        print(f'  ({_real_time.monotonic() - t0:.1f} s real time)')


if __name__ == '__main__':
    main()
