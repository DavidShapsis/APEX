"""Self-calibrating touchdown detection for one leg. No hand-set thresholds.

Replaces the hand-tuned amp thresholds of contact_detect.TouchdownDetector with
bands the leg learns from its own walking. It knows nothing about motors, the
ADC or the UART: pico_main hands it a few numbers every pass and gets back an
event (or None). Runs on MicroPython and on desktop Python (for the tests).

What it learns, per gait tick (buffer index), per feature:
    a running mean and spread of each feature (motor current, tracking error)
    during NORMAL steps, for the swing ticks and the first ticks after
    touchdown. The swing profile changes a lot tick to tick -- push-off
    saturates the PID, mid-swing is light -- so one fixed threshold per joint
    cannot fit; a per-tick band can.

Events, after the warm-up:
    'E'  early contact: in swing, a feature left its learned band for hold_ms.
         The foot met something before it was meant to.
    'P'  plant: the first tick after touchdown ended normally. The joint
         angles at that moment say where the foot actually is: on flat ground
         exactly where commanded; on a bump short of it (the position loop
         cannot push the foot through the ground).
    'M'  miss: by the last tick of the touchdown window (load settled) the
         load feature (knee current) stayed BELOW its learned loaded band.
         The leg is not carrying weight, so the ground is lower than the gait
         expected.
    'R'  ready: the warm-up finished (sent once per gait layout).

Each event also says which buffer entry's commanded angles to compare against
(`ref_index`): the touchdown entry for E, the tick that just ended for P.

Only clean steps (no event) teach it, so an obstacle never becomes "normal".
It keeps adapting slowly afterwards (battery sag, temperature, wear).
"""

import math

try:
    import time
    _ticks_ms = time.ticks_ms
    _ticks_diff = time.ticks_diff
except AttributeError:                      # desktop Python, for the tests
    import time

    def _ticks_ms():
        return int(time.monotonic() * 1000)

    def _ticks_diff(a, b):
        return a - b


class TouchdownLearner:
    """features: tuple of (name, floor, two_sided).

    floor      smallest band half-width, in the feature's own units. Stops a
               very repeatable tick (tiny spread) from tripping on noise. These
               are physical sanity limits, not tuning: ~0.3 A for current,
               ~2 deg for tracking error.
    two_sided  True: a drop is as suspicious as a rise (tracking error).
               False: only a rise counts (current).

    load_feature   name of the feature that shows the leg carrying weight
                   (knee current), used for misses.
    miss_fraction  share of the touchdown window's passes that must read
                   below the loaded band to call a miss.
    """

    def __init__(self, features, load_feature="knee_i", warmup_steps=6,
                 k_sigma=4.0, hold_ms=15, miss_ticks=2, miss_fraction=0.7,
                 alpha=0.1):
        self.names = [f[0] for f in features]
        self.floors = [float(f[1]) for f in features]
        self.two_sided = [bool(f[2]) for f in features]
        self.nf = len(features)
        self.load_i = self.names.index(load_feature)
        self.warmup_steps = int(warmup_steps)
        self.k = float(k_sigma)
        self.hold_ms = int(hold_ms)
        self.miss_ticks = max(1, int(miss_ticks))
        self.miss_fraction = float(miss_fraction)
        self.alpha = float(alpha)
        self.swing = ()
        self.window = ()
        self.td_index = 0
        self.ref_index = 0
        self._pattern = None
        self.reset()

    # -- gait layout -----------------------------------------------------------

    def set_gait(self, swing_flags):
        """Call whenever a new buffer is committed. swing_flags: one bool per
        buffer entry. Same pattern -> learning carries on (a steering or IMU
        re-send). New pattern -> start learning again."""
        pattern = tuple(bool(f) for f in swing_flags)
        if pattern == self._pattern:
            return
        self._pattern = pattern
        n = len(pattern)
        if not any(pattern) or all(pattern):
            self.swing = ()
            self.window = ()
            self.reset()
            return
        # Start of the swing block: a swing entry whose predecessor is not.
        first = 0
        for i in range(n):
            if pattern[i] and not pattern[i - 1]:
                first = i
                break
        block = []
        i = first
        while pattern[i] and len(block) < n:
            block.append(i)
            i = (i + 1) % n
        self.swing = tuple(block)
        self.td_index = (block[-1] + 1) % n
        self.window = tuple((self.td_index + j) % n for j in range(self.miss_ticks))
        self.reset()

    def reset(self):
        """Forget everything learned (new gait layout)."""
        ticks = len(self.swing) + len(self.window)
        self._mean = [[0.0] * self.nf for _ in range(ticks)]
        self._var = [[0.0] * self.nf for _ in range(ticks)]
        self._refresh_halves()
        self.steps_learned = 0
        self.ready = False
        self._ready_sent = False
        self._clear_step()

    def pause(self):
        """Drop the step in progress (one-shot move, abort, Stop). Cheap to
        call every pass: it only does work when a step was in progress."""
        if self._in_step or self._last_index is not None:
            self._clear_step()

    def _clear_step(self):
        ticks = len(self.swing) + len(self.window)
        self._n = [0] * ticks
        self._s = [[0.0] * self.nf for _ in range(ticks)]
        self._ss = [[0.0] * self.nf for _ in range(ticks)]
        self._in_step = False
        self._dirty = False            # an event happened: do not learn from it
        self._over_since = [None] * self.nf
        self._low = 0                  # window passes below the loaded band
        self._win_n = 0
        self._last_index = None

    def _slot(self, index):
        """Row in the stats tables for a buffer index, or None if untracked."""
        if index in self.swing:
            return self.swing.index(index)
        if index in self.window:
            return len(self.swing) + self.window.index(index)
        return None

    def _half(self, t, f):
        return self._halves[t][f]

    def _refresh_halves(self):
        """Band half-widths, recomputed once per learned step rather than with
        a square root on every control pass."""
        k, floors = self.k, self.floors
        self._halves = [[max(k * math.sqrt(v[f]), floors[f]) for f in range(self.nf)]
                        for v in self._var]

    # -- learning ---------------------------------------------------------------

    def _commit(self):
        if self._dirty or not self._in_step:
            return
        for c in self._n:
            if c == 0:
                return                  # a tick was skipped (re-sync): partial
        warm = self.steps_learned < self.warmup_steps
        w = 1.0 / (self.steps_learned + 1) if warm else self.alpha
        for t in range(len(self._n)):
            n = self._n[t]
            mean, var = self._mean[t], self._var[t]
            for f in range(self.nf):
                m = self._s[t][f] / n
                v = self._ss[t][f] / n - m * m
                if v < 0.0:
                    v = 0.0
                if self.steps_learned == 0:
                    mean[f] = m
                    var[f] = v
                else:
                    d = m - mean[f]
                    mean[f] += w * d
                    var[f] += w * ((v + d * d * (1.0 - w)) - var[f])
        self.steps_learned += 1
        self._refresh_halves()
        if self.steps_learned >= self.warmup_steps:
            self.ready = True

    def band(self, index, feature):
        """(low, high) learned band of a feature at a buffer index, or None."""
        t = self._slot(index)
        if t is None or not self.ready:
            return None
        f = self.names.index(feature)
        h = self._half(t, f)
        return (self._mean[t][f] - h, self._mean[t][f] + h)

    def loaded_level(self):
        """Learned load-feature mean over the touchdown window (amps)."""
        w0 = len(self.swing)
        return sum(self._mean[w0 + j][self.load_i] for j in range(len(self.window))) \
            / len(self.window)

    # -- per pass ---------------------------------------------------------------

    def update(self, index, values, now_ms=None):
        """Call every pass while a cyclic gait plays. index: current buffer
        index. values: one number per feature, in the order given. Returns
        (kind, feature_name) or None, with self.ref_index set for E/P/M."""
        if not self.swing:
            return None
        now = _ticks_ms() if now_ms is None else now_ms
        event = None

        if index != self._last_index:
            prev = self._last_index
            self._last_index = index
            if prev is not None and self._in_step:
                if prev == self.window[0] and self.ready and not self._dirty:
                    # First tick on the ground ended normally: a plant.
                    self.ref_index = prev
                    event = ("P", self.names[self.load_i])
                if prev == self.window[-1]:
                    # Touchdown window over: miss check, then close the step.
                    if (self.ready and not self._dirty and self._win_n
                            and self._low >= self.miss_fraction * self._win_n):
                        self.ref_index = prev
                        event = ("M", self.names[self.load_i])
                        self._dirty = True
                    self._commit()
                    ready_now = self.ready and not self._ready_sent
                    self._clear_step()
                    self._last_index = index
                    if ready_now:
                        self._ready_sent = True
                        if event is None:
                            event = ("R", "")
            if index == self.swing[0]:
                self._clear_step()
                self._last_index = index
                self._in_step = True
            self._over_since = [None] * self.nf

        t = self._slot(index)
        if t is None or not self._in_step:
            return event

        # Accumulate for learning.
        self._n[t] += 1
        row_s, row_ss = self._s[t], self._ss[t]
        for f in range(self.nf):
            x = values[f]
            row_s[f] += x
            row_ss[f] += x * x

        if not self.ready or self._dirty:
            return event

        mean = self._mean[t]
        if t < len(self.swing):
            for f in range(self.nf):
                d = values[f] - mean[f]
                h = self._half(t, f)
                out = (d > h or d < -h) if self.two_sided[f] else d > h
                if out:
                    if self._over_since[f] is None:
                        self._over_since[f] = now
                    elif _ticks_diff(now, self._over_since[f]) >= self.hold_ms:
                        self._dirty = True
                        self.ref_index = self.td_index
                        return ("E", self.names[f])
                else:
                    self._over_since[f] = None
        elif index == self.window[-1]:
            # Misses are judged on the LAST window tick only: in the first one
            # the load is still building, which makes its band too wide.
            li = self.load_i
            self._win_n += 1
            if values[li] < mean[li] - self._half(t, li):
                self._low += 1
        return event
