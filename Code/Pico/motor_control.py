import time
import machine
from machine import Pin, PWM

# --- Configuration ---
# Default belt/pulley reduction between the gearbox output shaft and the joint
# (joint pulley teeth / motor pulley teeth). 1 means the joint turns exactly as
# far as the gearbox shaft. Override per joint with JointController's
# external_reduction argument if a joint's two pulleys are not the same size --
# a wrong value here scales every angle on that joint.
EXTERNAL_GEAR_REDUCTION = 1
MIN_STALL_POWER = 0.15
# No drive inside this error (deg); see the deadband note in move_to().
DEADBAND_DEG = 1.0
# The output ramps from 0 at DEADBAND_DEG to the full PID value this many
# degrees further out, instead of jumping straight to ~80%.
DEADBAND_RAMP_DEG = 0.5

# --- Stall detection ---------------------------------------------------------
# kp = 0.8 saturates the output for any error above 1.25 deg, so a joint that
# meets something it cannot move sits at 100% duty with nothing to bring it back
# down -- no current limit, no thermal cutout. Held, that cooks the motor or the
# BTS7960. This is the software backstop.
#
# The discriminator is whether the SHAFT IS TURNING, measured at the encoder:
#
#   * a jammed motor's encoder does not move, by definition;
#   * a healthy joint that is saturated is moving fast -- even a lagging one
#     covers far more than STALL_PROGRESS_DEG inside the timeout.
#
# The earlier version also accepted "the error fell by 2 deg" as progress and
# restarted its timer whenever the output left saturation. Both are wrong while
# WALKING: the gait target sweeps back and forth, so it moves TOWARD a stuck
# joint twice per cycle. Each pass made the error fall (read as progress) and
# cross zero (read as un-saturated), restarting a 1.5 s timer every ~0.4 s. A
# joint jammed mid-stride therefore never latched at all -- simulated: no STALL
# in 4 s of walking on a locked knee. Encoder movement is the only progress
# signal now, and time is ACCUMULATED: it counts up while the output is
# saturated with the shaft still, and counts back down at an EIGHTH of that
# rate while it is not. An equal-rate count-down never caught a jam that
# leaves the motor saturated less than half the stride, and a knee jammed
# near its stance angle can be saturated for as little as ~12-36% of each
# stride while walking. At an eighth, anything saturated more than ~11% of
# the time eventually trips (system_sim.py stall). A healthy joint still never
# accumulates: whenever it is saturated it also moves STALL_PROGRESS_DEG,
# which clears the clock (no false trip in 30 s of simulated straight walking,
# arcing and spinning). BENCH CHECK: hold a knee during a walk on the stand --
# STALL then ABORTED. If it ever trips during normal walking instead, go back
# to a quarter (dt >> 2 in _update_stall).
STALL_TIMEOUT_S = 1.5
# Encoder travel that counts as "the shaft is turning". 5 deg rather than 2 so
# that belt stretch and gearbox backlash -- which let the motor wind a couple of
# degrees each way against a jammed joint -- are not mistaken for motion.
STALL_PROGRESS_DEG = 5.0
# Second, faster stall test: wanting full duty with not a single encoder count
# for this long. A dead encoder looks exactly like a jam to the
# count above, but its motor is really spinning (up to 360 deg/s on roll and
# pitch), so 1.5 s of it is well over a full turn of the joint.
STALL_NO_COUNT_S = 0.5
# Third stall test, for a joint jammed near the middle of its stride. The target
# passes it so often that it is at full duty too little for the clock above. So
# compare movement instead: the target has covered this many degrees while the
# shaft stayed inside STALL_PROGRESS_DEG. A joint that follows cannot do that: the
# target covers at most the shaft's 5 deg plus the deadband on each side, 7 deg.
# Lag adds to that for a moment, so it has to last STALL_FOLLOW_S, counted only
# while the joint is more than STALL_FOLLOW_ERR_DEG off its target.
STALL_FOLLOW_DEG = 12.0
STALL_FOLLOW_S = 0.6
STALL_FOLLOW_ERR_DEG = 2.0

# --- Runaway detection -------------------------------------------------------
# The measured angle has moved this far AGAINST the drive while the output was
# saturated the whole time. That is what a motor or encoder wired the wrong way
# round looks like (positive feedback: the joint would spin until it hits
# something), or a joint being overpowered. The stall test cannot see it, since
# the shaft is turning. Larger than the coast after a full-speed reversal.
RUNAWAY_DEG = 20.0
# Largest single step added to the stall clock, so one long gap between calls
# (drive cut, a slow pass) cannot count as a long stall.
_STALL_MAX_DT_US = 20000

# Quadrature transition table: index = (prev_state << 2) | new_state
# where state = (A << 1) | B.
#   +1 / -1  valid single-step transition
#    0       no change (both channels read the same as last time)
#    2       INVALID: both channels changed at once, which means an edge was
#            missed. Not counted as motion, but counted in enc_errors so drift
#            is visible instead of silent.
# A tuple, not a dict: the handler below runs as a HARD interrupt, where a
# tuple index is allocation-free and faster than dict.get().
_QUAD_INVALID = 2
_QUAD_TABLE = (
     0,  1, -1,  2,
    -1,  0,  2,  1,
     1,  2,  0, -1,
     2, -1,  1,  0,
)

class JointController:
    def __init__(self, rpwm_pin, lpwm_pin, en_pin, enc_a_pin, enc_b_pin, gear_ratio, ppr, reverse, initial_angle,
                 external_reduction=None):
        """
        gear_ratio: gearbox ratio of this joint's motor -- 99.5 for the 60 RPM
            5203 (roll, pitch), 188.6 for the 30 RPM 5203 (knee)
        ppr: 28 (from specs, full quadrature decoded)
        external_reduction: joint pulley teeth / motor pulley teeth for this
            joint. None uses EXTERNAL_GEAR_REDUCTION.
        """
        # --- Hardware Setup ---
        # Drive the PWM pins to 0 BEFORE enabling the bridge, so the enable
        # edge can never coincide with a stale duty left by a previous run.
        self.en = Pin(en_pin, Pin.OUT, value=0)
        self.reverse = reverse

        self.forward_pwm = PWM(Pin(rpwm_pin))
        self.backward_pwm = PWM(Pin(lpwm_pin))
        # 1 kHz. (The IBT-2 module has no optocouplers -- its inputs go through
        # a 74HC244 buffer -- so this is a choice, not a limit. If it is ever
        # raised, re-check driver heating and the current-sense filtering.)
        self.forward_pwm.freq(1000)
        self.backward_pwm.freq(1000)
        self.forward_pwm.duty_u16(0)
        self.backward_pwm.duty_u16(0)

        self.en.value(1) # Turn on the H-Bridge

        # --- Dynamic Math using your Specs ---
        if external_reduction is None:
            external_reduction = EXTERNAL_GEAR_REDUCTION
        ticks_per_joint_rev = ppr * gear_ratio * external_reduction
        self.ticks_per_degree = ticks_per_joint_rev / 360.0

        # --- Encoder Setup (full quadrature: both edges, both channels) ---
        self.enc_a = Pin(enc_a_pin, Pin.IN)
        self.enc_b = Pin(enc_b_pin, Pin.IN)
        self._last_state = (self.enc_a.value() << 1) | self.enc_b.value()
        
        # FIX 1: If hardware is reversed, our initial starting position pulses must be inverted
        raw_initial_steps = int(initial_angle * self.ticks_per_degree)
        self._steps = -raw_initial_steps if self.reverse else raw_initial_steps
        
        # Count of invalid (double-step) transitions seen by the ISR. Each one
        # is at least one lost count, so this is the drift indicator: it should
        # stay at 0. pico_main reports the total to the Pi.
        self.enc_errors = 0

        # HARD interrupts. A soft (scheduled) handler waits behind whatever the
        # main loop is doing, including a multi-millisecond garbage collection.
        # At full speed one motor makes an edge every ~0.36 ms, so several
        # arrive during one GC pause, collapse into a single late call, and the
        # table rightly rejects the resulting multi-step jump -- counts are
        # lost and the joint angle drifts with nothing to correct it. A hard
        # handler runs immediately, even mid-GC, on the condition that it never
        # allocates: everything _encoder_isr touches is a pre-existing small
        # int, tuple or attribute.
        #
        # The bound method is created ONCE here. Writing self._encoder_isr
        # inline would build a new bound-method object at each use.
        self._isr_ref = self._encoder_isr
        self.hard_irq = True
        try:
            self.enc_a.irq(trigger=Pin.IRQ_RISING | Pin.IRQ_FALLING, handler=self._isr_ref, hard=True)
            self.enc_b.irq(trigger=Pin.IRQ_RISING | Pin.IRQ_FALLING, handler=self._isr_ref, hard=True)
        except TypeError:
            # Firmware build without hard pin IRQs: fall back to the old
            # behavior rather than refusing to boot. enc_errors will then
            # climb under load, which is the signal to update MicroPython.
            self.hard_irq = False
            self.enc_a.irq(trigger=Pin.IRQ_RISING | Pin.IRQ_FALLING, handler=self._isr_ref)
            self.enc_b.irq(trigger=Pin.IRQ_RISING | Pin.IRQ_FALLING, handler=self._isr_ref)

        # --- PID Tuning for goBILDA ---
        self.kp = 0.8
        self.ki = 0.02

        # kd is 0 because the encoder cannot support a useful derivative here.
        # Resolution is 28*99.5/360 = 7.74 ticks/deg, i.e. 0.129 deg. At the ~2ms
        # loop rate a SINGLE tick reads as 64.6 deg/s, so the old kd=0.05 turned
        # one count of quantisation into 3.23 of output -- past full duty on its
        # own. Measured effect of removing it: direction reversals fall from
        # ~260/s to ~12/s, time at full duty from 58% to 20%, and tracking error
        # improves as well. Reinstate only with a filtered derivative.
        self.kd = 0.0
        # Largest duty this joint may use, 0..1 (pico_main: less until homed).
        self.max_power = 1.0

        # Keeps the I term alone from saturating the +/-1.0 output range.
        self.integral_limit = 1.0 / self.ki

        self.prev_error = None
        self.integral = 0
        self.last_time = time.ticks_us()

        # Stall latch. Set by move_to() when the output has been saturated for
        # STALL_TIMEOUT_S with the shaft not turning; pico_main polls it and
        # raises the existing ABORTED/recovery path. Cleared only by
        # clear_stall() or zero_at(), so it cannot silently un-latch.
        self.stalled = False
        # Microseconds of "saturated with the shaft still" accumulated so far.
        self._stall_us = 0
        self._stall_last = time.ticks_us()
        # Encoder count at the last point the shaft was seen to have moved.
        self._stall_steps = self._steps
        # Microseconds at full duty without one encoder count (STALL_NO_COUNT_S).
        self._still_us = 0
        self._still_steps = self._steps
        # Range of the target and of the shaft since the shaft last covered
        # STALL_PROGRESS_DEG, and how long the target has been out of its reach.
        self._follow = None
        self._follow_us = 0
        # Runaway latch (RUNAWAY_DEG). Its angle cannot be trusted afterwards, so
        # only zero_at() -- homing the leg again -- clears it.
        self.runaway = False
        self._run_dir = 0
        self._run_ref = 0.0
        # Encoder movement that counts as "the shaft is turning", in ticks.
        self._stall_move_ticks = max(1, int(STALL_PROGRESS_DEG * self.ticks_per_degree))

    def reset_pid(self):
        """Drop accumulated PID state and restart the dt clock.

        Call whenever drive has been cut for an unknown length of time (Stop, an
        abort latch) before driving again: otherwise the next move_to() sees a dt
        covering the whole idle period and dumps error*dt straight into the
        integrator, saturating it in a single call.
        """
        self.integral = 0
        self.prev_error = None
        self.last_time = time.ticks_us()
        self._follow = None

    def clear_stall(self):
        self.stalled = False
        self._stall_us = 0
        self._stall_last = time.ticks_us()
        self._stall_steps = self._steps
        self._still_us = 0
        self._still_steps = self._steps
        self._follow = None
        self._run_dir = 0

    def _update_runaway(self, current, direction):
        """Latch self.runaway when the joint has gone RUNAWAY_DEG the wrong way
        against a saturated output. direction: +1 / -1 while the output is
        saturated that way, 0 while it is not."""
        if direction == 0 or direction != self._run_dir:
            self._run_dir = direction
            self._run_ref = current
            return
        travel = (current - self._run_ref) * direction
        if travel > 0:
            self._run_ref = current         # going the right way: move the mark
        elif travel <= -RUNAWAY_DEG:
            self.runaway = True

    def _update_follow(self, dt, target, current):
        """Latch self.stalled when the target moves and the shaft does not
        (STALL_FOLLOW_*). dt in microseconds."""
        w = self._follow        # [target min, target max, shaft min, shaft max]
        if w is not None:
            if current < w[2]:
                w[2] = current
            elif current > w[3]:
                w[3] = current
        if w is None or w[3] - w[2] >= STALL_PROGRESS_DEG:
            self._follow = [target, target, current, current]
            self._follow_us = 0
            return
        if target < w[0]:
            w[0] = target
        elif target > w[1]:
            w[1] = target
        if w[1] - w[0] >= STALL_FOLLOW_DEG and abs(target - current) >= STALL_FOLLOW_ERR_DEG:
            self._follow_us += dt
            if self._follow_us >= STALL_FOLLOW_S * 1000000:
                self.stalled = True

    def _update_stall(self, now, target, current, saturated):
        """Latch self.stalled when the output has been pinned with the shaft still.

        See the STALL_* notes at the top of the file. In short:

          * encoder moved STALL_PROGRESS_DEG since the last reference -> the
            shaft is turning, clear the clock and take a new reference;
          * otherwise, saturated  -> the clock counts up;
          * otherwise             -> the clock counts down at an eighth of
                                     the rate (not below zero).

        A jam trips after STALL_TIMEOUT_S of net saturated time. A healthy joint
        cannot: whenever it is saturated it is also moving, which clears the
        clock long before the timeout. _update_follow() catches the jams that
        saturate the output too rarely for this.
        """
        error = target - current
        dt = time.ticks_diff(now, self._stall_last)
        self._stall_last = now
        if dt < 0:
            dt = 0
        elif dt > _STALL_MAX_DT_US:
            dt = _STALL_MAX_DT_US
        self._update_follow(dt, target, current)

        steps = self._steps
        if saturated and steps == self._still_steps:
            self._still_us += dt
            if self._still_us >= STALL_NO_COUNT_S * 1000000:
                self.stalled = True
                return
        else:
            self._still_us = 0
            self._still_steps = steps

        if abs(steps - self._stall_steps) >= self._stall_move_ticks:
            self._stall_steps = steps
            self._stall_us = 0
            return

        if saturated and abs(error) >= 1.0:
            self._stall_us += dt
            if self._stall_us >= STALL_TIMEOUT_S * 1000000:
                self.stalled = True
        elif self._stall_us > 0:
            self._stall_us -= dt >> 3      # an eighth of the fill rate
            if self._stall_us < 0:
                self._stall_us = 0

    def _encoder_isr(self, pin):
        # Full quadrature decode: sample both channels, look up direction
        # from the state transition table for 4x resolution.
        # HARD IRQ CONTEXT: no allocation allowed in here. No floats, no
        # strings, no prints, no new objects.
        new_state = (self.enc_a.value() << 1) | self.enc_b.value()
        delta = _QUAD_TABLE[(self._last_state << 2) | new_state]
        if delta == _QUAD_INVALID:
            self.enc_errors += 1
        else:
            self._steps += delta
        self._last_state = new_state

    def all_off(self, coast=False):
        """Zero both PWMs. For the firmware's exit path (an unhandled
        exception, Ctrl-C), where nothing will be running the PID any more.

        EN is left HIGH by default: with both inputs low the BTS7960 turns on
        both low-side switches, which shorts the motor and brakes it, so a
        loaded leg sags slowly instead of dropping. coast=True also pulls EN
        low, which makes both half-bridges high-impedance (free-wheeling).
        """
        try:
            self.forward_pwm.duty_u16(0)
            self.backward_pwm.duty_u16(0)
        finally:
            if coast:
                self.en.value(0)

    def zero_at(self, angle_deg):
        """Redefines the leg's CURRENT physical position as angle_deg, without
        moving it -- used for manual homing once the leg has been placed by hand.
        Same formula as the initial_angle setup in __init__, just callable after
        boot instead of only at construction. Also clears PID state so the next
        move_to() doesn't see a stale integral/derivative from before the jump.
        """
        raw_steps = int(angle_deg * self.ticks_per_degree)
        new_steps = -raw_steps if self.reverse else raw_steps
        # The encoder ISR does a read-modify-write on _steps. Mask interrupts
        # for the one assignment so an edge cannot land between the ISR's read
        # and its write and resurrect the old count.
        irq_state = machine.disable_irq()
        self._steps = new_steps
        machine.enable_irq(irq_state)
        self.integral = 0
        self.prev_error = None
        self.runaway = False
        self.clear_stall()

    @property
    def current_angle(self):
        """Returns the actual angle of the leg joint in degrees, accounting for reversal."""
        raw_angle = self._steps / self.ticks_per_degree
        
        # FIX 2: If reversed, flip the visual angle representation back 
        # so your central logic always views it in standardized terms
        if self.reverse:
            return -raw_angle
        return raw_angle

    def move_to(self, target_angle):
        """
        Calculates PID and drives the motor. 
        """
        # Rejects NaN/inf as well as out-of-range values: a non-finite target
        # would survive the clamp below as full duty, because min()/max()
        # return the bound when the comparison against NaN is False.
        #
        # Coast rather than return: leaving the previous duty applied means a
        # single bad target latches whatever the motor was last doing until a
        # good one arrives, which on a saturated PID is full duty into a stop.
        # last_time is advanced too, so the next good call sees a normal dt
        # instead of one inflated by however long the bad targets lasted --
        # which would otherwise dump a large error*dt straight into the
        # integrator.
        if not (-360.0 <= target_angle <= 360.0):
            self.forward_pwm.duty_u16(0)
            self.backward_pwm.duty_u16(0)
            self.integral = 0
            self.prev_error = None
            self.last_time = time.ticks_us()
            return

        # Latched stall or runaway: hold both PWMs at zero. pico_main sees self.stalled and
        # raises ABORTED, which cuts drive to the whole leg and asks the Pi for a
        # recovery path; until something calls clear_stall() this joint is dead
        # rather than grinding at full duty.
        if self.stalled or self.runaway:
            self.forward_pwm.duty_u16(0)
            self.backward_pwm.duty_u16(0)
            self.last_time = time.ticks_us()
            return

        now = time.ticks_us()
        dt = (time.ticks_diff(now, self.last_time)) / 1000000.0
        if dt <= 0:
            return

        # 1. Calculate Error (using the standardized target and standardized current_angle)
        current = self.current_angle
        error = target_angle - current

        # 2. PID Terms
        lim = self.integral_limit
        self.integral = max(-lim, min(lim, self.integral + (error * dt))) # Anti-windup
        
        if self.prev_error is None:
            derivative = 0
        else:
            derivative = (error - self.prev_error) / dt
        
        # 3. Calculate Output (-1.0 to 1.0)
        output = (self.kp * error) + (self.ki * self.integral) + (self.kd * derivative)
        
        # 4. Deadband, stiction floor, and a ramp out of the deadband.
        #
        # kp alone is 0.8 at the 1 deg deadband edge, so the output used to jump
        # from 0 to 80% the instant the error crossed it. Under a steady load (a
        # standing knee) that is a limit cycle: the joint sags to the edge, gets
        # an 80% kick, lands back inside the deadband, drive cuts, it sags again
        # -- simulated at ~36 on/off cycles a second on every loaded knee
        # (system_sim.py hold). The output now ramps from 0 at the edge to the
        # full value DEADBAND_RAMP_DEG further out, so it settles at a steady
        # duty that holds the load (~1.1 deg of sag standing, simulated).
        # Walking tracking is unchanged (rms within 0.1 deg) and time at full
        # duty falls from 11% to 9% (measured on the 24-step gait).
        if abs(error) < DEADBAND_DEG:
            output = 0
            self.integral = 0
        else:
            if abs(output) < MIN_STALL_POWER:
                # Fall back to the error's sign when the PID terms cancel exactly.
                direction = output if output != 0 else error
                output = MIN_STALL_POWER if direction > 0 else -MIN_STALL_POWER
            ramp = (abs(error) - DEADBAND_DEG) / DEADBAND_RAMP_DEG
            if ramp < 1.0:
                output *= ramp

        # 5. Clamp power output
        pwr = max(-self.max_power, min(self.max_power, output))

        # Saturation is measured on the PRE-clamp output, so this asks "the PID
        # wanted more than full duty", not "the duty happens to be 1.0".
        saturated = abs(output) >= 1.0
        self._update_stall(now, target_angle, current, saturated)
        self._update_runaway(current, (1 if output > 0 else -1) if saturated else 0)
        if self.stalled or self.runaway:
            self.forward_pwm.duty_u16(0)
            self.backward_pwm.duty_u16(0)
            self.prev_error = error
            self.last_time = now
            return

        # FIX 3: If hardware is reversed, invert the physical driving power polarity
        if self.reverse:
            pwr = -pwr

        # Convert to 16-bit integer for MicroPython PWM duty cycle (0-65535)
        duty = int(abs(pwr) * 65535)
        
        # 6. Drive H-Bridge 
        if pwr > 0:
            self.backward_pwm.duty_u16(0)
            self.forward_pwm.duty_u16(duty)
        elif pwr < 0:
            self.forward_pwm.duty_u16(0)
            self.backward_pwm.duty_u16(duty)
        else:
            self.forward_pwm.duty_u16(0)
            self.backward_pwm.duty_u16(0)
            
        self.prev_error = error
        self.last_time = now