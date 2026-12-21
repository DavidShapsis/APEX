"""
bench_imu_signs.py -- check the IMU roll and pitch signs on the stand.

attitude_height_offsets() levels the body on the assumption that

    tipping the chassis RIGHT SIDE DOWN reads a POSITIVE roll, and
    NOSE UP reads a POSITIVE pitch.

If either is backwards the levelling is positive feedback (see ENGINEERING_NOTES,
"the IMU roll/pitch signs are unverified"). This script asks you to do the two
tilts, watches the real IMU, and prints OK or FLIP THIS SIGN for each.

Run on the Pi with pi5_main STOPPED (both would open the IMU), robot on the stand,
legs off the ground:

    python3 bench_imu_signs.py
    python3 bench_imu_signs.py --fake      # rehearse with a made-up IMU, no hardware

Hold the chassis level and still when it asks, then tip it by hand about 15 to 25
degrees about ONE axis at a time and hold it there for two seconds.
"""

import argparse
import math
import sys
import time

MIN_TILT_DEG = 8.0        # smaller than this is not a tilt
STEADY_DEG = 2.0          # readings must stay within this for STEADY_S
STEADY_S = 1.0
CROSS_FRACTION = 0.5      # the other axis may move up to half as much


def wrap(d):
    return (d + 180.0) % 360.0 - 180.0


def judge(base, tilted, axis):
    """base, tilted: (roll, pitch) in degrees. axis: 'roll' or 'pitch'.
    Returns (verdict, text) where verdict is one of
    OK, FLIP, SWAPPED, SMALL, MIXED."""
    d_roll = wrap(tilted[0] - base[0])
    d_pitch = wrap(tilted[1] - base[1])
    main, other = (d_roll, d_pitch) if axis == "roll" else (d_pitch, d_roll)
    other_name = "pitch" if axis == "roll" else "roll"
    if abs(main) < MIN_TILT_DEG and abs(other) >= MIN_TILT_DEG:
        return ("SWAPPED",
                f"You tipped it {'right side down' if axis == 'roll' else 'nose up'} but {other_name} "
                f"moved ({other:+.1f} deg) and {axis} did not ({main:+.1f} deg). The board is "
                f"mounted on its side: roll and pitch are swapped in imu.py.")
    if abs(main) < MIN_TILT_DEG:
        return ("SMALL", f"{axis} only changed {main:+.1f} deg. Tip it further (15 to 25 deg) and try again.")
    if abs(other) > CROSS_FRACTION * abs(main):
        return ("MIXED",
                f"{axis} changed {main:+.1f} deg but {other_name} also changed {other:+.1f} deg. "
                f"Tip about one axis only, or the board is rotated about the vertical axis.")
    if main > 0:
        return ("OK", f"{axis} read {main:+.1f} deg: OK, positive as the levelling expects.")
    if axis == "roll":
        how = ("In ik_and_gait.attitude_height_offsets() change `hx * math.tan(r)` to "
               "`-hx * math.tan(r)`.")
    else:
        how = ("In ik_and_gait.attitude_height_offsets() change `- hy * math.tan(p)` to "
               "`+ hy * math.tan(p)`.")
    return ("FLIP",
            f"{axis} read {main:+.1f} deg: FLIP THIS SIGN. {how} Change it in that one place only "
            "(not also in imu.py), then run quadruped_sim.py --report.")


class FakeIMU:
    """A pretend board for rehearsing the script. mount = (roll_sign, pitch_sign)."""

    def __init__(self, mount=(1, -1)):
        self.mount = mount
        self.t0 = time.monotonic()
        self.script = [(0.0, (0.0, 0.0)), (12.0, (18.0, 0.5)), (24.0, (0.0, 0.0)),
                       (30.0, (0.5, 20.0)), (44.0, (0.0, 0.0))]

    def _true(self):
        t = (time.monotonic() - self.t0) * 4.0     # 4x speed
        cur = (0.0, 0.0)
        for ts, v in self.script:
            if t >= ts:
                cur = v
        return cur

    def update(self):
        r, p = self._true()
        self.cur = (self.mount[0] * r, self.mount[1] * p)

    def get_roll(self):
        self.update()
        return self.cur[0]

    def get_pitch(self):
        self.update()
        return self.cur[1]


def read_pair(imu):
    imu.update()
    return imu.get_roll(), imu.get_pitch()


def settle(imu, seconds, sleep=time.sleep, clock=time.monotonic, rate_hz=20.0):
    """Average (roll, pitch) over `seconds`. Raises if the IMU gives nothing."""
    end = clock() + seconds
    rs, ps = [], []
    while clock() < end:
        r, p = read_pair(imu)
        if r is not None and p is not None:
            rs.append(r)
            ps.append(p)
        sleep(1.0 / rate_hz)
    if not rs:
        raise RuntimeError("the IMU returned no readings")
    return (sum(rs) / len(rs), sum(ps) / len(ps))


def wait_for_steady_tilt(imu, base, axis, timeout=40.0, sleep=time.sleep,
                         clock=time.monotonic, rate_hz=20.0):
    """Wait until the chassis has been held at one tilt for STEADY_S; returns that
    (roll, pitch), or None if it never happened within the timeout."""
    idx = 0 if axis == "roll" else 1
    end = clock() + timeout
    window = []
    while clock() < end:
        r, p = read_pair(imu)
        now = clock()
        window.append((now, r, p))
        window = [w for w in window if now - w[0] <= STEADY_S]
        span = window[-1][0] - window[0][0]
        if span >= STEADY_S * 0.9:
            rr = [w[1] for w in window]
            pp = [w[2] for w in window]
            steady = max(rr) - min(rr) <= STEADY_DEG and max(pp) - min(pp) <= STEADY_DEG
            mean = (sum(rr) / len(rr), sum(pp) / len(pp))
            big = max(abs(wrap(mean[0] - base[0])), abs(wrap(mean[1] - base[1]))) >= MIN_TILT_DEG
            if steady and big:
                return mean
        sleep(1.0 / rate_hz)
    return None


def wait_for_level(imu, base, timeout=30.0, sleep=time.sleep, clock=time.monotonic,
                   rate_hz=20.0):
    """True once the reading is back within 3 deg of the level reading."""
    end = clock() + timeout
    while clock() < end:
        r, p = read_pair(imu)
        if abs(wrap(r - base[0])) < 3.0 and abs(wrap(p - base[1])) < 3.0:
            return True
        sleep(1.0 / rate_hz)
    return False


def run(imu, ask=input, say=print, sleep=time.sleep, clock=time.monotonic):
    """The whole check. Returns {'roll': verdict, 'pitch': verdict}."""
    results = {}
    say("Hold the chassis LEVEL and still.")
    ask("Press Enter when it is level... ")
    base = settle(imu, 2.0, sleep, clock)
    say(f"  level reading: roll {base[0]:+.1f}, pitch {base[1]:+.1f}")
    for axis, prompt in (("roll", "Tip it RIGHT SIDE DOWN about 20 degrees and HOLD it"),
                         ("pitch", "Tip it NOSE UP about 20 degrees and HOLD it")):
        say("")
        if not wait_for_level(imu, base, sleep=sleep, clock=clock):
            results[axis] = "SMALL"
            say(f"  The chassis never came back to level, so {axis} was not checked. Rerun.")
            continue
        ask(f"{prompt}. Press Enter, then tip it... ")
        tilted = wait_for_steady_tilt(imu, base, axis, sleep=sleep, clock=clock)
        if tilted is None:
            results[axis] = "SMALL"
            say(f"  No steady tilt seen for {axis} within 40 s. Tip further and hold it still, then rerun.")
            continue
        verdict, text = judge(base, tilted, axis)
        results[axis] = verdict
        say("  " + text)
    say("")
    if all(v == "OK" for v in results.values()):
        say("RESULT: both signs OK. The levelling matches the IMU.")
    else:
        say("RESULT: not finished. " + ", ".join(f"{a}: {v}" for a, v in results.items()))
        say("Fix what it says above, then run this again until both read OK.")
    return results


def main(argv=None):
    ap = argparse.ArgumentParser(description="Check the IMU roll/pitch signs on the stand.")
    ap.add_argument("--fake", action="store_true", help="use a made-up IMU (rehearsal)")
    args = ap.parse_args(argv)
    if args.fake:
        imu = FakeIMU()
        print("(rehearsal with a fake IMU whose pitch is mounted inverted; it plays its own tilts)\n")
        ask = lambda prompt: print(prompt + "[auto]")
    else:
        from imu import IMU
        imu = IMU(sda_pin=None, scl_pin=None, bus_id=0, window_size=12)   # as pi5_main
        ask = input
    try:
        res = run(imu, ask=ask)
    except KeyboardInterrupt:
        print("\nStopped.")
        return 130
    except RuntimeError as e:
        print(f"\n{e}")
        return 2
    return 0 if all(v == "OK" for v in res.values()) else 1


if __name__ == "__main__":
    sys.exit(main())
