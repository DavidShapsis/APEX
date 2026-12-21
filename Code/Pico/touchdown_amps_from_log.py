"""
touchdown_amps_from_log.py -- propose TOUCHDOWN_AMPS from two bench recordings.

Runs on a PC (plain Python, no hardware). It reads the text that pico_main prints
when CURRENT_LOG = True in leg_config.py (one line every 100 ms):

    I swing=1 roll=0.42 pitch=1.10 knee=2.35

How to record (robot on the stand, current-channel fix flashed, ONE leg at a time):

  1. In leg_config.py on that Pico set CURRENT_LOG = True, save, reset.
  2. Let the leg swing with the foot FREE IN THE AIR for about 30 s.
     Copy the Thonny shell text into air.txt.
  3. Run it again, this time pressing the foot down (a board, your hand) in the
     middle of the swing, over and over, for about 30 s. Copy into pressed.txt.
  4. python touchdown_amps_from_log.py air.txt pressed.txt

It looks only at lines with swing=1, because that is the only time the detector
is armed. For each joint it compares how high the current goes with the foot
free (the 99th percentile, so one stray spike does not decide it) against how
high it goes when the foot is pressed (the median of the per-burst peaks). A
threshold goes halfway between them, but only if the gap is wide enough to be
trusted. Otherwise that joint stays None (detector off for it) and the reason
is printed. The result is a line to paste into leg_config.py.

What it cannot know: the first 40 ms after lift-off are ignored by the detector
(blank_ms) and the log only has a sample every 100 ms, so a short push-off spike
is mostly invisible here. If early touchdowns trip right after lift-off on the
real leg, raise the threshold or lengthen blank_ms. Treat the proposal as a
starting point to confirm on the stand, not as a calibration certificate.
"""

import argparse
import math
import re
import sys

JOINTS = ("roll", "pitch", "knee")
LINE = re.compile(r"I\s+swing=(\d)\s+roll=(-?[\d.]+)\s+pitch=(-?[\d.]+)\s+knee=(-?[\d.]+)")

STALL_AMPS = 9.2          # the motor's stall current; no threshold may be near it
MIN_SAMPLES = 20          # swing samples needed per recording
MIN_BURSTS = 3            # separate swings needed in the pressed recording
MIN_GAP_AMPS = 0.6        # air peak to pressed peak must differ by at least this
MIN_GAP_RATIO = 1.25      # ...and pressed must be this many times the air peak
MARGIN_FRAC = 0.5         # where between the two the threshold goes (0.5 = halfway)


def parse(text):
    """Returns a list of (swing, {joint: amps}) in file order. Lines that are not
    log lines are ignored, so the whole Thonny shell can be pasted in."""
    out = []
    for m in LINE.finditer(text):
        out.append((int(m.group(1)),
                    {"roll": float(m.group(2)), "pitch": float(m.group(3)),
                     "knee": float(m.group(4))}))
    return out


def swing_samples(rows):
    return [vals for swing, vals in rows if swing == 1]


def bursts(rows):
    """Peak per joint for each uninterrupted run of swing=1 lines."""
    out, cur = [], None
    for swing, vals in rows:
        if swing == 1:
            if cur is None:
                cur = {j: vals[j] for j in JOINTS}
            else:
                for j in JOINTS:
                    cur[j] = max(cur[j], vals[j])
        elif cur is not None:
            out.append(cur)
            cur = None
    if cur is not None:
        out.append(cur)
    return out


def percentile(values, p):
    s = sorted(values)
    if not s:
        raise ValueError("no values")
    k = (len(s) - 1) * p / 100.0
    lo, hi = int(math.floor(k)), int(math.ceil(k))
    return s[lo] + (s[hi] - s[lo]) * (k - lo)


def propose(air_rows, pressed_rows):
    """Returns (thresholds, report). thresholds maps each joint to amps or None;
    report maps each joint to a dict of the numbers and the reason."""
    air = swing_samples(air_rows)
    pressed_b = bursts(pressed_rows)
    if len(air) < MIN_SAMPLES:
        raise ValueError(f"the air recording has only {len(air)} swing samples; "
                         f"need at least {MIN_SAMPLES} (about 2 s of swinging). "
                         "Is CURRENT_LOG on, and is the leg swinging?")
    if len(swing_samples(pressed_rows)) < MIN_SAMPLES or len(pressed_b) < MIN_BURSTS:
        raise ValueError(f"the pressed recording has {len(swing_samples(pressed_rows))} swing "
                         f"samples in {len(pressed_b)} swings; need at least {MIN_SAMPLES} "
                         f"and {MIN_BURSTS} swings, each with the foot pressed down.")
    thresholds, report = {}, {}
    for j in JOINTS:
        air_peak = percentile([v[j] for v in air], 99)
        pressed_peak = percentile([b[j] for b in pressed_b], 50)
        r = {"air_p99": air_peak, "pressed_median_peak": pressed_peak,
             "threshold": None, "reason": ""}
        gap = pressed_peak - air_peak
        if gap < MIN_GAP_AMPS or pressed_peak < MIN_GAP_RATIO * max(air_peak, 0.05):
            r["reason"] = ("pressing the foot did not raise this joint's current enough "
                           "above its normal swing; leave it off")
        else:
            t = air_peak + MARGIN_FRAC * gap
            if t > 0.7 * STALL_AMPS:
                r["reason"] = (f"the threshold would be {t:.1f} A, too close to the "
                               f"{STALL_AMPS} A stall current to trust; leave it off")
            else:
                r["threshold"] = round(t, 2)
                r["reason"] = f"halfway between {air_peak:.2f} A (free) and {pressed_peak:.2f} A (pressed)"
        thresholds[j] = r["threshold"]
        report[j] = r
    return thresholds, report


def format_line(thresholds):
    parts = ", ".join(f'"{j}": {thresholds[j] if thresholds[j] is not None else None}'
                      for j in JOINTS)
    return "TOUCHDOWN_AMPS = {" + parts + "}"


def main(argv=None):
    ap = argparse.ArgumentParser(description="Propose TOUCHDOWN_AMPS from two recordings.")
    ap.add_argument("air", help="text file recorded with the foot free in the air")
    ap.add_argument("pressed", help="text file recorded with the foot pressed down mid-swing")
    args = ap.parse_args(argv)
    try:
        with open(args.air, encoding="utf-8", errors="replace") as f:
            air = parse(f.read())
        with open(args.pressed, encoding="utf-8", errors="replace") as f:
            pressed = parse(f.read())
        th, rep = propose(air, pressed)
    except (OSError, ValueError) as e:
        print(f"Cannot propose thresholds: {e}")
        return 1
    print(f"air: {len(swing_samples(air))} swing samples;  "
          f"pressed: {len(swing_samples(pressed))} swing samples in {len(bursts(pressed))} swings\n")
    for j in JOINTS:
        r = rep[j]
        mark = f"{r['threshold']:.2f} A" if r["threshold"] is not None else "off"
        print(f"  {j:<6} free p99 {r['air_p99']:5.2f} A   pressed {r['pressed_median_peak']:5.2f} A"
              f"   -> {mark:<8} {r['reason']}")
    print("\nPaste into leg_config.py on this Pico (then set CURRENT_LOG back to False):\n")
    print("  " + format_line(th))
    if all(v is None for v in th.values()):
        print("\nNo joint separated cleanly. Press harder or later in the swing, or rely on "
              "the self-calibrating touchdown (touchdown_learn.py), which needs no threshold.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
