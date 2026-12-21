"""
Compass hard-iron / soft-iron calibration for the QMC5883 in the GPS module.

Two parts in one file:

  1. Calibration  - tiny pure-Python class that navigation.CompassReader uses
                    on every read. No numpy needed at run time.
  2. Command line - collects samples while you turn the robot, fits the
                    correction (needs numpy, already in requirements.txt) and
                    writes compass_cal.json next to this file.

Run it on the Pi, with pi5_main STOPPED (both would configure the same chip):

    python3 compass_cal.py                 # calibrate (turn robot clockwise)
    python3 compass_cal.py --live          # print live heading to check N/E/S/W
    python3 compass_cal.py --show          # print the saved calibration
    python3 compass_cal.py --clear         # delete it (back to raw readings)
    python3 compass_cal.py --mode 3d       # also tilt the robot (see below)
    python3 compass_cal.py --axes y,-x,z   # module mounted rotated (see below)
    python3 compass_cal.py --auto-mount    # board standing on its edge (see below)

What it corrects
  Hard iron: steel / magnets / current that move WITH the sensor add a constant
             offset to every reading. Plots as a circle that is not centred on
             zero. Largest cause of bad heading on a robot.
  Soft iron: nearby steel bends the field, squashing the circle into an ellipse.

Modes
  2d (default): turn the robot flat through one slow clockwise circle. Fixes
                x and y. The z offset cannot be found this way and stays 0, so
                tilt compensation is slightly less exact. Fine for walking.
  3d:           also tip the robot forward, back, left and right while turning
                (as much as is safe on the stand). Fixes z too. The script
                refuses to save if the tilting was not wide enough.

--axes: how the module's x, y, z map onto the robot's x (forward), y (left),
  z (up). Default x,y,z. pi5_main assumes the module's printed arrow points
  forward and the board lies flat, component side up. If you mounted it
  differently, give the mapping, for example y,-x,z. Use --live to check:
  heading must increase when you turn the robot clockwise seen from above.
  The mapping must be a pure rotation (no mirror); the script checks this.

A calibration that fails the direction or ripple check is not saved, so a bad
turn cannot replace a good file. --force saves it anyway.

--auto-mount: for a board standing on its edge (for example along a vertical
  pole). It works the axes out for you from two measurements:
    1. Turn the robot flat, CLOCKWISE seen from above (as for calibration).
       The chip axis that stays constant is the vertical one.
    2. Hold the robot still with its nose pointing at MAGNETIC north (use the
       phone compass set to magnetic north, or the --live check afterwards).
       The horizontal field then points along the robot's forward axis.
    The remaining sign (left versus right) comes from the clockwise turn, and
    the last one from the right-hand rule.
  ASSUMPTION built in: the chip's own z axis is NOT the vertical one (the board
  is not lying flat). A flat board is refused; use the plain calibration.
  This mode stores frame "frd" (x forward, y right, z down) and the heading is
  then atan2(-y, x), the correct sign for that frame. Plain calibrations keep
  the old atan2(y, x). Both are unverified on the real robot: check with --live.
"""

import argparse
import json
import math
import os
import sys
import time

DEFAULT_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                            "compass_cal.json")

_AXIS_NAMES = {"x": 0, "y": 1, "z": 2}


def parse_axes(spec):
    """'x,y,z' / '-y,x,z' -> ((index, sign) x3). Raises ValueError unless the
    mapping is a proper rotation (every axis once, determinant +1)."""
    if isinstance(spec, str):
        spec = [s.strip().lower() for s in spec.split(",")]
    if len(spec) != 3:
        raise ValueError("axes needs exactly three entries, e.g. x,y,z")
    out = []
    for s in spec:
        sign = -1 if s.startswith("-") else 1
        name = s.lstrip("+-")
        if name not in _AXIS_NAMES:
            raise ValueError(f"bad axis '{s}' (use x, y, z with optional -)")
        out.append((_AXIS_NAMES[name], sign))
    if sorted(i for i, _ in out) != [0, 1, 2]:
        raise ValueError("each of x, y, z must appear exactly once")
    # determinant of the signed permutation matrix
    m = [[0, 0, 0] for _ in range(3)]
    for row, (idx, sign) in enumerate(out):
        m[row][idx] = sign
    det = (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
           - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
           + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]))
    if det != 1:
        raise ValueError("axes mapping is a mirror image, not a rotation; "
                         "flip the sign of one entry")
    return tuple(out)


def _axes_to_text(axes):
    names = "xyz"
    return [("-" if s < 0 else "") + names[i] for i, s in axes]


class Calibration:
    """corrected = M * (remap(raw) - offset). Pure Python, runs per read."""

    def __init__(self, offset=(0.0, 0.0, 0.0),
                 matrix=((1, 0, 0), (0, 1, 0), (0, 0, 1)),
                 axes=("x", "y", "z"), info=None, frame="legacy"):
        if frame not in ("legacy", "frd"):
            raise ValueError(f"unknown frame '{frame}'")
        self.frame = frame
        self.axes = parse_axes(axes)
        self.offset = tuple(float(v) for v in offset)
        self.matrix = tuple(tuple(float(v) for v in row) for row in matrix)
        self.info = info or {}
        self._validate()

    def _validate(self):
        vals = list(self.offset) + [v for r in self.matrix for v in r]
        if not all(math.isfinite(v) for v in vals):
            raise ValueError("calibration contains a non-finite number")
        m = self.matrix
        det = (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
               - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
               + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]))
        # A sane soft-iron matrix is close to identity: each diagonal term
        # within 0.4..2.5 and the determinant positive (no mirroring).
        if det <= 0.05 or det > 20.0:
            raise ValueError(f"calibration matrix determinant {det:.3f} is not sane")
        for i in range(3):
            if not 0.4 <= m[i][i] <= 2.5:
                raise ValueError("calibration matrix scale outside 0.4..2.5")
        if max(abs(v) for v in self.offset) > 30000:
            raise ValueError("calibration offset larger than the sensor range")

    def apply(self, x, y, z):
        raw = (x, y, z)
        r = [sign * raw[idx] for idx, sign in self.axes]
        r = [r[0] - self.offset[0], r[1] - self.offset[1], r[2] - self.offset[2]]
        m = self.matrix
        return (m[0][0] * r[0] + m[0][1] * r[1] + m[0][2] * r[2],
                m[1][0] * r[0] + m[1][1] * r[1] + m[1][2] * r[2],
                m[2][0] * r[0] + m[2][1] * r[1] + m[2][2] * r[2])

    def to_dict(self):
        return {"version": 2, "frame": self.frame, "axes": _axes_to_text(self.axes),
                "offset": list(self.offset),
                "matrix": [list(r) for r in self.matrix],
                "info": self.info}

    @classmethod
    def from_dict(cls, d):
        return cls(offset=d["offset"], matrix=d["matrix"],
                   axes=d.get("axes", ["x", "y", "z"]), info=d.get("info"),
                   frame=d.get("frame", "legacy"))

    def save(self, path=DEFAULT_PATH):
        tmp = path + ".tmp"
        with open(tmp, "w") as f:
            json.dump(self.to_dict(), f, indent=2)
        os.replace(tmp, path)


def load_calibration(path=DEFAULT_PATH):
    """Calibration from the JSON file, or None if there is none. A damaged or
    insane file is reported and ignored (raw readings), never a crash."""
    if not os.path.exists(path):
        return None
    try:
        with open(path) as f:
            return Calibration.from_dict(json.load(f))
    except Exception as e:
        print(f"[compass_cal] ignoring {path}: {e}")
        return None


# ---------------------------------------------------------------------------
# Fitting (numpy only needed from here down)
# ---------------------------------------------------------------------------
def fit_ellipsoid(points, dim):
    """Least-squares ellipse (dim=2) or ellipsoid (dim=3) through points.

    Returns (center, matrix, radius): matrix maps (p - center) to a sphere of
    radius `radius`, which is the mean of the semi-axes so the overall field
    strength is preserved. The matrix is symmetric (no rotation added), so the
    sensor axes stay aligned with the robot axes.
    """
    import numpy as np
    p = np.asarray(points, dtype=float)[:, :dim]
    mu = p.mean(axis=0)            # shift to the middle for a well-conditioned fit
    q = p - mu
    cols = [q[:, i] ** 2 for i in range(dim)]
    for i in range(dim):
        for j in range(i + 1, dim):
            cols.append(q[:, i] * q[:, j])
    cols += [q[:, i] for i in range(dim)]
    design = np.column_stack(cols)
    coef, *_ = np.linalg.lstsq(design, np.ones(len(q)), rcond=None)
    sq = coef[:dim]
    cross = coef[dim:dim + dim * (dim - 1) // 2]
    lin = coef[-dim:]
    M = np.zeros((dim, dim))
    for i in range(dim):
        M[i, i] = sq[i]
    k = 0
    for i in range(dim):
        for j in range(i + 1, dim):
            M[i, j] = M[j, i] = cross[k] / 2.0
            k += 1
    c = -0.5 * np.linalg.solve(M, lin)
    kk = 1.0 + c @ M @ c
    Mn = M / kk
    w, V = np.linalg.eigh(Mn)
    if np.any(w <= 0):
        raise ValueError("fit is not an ellipse; samples do not surround the "
                         "centre (turn through a fuller circle)")
    semi = 1.0 / np.sqrt(w)
    radius = float(semi.mean())
    R = radius * (V @ np.diag(np.sqrt(w)) @ V.T)
    return mu + c, R, radius, semi


def _sector_count(points, centre):
    seen = set()
    for x, y in ((p[0] - centre[0], p[1] - centre[1]) for p in points):
        seen.add(int(((math.degrees(math.atan2(y, x)) + 360.0) % 360.0) // 30.0))
    return len(seen)


def _ripple(points, calib, dim):
    """std/mean of the corrected field magnitude over the first dim axes."""
    import numpy as np
    pts = np.array([calib.apply(*p)[:dim] for p in points])
    r = np.linalg.norm(pts, axis=1)
    return float(r.std() / r.mean())


def calibrate(samples, axes=("x", "y", "z"), mode="2d", frame="legacy"):
    """samples: list of raw (x, y, z) counts taken while the robot turned.
    Returns (Calibration, report dict). Raises ValueError with a plain reason
    if the data cannot support a calibration."""
    import numpy as np
    ax = parse_axes(axes)
    probe = Calibration(axes=_axes_to_text(ax))
    pts = np.array([probe.apply(*s) for s in samples], dtype=float)
    if len(pts) < 200:
        raise ValueError(f"only {len(pts)} samples; need at least 200 "
                         "(turn slowly for the whole time)")

    xy_range = max(np.ptp(pts[:, 0]), np.ptp(pts[:, 1]))
    if xy_range < 200:
        raise ValueError("almost no change in x and y: the robot was not turned")

    centre_guess = (pts[:, 0].min() + pts[:, 0].max()) / 2, \
                   (pts[:, 1].min() + pts[:, 1].max()) / 2
    sectors = _sector_count(pts, centre_guess)
    if sectors < 11:
        raise ValueError(f"only {sectors} of 12 compass sectors were covered; "
                         "turn through a complete circle")

    if mode == "3d":
        dim = 3
        z_ptp = np.ptp(pts[:, 2])
        if z_ptp < 0.25 * xy_range:
            raise ValueError("3d mode needs more tilting: z only varied "
                             f"{z_ptp:.0f} counts against {xy_range:.0f} in x/y. "
                             "Tip the robot further while turning, or use 2d.")
    else:
        dim = 2
    c, R, radius, semi = fit_ellipsoid(pts, dim)

    offset = [float(v) for v in c] + ([0.0] if dim == 2 else [])
    matrix = [[0.0] * 3 for _ in range(3)]
    matrix[2][2] = 1.0
    for i in range(dim):
        for j in range(dim):
            matrix[i][j] = float(R[i, j])
    cal = Calibration(offset=offset, matrix=matrix, axes=_axes_to_text(ax),
                      frame=frame)

    h_before = np.linalg.norm(pts[:, :dim], axis=1)
    hard_err = math.degrees(math.asin(min(1.0, math.hypot(c[0], c[1]) / radius)))
    a, b = float(semi.max()), float(semi.min())
    soft_err = math.degrees(math.asin((a - b) / (a + b))) if (a + b) > 0 else 0.0
    ripple_after = _ripple(samples, cal, dim)   # raw samples: cal.apply does the remap
    report = {
        "samples": int(len(pts)), "sectors": sectors, "mode": mode,
        "field_counts": radius,
        "hard_iron_offset_xy": [float(c[0]), float(c[1])],
        "hard_iron_worst_heading_error_deg": hard_err if dim == 2 else None,
        "soft_iron_axis_ratio": b / a if a else 1.0,
        "soft_iron_worst_heading_error_deg": soft_err if dim == 2 else None,
        "ripple_before": float(h_before.std() / h_before.mean()),
        "ripple_after": ripple_after,
    }
    cal.info = {"samples": report["samples"], "mode": mode,
                "saved": time.strftime("%Y-%m-%d %H:%M:%S"),
                "ripple_after": round(ripple_after, 4)}
    return cal, report


def turn_direction(samples, calib):
    """Net heading change in degrees over the sample sequence using the
    calibrated x, y. About +360 means the robot turned clockwise (heading
    rising); about -360 counter-clockwise; near 0 means the axes are wrong."""
    prev, total = None, 0.0
    sgn = -1.0 if calib.frame == "frd" else 1.0
    for s in samples:
        x, y, _ = calib.apply(*s)
        h = math.degrees(math.atan2(sgn * y, x))
        if prev is not None:
            d = (h - prev + 540.0) % 360.0 - 180.0
            total += d
        prev = h
    return total


def find_mount(spin, north):
    """Work out the axis mapping of a board standing on its edge.

    spin:  raw samples while the robot turned flat, clockwise seen from above.
    north: raw samples while the robot sat still, nose at MAGNETIC north.
    Returns (axes list like ['-z','x','y'], report dict) giving the chip axes
    for the robot's forward, right and down. Raises ValueError with a plain
    reason when the data cannot settle it.

    ASSUMPTION: the chip's z axis is not the vertical one (board not flat).
    """
    import numpy as np
    P = np.array(spin, dtype=float)
    N = np.array(north, dtype=float)
    if len(P) < 200 or len(N) < 20:
        raise ValueError("not enough samples (need 200 turning, 20 holding)")
    std = P.std(axis=0)
    v = int(np.argmin(std))
    if v == 2:
        raise ValueError("the chip's z axis stayed constant, so the board lies "
                         "flat. --auto-mount assumes it stands on its edge; for "
                         "a flat board use the plain calibration instead.")
    h = [i for i in range(3) if i != v]
    if std[v] > 0.3 * min(std[h[0]], std[h[1]]):
        raise ValueError("no chip axis stayed constant while turning. Keep the "
                         "robot level and turn it flat.")
    c, R, radius, _ = fit_ellipsoid(P[:, h], 2)
    sectors = _sector_count(P[:, h], c)
    if sectors < 11:
        raise ValueError(f"only {sectors} of 12 compass sectors were covered; "
                         "turn through a complete circle")
    nvec = R @ (N[:, h].mean(axis=0) - c)
    if np.linalg.norm(nvec) < 0.7 * radius:
        raise ValueError("the field while holding north does not match the spin; "
                         "keep the robot level and still, and the nose at north")
    a = int(np.argmax(np.abs(nvec)))
    off = math.degrees(math.acos(min(1.0, abs(nvec[a]) / np.linalg.norm(nvec))))
    if off > 25.0:
        raise ValueError(f"north is {off:.0f} deg away from the nearest board axis, "
                         "so the board is not square to the robot. Point the nose "
                         "more exactly at magnetic north, or remount square.")
    names = "xyz"
    fwd = ("-" if nvec[a] < 0 else "") + names[h[a]]
    hb = names[h[1 - a]]
    good = []
    for s_r in ("", "-"):
        for s_d in ("", "-"):
            cand = [fwd, s_r + hb, s_d + names[v]]
            try:
                parse_axes(cand)
            except ValueError:
                continue                       # mirror image: not a rotation
            try:
                cal, _ = calibrate(spin, axes=cand, frame="frd")
            except ValueError:
                continue
            good.append((turn_direction(spin, cal), cand))
    pos = [g for g in good if g[0] > 270]
    if len(pos) != 1:
        raise ValueError("could not tell left from right: the turn was not a "
                         "steady full clockwise circle. Repeat it.")
    return pos[0][1], {"vertical_axis": names[v], "north_off_axis_deg": off,
                       "turn_deg": pos[0][0]}


# ---------------------------------------------------------------------------
# Command line
# ---------------------------------------------------------------------------
def _make_reader():
    from navigation import CompassReader
    # cal_path=None: read RAW counts, whatever calibration is already saved
    return CompassReader(None, None, explicit_bus_id=3, cal_path=None)


def _collect(reader, secs):
    pts, t0 = [], time.monotonic()
    while time.monotonic() - t0 < secs:
        v = reader._read_xyz()
        if v is not None:
            pts.append(v)
        left = secs - (time.monotonic() - t0)
        print(f"\r  {left:4.1f} s left, {len(pts)} samples ", end="", flush=True)
        time.sleep(0.02)
    print()
    return pts


def _cmd_calibrate(args):
    reader = _make_reader()
    print("\nCompass calibration")
    print("  * Pi5 pi5_main must NOT be running.")
    print("  * Keep metal tools and phones away from the GPS mast.")
    print(f"  * Turn the whole robot slowly CLOCKWISE (seen from above), one full")
    print(f"    circle in about {args.seconds * 0.6:.0f} s, then keep going if time is left.")
    if args.mode == "3d":
        print("  * While turning, also tip it forward, back, left and right.")
    input("Press Enter, then start turning: ")
    pts = _collect(reader, args.seconds)
    try:
        cal, rep = calibrate(pts, axes=args.axes, mode=args.mode)
    except ValueError as e:
        print(f"\nNOT SAVED: {e}")
        return 1
    turn = turn_direction(pts, cal)
    print(f"\n{rep['samples']} samples, {rep['sectors']}/12 sectors, mode {rep['mode']}")
    flat = rep["hard_iron_worst_heading_error_deg"] is not None
    print(f"Hard-iron offset x,y: {rep['hard_iron_offset_xy'][0]:.0f}, "
          f"{rep['hard_iron_offset_xy'][1]:.0f} counts"
          + (f" (worst heading error it caused: {rep['hard_iron_worst_heading_error_deg']:.1f} deg)"
             if flat else ""))
    print(f"Soft-iron squash: axis ratio {rep['soft_iron_axis_ratio']:.2f}"
          + (f" (worst heading error: {rep['soft_iron_worst_heading_error_deg']:.1f} deg)"
             if flat else ""))
    print(f"Field-strength ripple around the circle: "
          f"{rep['ripple_before']*100:.1f}% before, {rep['ripple_after']*100:.1f}% after")
    ok = True
    if rep["ripple_after"] > 0.06:
        print("WARNING: ripple after is above 6%. Something near the sensor is moving "
              "or the turn was uneven; repeat, or move the module further from steel.")
        ok = False
    if turn > 270:
        print(f"Direction check OK: heading rose by {turn:.0f} deg for a clockwise turn.")
    elif turn < -270:
        print(f"DIRECTION CHECK FAILED: heading FELL by {-turn:.0f} deg. Either you "
              "turned counter-clockwise, or the module axes do not match the robot. "
              "Redo clockwise; if it repeats, use --axes (see --help).")
        ok = False
    else:
        print(f"DIRECTION CHECK UNCLEAR: net change {turn:.0f} deg. Turn a full, "
              "steady circle.")
        ok = False
    if not ok and not args.force:
        print("\nNOT SAVED because of the warnings above. Repeat the turn, or add --force "
              "to save it anyway.")
        return 1
    cal.save(args.path)
    print(f"\nSaved {args.path}" + ("" if ok else "  (check the warnings above first)"))
    print("Restart pi5_main to use it, and run --live to check N/E/S/W.")
    return 0


def _cmd_auto_mount(args):
    reader = _make_reader()
    print("\nCompass calibration with automatic mount detection")
    print("  Assumes the board stands on its edge (chip z axis horizontal).")
    print("  Pi5 pi5_main must NOT be running. Keep the robot LEVEL.")
    print("  Step 1: turn the whole robot slowly CLOCKWISE (seen from above), "
          f"{args.seconds:.0f} s.")
    input("Press Enter, then start turning: ")
    spin = _collect(reader, args.seconds)
    print("  Step 2: stop, point the nose at MAGNETIC north (phone compass set to "
          "magnetic north) and hold still for 5 s.")
    input("Press Enter when the robot is still and pointing north: ")
    north = _collect(reader, 5.0)
    try:
        axes, mrep = find_mount(spin, north)
        cal, rep = calibrate(spin, axes=axes, frame="frd")
    except ValueError as e:
        print(f"\nNOT SAVED: {e}")
        return 1
    # sanity: the heading at the north hold must be near 0 (no declination)
    nx, ny = [sum(c) / len(north) for c in zip(*[cal.apply(*s)[:2] for s in north])]
    north_head = math.degrees(math.atan2(-ny, nx))
    print(f"\nVertical chip axis: {mrep['vertical_axis']}.  Axes found "
          f"(robot forward, right, down): {','.join(_axes_to_text(parse_axes(axes)))}")
    print(f"Heading while pointing at magnetic north: {north_head:+.1f} deg (should be near 0)")
    print(f"Ripple around the circle: {rep['ripple_before']*100:.1f}% before, "
          f"{rep['ripple_after']*100:.1f}% after")
    cal.info["auto_mount"] = True
    if abs(north_head) > 20 or rep["ripple_after"] > 0.06:
        print("WARNING: that check or the ripple is off.")
        if not args.force:
            print("NOT SAVED. Repeat it, or add --force to save it anyway.")
            return 1
    cal.save(args.path)
    print(f"\nSaved {args.path}")
    print("CHECK with --live against a phone compass set to MAGNETIC north: north reads "
          "about 0, EAST about 90, and the number must rise as you turn clockwise.")
    return 0


def _cmd_live(args):
    reader = _make_reader()
    cal = load_calibration(args.path)
    print("Live heading (MAGNETIC north, robot held flat). Ctrl-C to stop.")
    print("Compare with a phone compass set to magnetic north, facing N, E, S, W. Heading "
          "must INCREASE when you turn clockwise. (pi5_main adds the declination.)")
    print("Saved calibration:", "loaded" if cal else "none (raw)")
    try:
        while True:
            v = reader._read_xyz()
            if v is not None:
                rawh = (math.degrees(math.atan2(v[1], v[0])) + 360) % 360
                line = f"\rraw {rawh:6.1f}"
                if cal:
                    x, y, _ = cal.apply(*v)
                    sgn = -1.0 if cal.frame == "frd" else 1.0
                    ch = (math.degrees(math.atan2(sgn * y, x)) + 360) % 360
                    line += f"   calibrated {ch:6.1f}"
                print(line + "   ", end="", flush=True)
            time.sleep(0.2)
    except KeyboardInterrupt:
        print()
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--live", action="store_true")
    ap.add_argument("--show", action="store_true")
    ap.add_argument("--clear", action="store_true")
    ap.add_argument("--mode", choices=["2d", "3d"], default="2d")
    ap.add_argument("--axes", default="x,y,z")
    ap.add_argument("--auto-mount", action="store_true")
    ap.add_argument("--force", action="store_true", help="save even if a check fails")
    ap.add_argument("--seconds", type=float, default=30.0)
    ap.add_argument("--path", default=DEFAULT_PATH)
    args = ap.parse_args(argv)
    try:
        parse_axes(args.axes)
    except ValueError as e:
        print(f"bad --axes: {e}")
        return 2
    if args.show:
        cal = load_calibration(args.path)
        print(json.dumps(cal.to_dict(), indent=2) if cal else "no calibration saved")
        return 0
    if args.clear:
        if os.path.exists(args.path):
            os.remove(args.path)
            print("removed", args.path)
        else:
            print("nothing to remove")
        return 0
    if args.live:
        return _cmd_live(args)
    if args.auto_mount:
        return _cmd_auto_mount(args)
    return _cmd_calibrate(args)


if __name__ == "__main__":
    sys.exit(main())
