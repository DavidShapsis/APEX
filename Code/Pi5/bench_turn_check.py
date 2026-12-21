"""
bench_turn_check.py -- what each joint and each foot must do, written out for
the bench check of the per-joint `reverse` flags (no hardware needed).

Why this exists. single_leg_test.py's JOG buttons prove that a + jog RAISES the
reported angle, which only shows the motor and the encoder agree with each other.
Flipping a `reverse` flag changes both together, so the jog test passes with
either setting. Which way the foot actually goes is decided by that flag, and
nothing in the software can see it. A wrong flag on one side makes a left/right
mirror or a turn drive the leg the wrong way, which is a fall on the first
powered turn (ENGINEERING_NOTES: "Set the left/right reverse flags").

This prints, for each leg, where the foot must move (in the robot's own
directions: right, left, forward, back, up, down) when you jog each joint +10 deg
from the stand pose, and where each planted foot must slide during a clockwise
spin. It uses the same IK, mounting signs and gait generator as pi5_main.

    python3 bench_turn_check.py              # all four legs
    python3 bench_turn_check.py --leg FL     # one leg (FL, FR, RR, RL)

Procedure, robot on the stand with the legs OFF the ground, one leg at a time:

  1. single_leg_test.py: set TEST_LEG to that corner, HOME, START, HOLD.
  2. JOG roll +10, watch the foot, compare with this sheet. Do the same for
     pitch and knee. Use JOG -10 to come back.
  3. A joint that moves the OPPOSITE way: set <JOINT>_REVERSE = True (or remove
     the line if it is already True) in that Pico's leg_config.py, reset the
     Pico, HOME again and repeat. Never flip two flags at once.
  4. The turn lines at the bottom are for the final look with all four legs
     moving on the stand (a very slow clockwise spin): every planted foot must
     slide the way its line says.
"""

import argparse
import math
import sys

from inverse_kinematics.ik_and_gait import (
    InverseKinematics, HIP_POSITIONS, LEG_SIGN_X, LEG_SIGN_Y, LEG_NAMES, LEG_ORDER,
    LEG_FL, LEG_FR, LEG_RR, LEG_RL, GAIT_STEPS, SWING_STEPS, body_twist_xy_path)

STAND_HEIGHT = 36.0          # pi5_main.STAND_HEIGHT
JOG_DEG = 10.0
MIN_SHOWN_CM = 0.3           # smaller moves are not worth listing
SPIN_YAW_DEG = 10.0          # pi5_main.MAX_YAW_PER_CYCLE: the largest yaw per cycle
JOINTS = ("roll", "pitch", "knee")
SHORT = {"FL": LEG_FL, "FR": LEG_FR, "RR": LEG_RR, "RL": LEG_RL}


def stand_pose(ik=None):
    ik = ik or InverseKinematics()
    s = ik.calculate(0.0, 0.0, STAND_HEIGHT)
    return (s.roll, s.pitch, s.knee)


def direction_words(dx, dy, dz):
    """Body-frame move (+x right, +y forward, +z down) as plain words."""
    parts = []
    for v, pos, neg in ((dx, "to the robot's RIGHT", "to the robot's LEFT"),
                        (dy, "FORWARD", "BACK"),
                        (dz, "DOWN (leg extends)", "UP (leg shortens)")):
        if abs(v) >= MIN_SHOWN_CM:
            parts.append(f"{abs(v):.1f} cm {pos if v > 0 else neg}")
    return ", ".join(parts) if parts else "almost no movement"


def jog_expectation(leg, joint, delta=JOG_DEG, ik=None):
    """Body-frame foot movement (dx right, dy forward, dz down) in cm when `joint`
    is moved by `delta` degrees from the stand pose, for this corner."""
    ik = ik or InverseKinematics()
    pose = list(stand_pose(ik))
    x0, y0, z0 = ik.calculate_fk(*pose)
    pose[JOINTS.index(joint)] += delta
    x1, y1, z1 = ik.calculate_fk(*pose)
    return ((x1 - x0) * LEG_SIGN_X[leg], (y1 - y0) * LEG_SIGN_Y[leg], z1 - z0)


def spin_expectation(leg, clockwise=True, num_steps=GAIT_STEPS):
    """Net body-frame slide (dx right, dy forward) of the planted foot over its
    stance for a spin in place, plus the unit direction the body's rotation says
    it must slide ('tangent'). Clockwise seen from above."""
    hip = HIP_POSITIONS[leg]
    yaw = math.radians(-SPIN_YAW_DEG if clockwise else SPIN_YAW_DEG)   # CCW is positive
    beta = SWING_STEPS / float(num_steps)
    path = body_twist_xy_path(hip, LEG_SIGN_X[leg], LEG_SIGN_Y[leg], num_steps=num_steps,
                              swing_fraction=beta, fwd_cm=0.0,
                              yaw_rad=yaw, center_height_z=STAND_HEIGHT)
    first = int(math.ceil(beta * num_steps - 1e-9))      # first tick of the stance
    lx = path[-1][0] - path[first][0]
    ly = path[-1][1] - path[first][1]
    dx, dy = lx * LEG_SIGN_X[leg], ly * LEG_SIGN_Y[leg]
    # Ground slides under a body that turns clockwise: seen from the body, the
    # planted foot goes COUNTER-clockwise about the centre.
    hx, hy = hip
    tx, ty = (-hy, hx) if clockwise else (hy, -hx)
    n = math.hypot(tx, ty)
    return (dx, dy), (tx / n, ty / n)


def sheet(legs=LEG_ORDER, ik=None):
    ik = ik or InverseKinematics()
    out = []
    for leg in legs:
        out.append(f"{LEG_NAMES[leg].upper()}   (mount signs x {LEG_SIGN_X[leg]:+.0f}, y {LEG_SIGN_Y[leg]:+.0f})")
        for j in JOINTS:
            dx, dy, dz = jog_expectation(leg, j, ik=ik)
            out.append(f"  JOG {j:<5} +{JOG_DEG:.0f} deg  ->  foot must move {direction_words(dx, dy, dz)}")
        (dx, dy), _ = spin_expectation(leg)
        out.append(f"  clockwise spin, planted foot slides {direction_words(dx, dy, 0.0)} over its stance")
        out.append("")
    return "\n".join(out)


def main(argv=None):
    ap = argparse.ArgumentParser(description="Expected foot motion for the reverse-flag bench check.")
    ap.add_argument("--leg", choices=sorted(SHORT), help="only this corner")
    args = ap.parse_args(argv)
    legs = (SHORT[args.leg],) if args.leg else LEG_ORDER
    print("Foot directions are the ROBOT's own (right/left are as seen from behind it).\n")
    print(sheet(legs))
    return 0


if __name__ == "__main__":
    sys.exit(main())
