"""Desktop test for touchdown_learn.py (run with CPython, not on the Pico).

Synthetic leg: 26-tick gait, swing at indices 1-4, touchdown at 5, about 30
control passes per 90 ms tick. Currents and tracking errors follow a per-tick
profile with noise, loaded in stance and light in swing, like the real gait.

    python test_touchdown_learn.py
"""
import random
from touchdown_learn import TouchdownLearner

N, SWING = 26, (1, 2, 3, 4)
FLAGS = [i in SWING for i in range(N)]
PASSES = 30
FEATURES = (("knee_i", 0.3, False), ("pitch_i", 0.3, False),
            ("knee_err", 2.0, True), ("pitch_err", 2.0, True))
# Swing: push-off is heavy (PID saturated), mid-swing light, landing moderate.
SWING_KNEE = {1: 6.0, 2: 3.0, 3: 2.0, 4: 1.5}
SWING_PITCH = {1: 4.0, 2: 2.5, 3: 1.5, 4: 1.0}
LOADED_KNEE, LOADED_PITCH = 4.5, 3.0


def signals(idx, p, case, stand=False):
    """One pass of (knee_i, pitch_i, knee_err, pitch_err)."""
    if idx in SWING:
        k, pi = SWING_KNEE[idx], SWING_PITCH[idx]
        ke, pe = 3.0 * (1 if idx < 3 else -1), 1.5
        if case == "early" and idx == 3 and p > 10:
            k, ke = k + 3.0, ke + 8.0            # foot hits a rock mid-swing
    else:
        loaded = not stand and not (case == "miss" and idx in (5, 6))
        rise = 1.0 if idx != 5 else min(1.0, p / 8.0)   # load builds over ~25 ms
        k = 1.2 + (LOADED_KNEE - 1.2) * rise if loaded else 1.2
        pi = 0.8 + (LOADED_PITCH - 0.8) * rise if loaded else 0.8
        ke, pe = 0.5, 0.3
    return (k + random.gauss(0, 0.25), pi + random.gauss(0, 0.2),
            ke + random.gauss(0, 0.6), pe + random.gauss(0, 0.4))


def run(steps, case_for, stand=False, learner=None):
    td = learner or TouchdownLearner(FEATURES)
    td.set_gait(FLAGS)
    events, now = [], 0
    for step in range(steps):
        case = case_for(step)
        for idx in range(N):
            for p in range(PASSES):
                now += 3
                ev = td.update(idx, signals(idx, p, case, stand), now)
                if ev:
                    events.append((step, idx, ev[0], ev[1], case))
    return td, events


def main():
    random.seed(7)
    ok = True

    # 1. Normal walking: ready after warm-up, a plant every step, nothing else.
    td, ev = run(40, lambda s: "normal")
    kinds = [e[2] for e in ev]
    false = [e for e in ev if e[2] in ("E", "M")]
    plants = kinds.count("P")
    print(f"normal walk: ready={td.ready} loaded knee {td.loaded_level():.2f} A, "
          f"plants {plants}/{40 - td.warmup_steps}, false E/M {len(false)}")
    ok &= td.ready and not false and plants >= 40 - td.warmup_steps - 1

    # 2. Then obstacles: early contact and a missed plant must be caught.
    cases = {45: "early", 50: "miss", 55: "early", 60: "miss"}
    td2, ev2 = run(65, lambda s: cases.get(s, "normal"))
    got = {(e[0], e[2]) for e in ev2 if e[2] in ("E", "M")}
    want = {(45, "E"), (50, "M"), (55, "E"), (60, "M")}
    print(f"obstacles: caught {sorted(got & want)}, missed {sorted(want - got)}, "
          f"false {sorted(got - want)}")
    ok &= got == want

    # 3. On the stand (feet never loaded): it learns "unloaded" as normal, so
    # early contact still works and nothing is ever called a miss.
    td3, ev3 = run(30, lambda s: "early" if s == 25 else "normal", stand=True)
    k3 = [(e[0], e[2]) for e in ev3 if e[2] in ("E", "M")]
    print(f"on the stand: events {k3}")
    ok &= k3 == [(25, "E")]

    # 4. New gait layout resets learning; same layout re-sent does not.
    before = td2.steps_learned
    td2.set_gait(FLAGS)
    same = td2.steps_learned == before
    td2.set_gait([i in (2, 3, 4, 5) for i in range(N)])
    print(f"re-send keeps learning: {same}; new layout resets: {td2.steps_learned == 0}")
    ok &= same and td2.steps_learned == 0

    print("PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
