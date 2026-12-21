"""
hold_still.py -- stand still instead of marching in place.

When nothing wants the robot to move (mission complete, nav paused, no GPS fix,
stale compass, avoidance BLOCKED, the dashboard's manual hold) the control loop
commands direction 0 and stride 0. The legs used to keep running the gait with
that command, so the robot lifted its feet and put them down again in the same
place for as long as the hold lasted: wear, noise, battery, and a body that
still sways.

HoldStill watches that command. After HOLD_AFTER_S of continuous "nothing to do"
it asks the controller to settle to the static stand pose (the same move the
dashboard's Stand button makes while walking). When the command asks for motion
again it asks the controller to start walking again (the same move as Go,
built from the live command). It never acts on a robot it did not put into the
hold itself: Stop, Go, Home, a recovery or a Pico reset all take priority, and
HoldStill simply forgets it was holding.

Heading: standing on all four feet, the robot does not turn, so the heading
simply stays where it was. There is no heading controller here. If a hold ever
needs to correct a push, that is a separate feature.

No ROS, no hardware: pi5_main and system_sim.py both call it.
"""

HOLD_AFTER_S = 3.0          # "nothing to do" for this long before standing still.
                            # Short pauses (avoidance flicker, a GPS dropout of a
                            # second) keep marching: each settle and restart costs
                            # a few seconds of ramp.
RESUME_AFTER_S = 0.4        # the command must ask for motion this long to resume
RETRY_S = 2.0               # after a refused settle or resume, wait this long
HOLD_DIRECTION_DEG = 5.0    # |direction| below this is "not turning" (the same
                            # threshold the loop uses to decide a steering resend)
HOLD_STRIDE = 0.05          # stride scale below this is "not advancing"


def is_hold(direction, stride_scale):
    """True when the command is 'cover no ground and do not turn'."""
    return abs(direction) < HOLD_DIRECTION_DEG and stride_scale < HOLD_STRIDE


class HoldStill:
    def __init__(self, hold_after_s=HOLD_AFTER_S, resume_after_s=RESUME_AFTER_S,
                 retry_s=RETRY_S):
        self.hold_after_s = hold_after_s
        self.resume_after_s = resume_after_s
        self.retry_s = retry_s
        self.held = False           # True while WE have the robot standing still
        self._zero_since = None
        self._move_since = None
        self._next_try = 0.0

    def reset(self):
        self.held = False
        self._zero_since = None
        self._move_since = None

    def update(self, now, direction, stride_scale, walking, standing, pending):
        """Call every control pass. Returns None, 'settle' or 'resume'.

        walking   controller.walking_enabled
        standing  controller.standing
        pending   controller.walk_pending is not None (Go's ramp is playing)
        After acting, report the outcome with settled() or resumed().
        """
        hold = is_hold(direction, stride_scale)
        if self.held:
            if walking or pending or not standing:
                self.reset()                    # someone else took over
                return None
            if hold:
                self._move_since = None
                return None
            if self._move_since is None:
                self._move_since = now
            if now - self._move_since >= self.resume_after_s and now >= self._next_try:
                return "resume"
            return None
        if pending or not walking or not hold:
            self._zero_since = None
            return None
        if self._zero_since is None:
            self._zero_since = now
        if now - self._zero_since >= self.hold_after_s and now >= self._next_try:
            return "settle"
        return None

    def settled(self, ok, now):
        if ok:
            self.held = True
            self._move_since = None
        else:
            self._next_try = now + self.retry_s

    def resumed(self, ok, now):
        if ok:
            self.reset()
        else:
            self._next_try = now + self.retry_s
