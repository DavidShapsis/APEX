"""Gamesir T1d gamepad to APEX commands.

Publishes the same ROS 2 topics the dashboard uses for commands, plus its own link
status on /apex/gamepad/connected (Bool, about 1 Hz), which pi5_main.py shows as the
optional 'Game controller' subsystem on the OLED and in the apps.

    L1 or L2 (hold)      deadman (either left shoulder input): heartbeats go out only
                         while it is held
    left stick up        walk (released: march in place)
    left stick X         steering, +-90 degrees
    A                    Go          (deadman held)
    X                    Stand       (deadman held)
    B                    stop moving: sends Stand, which while walking settles and
                         stops (always available)
    R2 held + D-pad      home one leg: up FL, right FR, down RR, left RL
    C1 + C2 held 1.5 s   Stop: cuts holding torque, the legs sag

Releasing the deadman or losing Bluetooth switches the robot to march in place
at once and stops the heartbeats, and pi5_main settles to stand after
CLIENT_TIMEOUT_S (3 s). An open dashboard keeps sending heartbeats
of its own, so close it when testing the deadman.

The controller address comes from APEX_GAMEPAD_MAC in Code/Pi5/.env (or --mac).
Run with --debug to print every change in the held buttons and sticks, which shows
which physical control is which. Run with --dry-run to print the commands without needing ROS 2 (for example on
the Pi 4).
"""
import argparse
import time

from gamesir_t1d import T1d

HEARTBEAT_S = 0.5
LINK_S = 1.0          # how often the link state is published for the health display
DIR_S = 0.1
LOOP_S = 0.02
STOP_HOLD_S = 1.5
WALK_ON = 0.5           # left stick up past this walks
WALK_OFF = 0.3          # and below this it marches in place again
MAX_DIR_DEG = 90
HOME_BY_HAT = {"up": 0, "right": 1, "down": 2, "left": 3}   # leg ids in LEG_ORDER
LEG_NAMES = {0: "Front-Left", 1: "Front-Right", 2: "Rear-Right", 3: "Rear-Left"}


class PrintOut:
    def heartbeat(self): pass
    def link(self, up): pass
    def direction(self, deg): print(f"cmd_dir {deg}")
    def manual_hold(self, on): print(f"manual_hold {on}")
    def go(self): print("GO")
    def stand(self): print("STAND (X: stand up, or settle if walking)")
    def settle(self): print("STAND sent by B: stop moving, settle to stand")
    def stop(self): print("STOP (torque cut)")
    def home(self, leg): print(f"HOME leg {leg} ({LEG_NAMES[leg]})")


class RosOut:
    def __init__(self):
        import rclpy
        from std_msgs.msg import Bool, Int32
        self._rclpy, self._Bool, self._Int32 = rclpy, Bool, Int32
        rclpy.init()
        self.node = rclpy.create_node('gamepad_node')
        mk = self.node.create_publisher
        self.hb = mk(Bool, '/apex/client/heartbeat', 10)
        self.dir = mk(Int32, '/apex/navigation/cmd_dir', 10)
        self.hold = mk(Bool, '/apex/navigation/manual_hold', 10)
        self.go_p = mk(Bool, '/apex/homing/cmd_go', 10)
        self.stand_p = mk(Bool, '/apex/homing/cmd_stand', 10)
        self.stop_p = mk(Bool, '/apex/homing/cmd_stop', 10)
        self.home_p = mk(Int32, '/apex/homing/cmd_home_leg', 10)
        # Link state for the subsystem health display (pi5_main folds it in).
        self.link_p = mk(Bool, '/apex/gamepad/connected', 10)

    def _b(self, pub, val):
        m = self._Bool()
        m.data = bool(val)
        pub.publish(m)

    def heartbeat(self): self._b(self.hb, True)
    def link(self, up): self._b(self.link_p, up)

    def direction(self, deg):
        m = self._Int32()
        m.data = int(deg)
        self.dir.publish(m)

    def manual_hold(self, on): self._b(self.hold, on)
    def go(self): self._b(self.go_p, True)
    def stand(self): self._b(self.stand_p, True)
    def settle(self): self._b(self.stand_p, True)
    def stop(self): self._b(self.stop_p, True)

    def home(self, leg):
        m = self._Int32()
        m.data = int(leg)
        self.home_p.publish(m)

    def shutdown(self):
        self.node.destroy_node()
        self._rclpy.shutdown()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dry-run", action="store_true",
                    help="print commands instead of publishing to ROS 2")
    ap.add_argument("--debug", action="store_true",
                    help="print every change in the held buttons and sticks")
    ap.add_argument("--mac", help="controller address (default: APEX_GAMEPAD_MAC "
                                  "from the environment or Code/Pi5/.env)")
    args = ap.parse_args()
    out = PrintOut() if args.dry_run else RosOut()

    pad = T1d(args.mac)
    pad.start_thread()

    prev_btn = frozenset()
    prev_hat = None
    deadman_prev = False
    last_link, last_link_t = None, 0.0
    walking = False             # last manual_hold state sent is "not walking"
    last_hb = last_dir = 0.0
    last_deg = None
    last_dbg = None
    stop_since = None
    stop_fired = False

    print("gamepad_node running" + (" (dry run)" if args.dry_run else "")
          + ". Hold L1 or L2 to drive.")
    try:
        while True:
            now = time.monotonic()
            s = pad.state
            btn = s["btn"]
            connected = pad.connected
            # Link state for the health display: on change and about once a
            # second, so pi5_main can tell a dead node from a dropped pad.
            if connected != last_link or now - last_link_t >= LINK_S:
                out.link(connected)
                last_link, last_link_t = connected, now
            deadman = connected and ("L1" in btn or "L2" in btn)

            if args.debug:
                dbg = (connected, tuple(sorted(btn)), s["hat"],
                       round(s["lx"], 1), round(s["ly"], 1))
                if dbg != last_dbg:
                    last_dbg = dbg
                    print(f"{'connected' if connected else 'NOT CONNECTED'} "
                          f"held={sorted(btn)} hat={s['hat']} "
                          f"LS=({s['lx']:+.2f},{s['ly']:+.2f}) "
                          f"deadman={'ON' if deadman else 'off'}")

            def pressed(name):
                return name in btn and name not in prev_btn

            if connected:
                # Deadman edge handling.
                if deadman and not deadman_prev:
                    print("deadman ON: heartbeats started")
                    out.manual_hold(True)       # start marching in place, never walking
                    walking = False
                    last_deg = None
                if not deadman and deadman_prev:
                    out.direction(0)
                    out.manual_hold(True)       # stop advancing now, not in 3 s
                    last_deg = 0
                    print("deadman released: heartbeats stopped")

                if deadman:
                    if now - last_hb >= HEARTBEAT_S:
                        out.heartbeat()
                        last_hb = now

                    ly = s["ly"]
                    want_walk = walking
                    if ly > WALK_ON:
                        want_walk = True
                    elif ly < WALK_OFF:
                        want_walk = False
                    if want_walk != walking:
                        walking = want_walk
                        out.manual_hold(not walking)

                    deg = int(round(s["lx"] * MAX_DIR_DEG))
                    if deg != last_deg and now - last_dir >= DIR_S:
                        out.direction(deg)
                        last_deg, last_dir = deg, now

                    if pressed("A"):
                        out.go()
                    if pressed("X"):
                        out.stand()

                # B always works while connected.
                if pressed("B"):
                    out.settle()

                # Homing: R2 held plus a fresh D-pad press.
                hat = s["hat"]
                if "R2" in btn and hat and hat != prev_hat and hat in HOME_BY_HAT:
                    out.home(HOME_BY_HAT[hat])

                # Stop: C1 and C2 together for STOP_HOLD_S, once per press.
                if "C1" in btn and "C2" in btn:
                    if stop_since is None:
                        stop_since = now
                    elif not stop_fired and now - stop_since >= STOP_HOLD_S:
                        out.stop()
                        stop_fired = True
                else:
                    stop_since = None
                    stop_fired = False
                prev_hat = hat
            else:
                if deadman_prev:
                    # Link lost mid-drive: clear the steering command so a stale
                    # turn cannot apply when driving resumes from elsewhere.
                    out.direction(0)
                    out.manual_hold(True)
                    print("controller disconnected: heartbeats stopped")
                prev_hat = None
                stop_since = None
                stop_fired = False

            prev_btn = btn
            deadman_prev = deadman
            time.sleep(LOOP_S)
    except KeyboardInterrupt:
        pass
    finally:
        if not args.dry_run:
            out.shutdown()


if __name__ == "__main__":
    main()
