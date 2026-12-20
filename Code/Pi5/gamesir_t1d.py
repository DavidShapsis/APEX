"""Gamesir T1d BLE reader (vendor GATT service 0x8650, no bonding needed).

The controller only sends a packet when something changes, so link health is
judged from the connection state and never from packet age.

Packet (20 bytes, characteristic 0x8651): a1 c5 80 | 4 packed 10-bit axes in
bytes 2-6 | byte 7 left trigger | byte 8 right trigger | byte 9 and 10 buttons
| byte 11 low nibble D-pad hat | last byte is a counter.
"""
import asyncio
import os
import threading
import time

from bleak import BleakClient, BleakScanner



def _load_env_file(path):
    """KEY=VALUE lines from the gitignored .env into os.environ (same rule as
    pi5_main.py: variables already set in the environment win)."""
    try:
        with open(path) as f:
            for line in f:
                line = line.strip()
                if not line or line.startswith('#') or '=' not in line:
                    continue
                key, value = line.split('=', 1)
                os.environ.setdefault(key.strip(), value.strip().strip('"\''))
    except FileNotFoundError:
        pass


_load_env_file(os.path.join(os.path.dirname(os.path.abspath(__file__)), '.env'))

DEADZONE = 0.08
TRIGGER_ON = 128            # analog 0..255, treated as a button above this

BTN9 = {0x01: "A", 0x02: "B", 0x08: "X", 0x10: "Y",
        0x40: "L1", 0x80: "R1", 0x04: "MENU"}
BTN10 = {0x04: "C1", 0x08: "C2"}
HAT = {0: None, 1: "up", 3: "right", 5: "down", 7: "left"}


def _norm(v):
    x = max(-1.0, min(1.0, (v - 512) / 512))
    return 0.0 if abs(x) < DEADZONE else x


class T1d:
    def __init__(self, addr=None):
        self.addr = addr or os.environ.get("APEX_GAMEPAD_MAC")
        if not self.addr:
            raise RuntimeError(
                "No controller address. Set APEX_GAMEPAD_MAC in Code/Pi5/.env "
                "(see .env.example) or pass --mac.")
        self.connected = False
        self._neutral()

    def _neutral(self):
        self.state = dict(lx=0.0, ly=0.0, rx=0.0, ry=0.0, l2=0.0, r2=0.0,
                          btn=frozenset(), hat=None)

    def _cb(self, ch, d):
        if len(d) != 20 or d[0] != 0xA1 or d[1] != 0xC5:
            return
        lx = (d[2] << 2) | (d[3] >> 6)
        ly = ((d[3] & 0x3F) << 4) | (d[4] >> 4)
        rx = ((d[4] & 0x0F) << 6) | (d[5] >> 2)
        ry = ((d[5] & 0x03) << 8) | d[6]
        btn = {n for m, n in BTN9.items() if d[9] & m}
        btn |= {n for m, n in BTN10.items() if d[10] & m}
        if d[7] > TRIGGER_ON:
            btn.add("L2")
        if d[8] > TRIGGER_ON:
            btn.add("R2")
        # Up and right are positive.
        self.state = dict(lx=_norm(lx), ly=-_norm(ly), rx=_norm(rx), ry=-_norm(ry),
                          l2=d[7] / 255, r2=d[8] / 255,
                          btn=frozenset(btn), hat=HAT.get(d[11] & 0x0F))

    async def run(self):
        while True:
            try:
                dev = await BleakScanner.find_device_by_address(self.addr, timeout=10)
                if dev is not None:
                    lost = asyncio.Event()
                    async with BleakClient(
                            dev, disconnected_callback=lambda c: lost.set()) as c:
                        for s in c.services:
                            for ch in s.characteristics:
                                if "notify" in ch.properties or "indicate" in ch.properties:
                                    try:
                                        await c.start_notify(ch, self._cb)
                                    except Exception:
                                        pass
                        self.connected = True
                        await lost.wait()
            except Exception as e:
                print("t1d:", e)
            # Any loss of link zeroes every input, so a stale packet can never
            # keep a button looking held.
            self.connected = False
            self._neutral()
            await asyncio.sleep(1)

    def start_thread(self):
        threading.Thread(target=lambda: asyncio.run(self.run()), daemon=True).start()


if __name__ == "__main__":
    t = T1d()
    t.start_thread()
    try:
        while True:
            s = t.state
            print(f"{'ON ' if t.connected else 'OFF'} LS({s['lx']:+.2f},{s['ly']:+.2f}) "
                  f"RS({s['rx']:+.2f},{s['ry']:+.2f}) {sorted(s['btn'])} hat={s['hat']}")
            time.sleep(0.2)
    except KeyboardInterrupt:
        pass
