"""Raw packet viewer for the Gamesir T1d (diagnosis helper, not used by the robot).

Prints every notification the controller sends, with the bytes that changed since
the last packet of the same characteristic marked, and flags any packet the
decoder in gamesir_t1d.py would IGNORE (wrong length or header). Use it to see what
the controller really sends, for example when the left stick is pushed down.

    python3 t1d_raw.py --mac XX:XX:XX:XX:XX:XX

Ctrl+C to stop. Stop gamepad_node.py first: only one program can hold the link.
"""
import argparse
import asyncio
import os
import time

from bleak import BleakClient, BleakScanner
import gamesir_t1d  # loads .env


def show(prev, d):
    cells = []
    for i, b in enumerate(d):
        hexb = f"{b:02x}"
        cells.append(f"[{hexb}]" if prev is not None and i < len(prev) and prev[i] != b else f" {hexb} ")
    return "".join(cells)


async def main(addr):
    last = {}
    t0 = time.monotonic()

    def make_cb():
        def cb(ch, data):
            d = bytes(data)
            key = ch.uuid[4:8]
            ok = len(d) == 20 and d[0] == 0xA1 and d[1] == 0xC5
            tag = "     " if ok else "IGNOR"
            print(f"{time.monotonic() - t0:7.2f} {tag} {key} len={len(d):2d} {show(last.get(key), d)}")
            last[key] = d
        return cb

    print(f"scanning for {addr} ...")
    dev = await BleakScanner.find_device_by_address(addr, timeout=15)
    if dev is None:
        print("not found: wake the controller (press a button) and retry")
        return
    async with BleakClient(dev) as c:
        for s in c.services:
            for ch in s.characteristics:
                if "notify" in ch.properties or "indicate" in ch.properties:
                    try:
                        await c.start_notify(ch, make_cb())
                    except Exception as e:
                        print("notify failed", ch.uuid, e)
        print("connected. Move the left stick DOWN (and around) and press buttons. Ctrl+C to stop.")
        print("[xx] = byte changed since the previous packet on that characteristic.")
        while c.is_connected:
            await asyncio.sleep(0.5)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--mac", default=os.environ.get("APEX_GAMEPAD_MAC"))
    a = ap.parse_args()
    if not a.mac:
        raise SystemExit("pass --mac or set APEX_GAMEPAD_MAC")
    try:
        asyncio.run(main(a.mac))
    except KeyboardInterrupt:
        pass
