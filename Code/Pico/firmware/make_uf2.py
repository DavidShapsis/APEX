#!/usr/bin/env python3
"""Build one flashable UF2 for a leg: stock MicroPython (Pico 2 / RP2350) plus a
littlefs filesystem image holding Code/Pico/*.py, main.py and leg_config.py.

usage: make_uf2.py STOCK_FIRMWARE.uf2 CODE_DIR LEG OUT.uf2        (pip install littlefs-python)
"""
import os, struct, sys
from littlefs import LittleFS

FLASH_BASE = 0x10000000
FLASH_SIZE = 4 * 1024 * 1024            # Pico 2
FS_BYTES = 3 * 1024 * 1024              # MICROPY_HW_FLASH_STORAGE_BYTES in RPI_PICO2
FS_BASE = FLASH_BASE + FLASH_SIZE - FS_BYTES
BLOCK = 4096                            # flash sector = littlefs block
FAMILY_RP2350_ARM_S = 0xE48BFF59
EXCLUDE = {"leg_config.example.py", "leg_config.py", "main.py"}
NAMES = ("FL", "FR", "RR", "RL")


def build_fs(code_dir, leg):
    fs = LittleFS(block_size=BLOCK, block_count=FS_BYTES // BLOCK, read_size=256,
                  prog_size=256, cache_size=256, lookahead_size=32, name_max=255,
                  disk_version=0x00020001)
    for name in sorted(os.listdir(code_dir)):
        if name.endswith(".py") and name not in EXCLUDE:
            with open(os.path.join(code_dir, name), "rb") as f:
                data = f.read().replace(b"\r\n", b"\n")
            with fs.open(name, "wb") as out:
                out.write(data)
    with fs.open("main.py", "wb") as f:
        f.write(b"import pico_main  # starts the leg controller (it runs its loop at import)\n")
    with fs.open("leg_config.py", "wb") as f:
        f.write(b"# Per-board settings. LEG_ID is this board's leg. Add any setting from\n"
                b"# leg_config.example.py below, save, then reset the board.\n"
                b"LEG_ID = %d\n" % leg)
    return bytes(fs.context.buffer)


def uf2_blocks(uf2):
    return [uf2[i:i + 512] for i in range(0, len(uf2), 512)]


def fs_blocks(image):
    """UF2 blocks for the used 4 KB sectors. Sectors 0 and 1 (the root metadata pair)
    are always written so stale metadata on the board can never win."""
    out = []
    for s in range(len(image) // BLOCK):
        sec = image[s * BLOCK:(s + 1) * BLOCK]
        if s > 1 and sec == b"\xff" * BLOCK:
            continue
        for p in range(BLOCK // 256):
            out.append((FS_BASE + s * BLOCK + p * 256, sec[p * 256:(p + 1) * 256]))
    return out


def main(stock, code_dir, leg, out_path):
    leg = int(leg)
    assert leg in (0, 1, 2, 3)
    firmware = uf2_blocks(open(stock, "rb").read())
    for b in firmware:
        assert struct.unpack("<II", b[:8]) == (0x0A324655, 0x9E5D5157), "not a UF2"
    image = build_fs(code_dir, leg)
    extra = fs_blocks(image)
    total = len(firmware) + len(extra)
    blocks = []
    for n, b in enumerate(firmware):                     # keep firmware blocks, renumber
        h = list(struct.unpack("<8I", b[:32]))
        h[5], h[6] = n, total
        blocks.append(struct.pack("<8I", *h) + b[32:])
    for k, (addr, data) in enumerate(extra):
        n = len(firmware) + k
        hdr = struct.pack("<8I", 0x0A324655, 0x9E5D5157, 0x2000, addr, 256, n, total,
                          FAMILY_RP2350_ARM_S)
        blocks.append(hdr + data + b"\x00" * (476 - 256) + struct.pack("<I", 0x0AB16F30))
    with open(out_path, "wb") as f:
        f.write(b"".join(blocks))
    print("%s: %d firmware blocks + %d filesystem blocks, %d bytes" %
          (os.path.basename(out_path), len(firmware), len(extra), total * 512))


if __name__ == "__main__":
    if len(sys.argv) != 5:
        sys.exit(__doc__)
    main(*sys.argv[1:])
