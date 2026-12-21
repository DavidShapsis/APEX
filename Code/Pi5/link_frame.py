"""
link_frame.py -- Pi side of the Pi-to-Pico motion-frame format (link protocol 2).

A motion frame used to be

    AA AA | step | step | ... | end marker

with no length, no checksum and no sequence number, so a bit error inside a step
could turn into a wrong but plausible angle that went straight to the motors.
Protocol 2 is

    AA AA | seq | count | step x count | end marker | crc16 (big endian)

  seq    one byte, counts up by 1 per frame sent to that Pico (wraps at 256).
         The Pico counts gaps, which means a whole frame went missing.
  count  one byte, the number of 16-byte steps that follow (0..MAX_FRAME_STEPS).
  crc16  CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF) over seq, count, every
         step and the end marker. A frame that fails it, or whose length does
         not match `count`, is dropped whole by the Pico and reported as
         BADFRAME; the leg keeps playing what it already had.

Commands (HOME AB AB, STOP AC AC, heartbeat AD AD) are now 4 bytes: the 2-byte
marker followed by the CRC-16 of that marker (big endian), see command(). The
Pico acts only when both check bytes match, so line noise in an idle gap can no
longer fake a Home (which re-zeroes the encoders) or a Stop. The Pico's FW_VERSION and pi5_main.EXPECTED_PICO_FW are bumped
together with this, and the Pi sends no motion to a leg that reports any other
version, so a board missed in a reflash can never be handed frames it would
misread.

The Pico has its own copy of the CRC (pico_main.crc16). tests keep the two
identical.
"""

import binascii
import struct

START_MARKER = b'\xAA\xAA'
HOME_MARKER = b'\xAB\xAB'         # re-zero this leg's encoders at HOME_POSE
RELAX_MARKER = b'\xAC\xAC'        # Stop: cut holding torque
HEARTBEAT_MARKER = b'\xAD\xAD'    # the Pi is alive, changes nothing
END_CYCLE = b'\xFF' * 16        # gait: the Pico loops the buffer
END_ONESHOT = b'\xFE' * 16      # ramp / recovery: the Pico holds the final step
PAYLOAD_SIZE = 16
MAX_FRAME_STEPS = 48            # must equal MAX_GAIT_STEPS in Pico/pico_main.py


def crc16(data, crc=0xFFFF):
    """CRC-16/CCITT-FALSE, incremental: feed the previous result as `crc`."""
    return binascii.crc_hqx(data, crc)


class FrameBuilder:
    """Builds one frame piece by piece, so the caller keeps its own pacing
    (the gait worker interleaves the four legs and sleeps between steps).

        fb = FrameBuilder(seq, count)
        port.write(START_MARKER); port.write(fb.header())
        for step in steps: port.write(fb.add(step_bytes))
        port.write(end_marker);  port.write(fb.trailer(end_marker))
    """

    def __init__(self, seq, count):
        if not 0 <= count <= MAX_FRAME_STEPS:
            raise ValueError(f"a frame carries 0..{MAX_FRAME_STEPS} steps, not {count}")
        self.seq = seq & 0xFF
        self.count = count
        self._header = bytes([self.seq, self.count])
        self._crc = crc16(self._header)
        self._added = 0

    def header(self):
        return self._header

    def add(self, payload):
        """Account for one 16-byte step and hand the same bytes back."""
        if len(payload) != PAYLOAD_SIZE:
            raise ValueError("a step is exactly 16 bytes")
        self._added += 1
        self._crc = crc16(payload, self._crc)
        return payload

    def trailer(self, end_marker):
        """The two CRC bytes that follow the end marker."""
        if self._added != self.count:
            raise ValueError(f"header promised {self.count} steps, {self._added} were added")
        if end_marker not in (END_CYCLE, END_ONESHOT):
            raise ValueError("unknown end marker")
        self._crc = crc16(end_marker, self._crc)
        return struct.pack('>H', self._crc)


def pack_step(step):
    """One step (roll, pitch, knee, swing flag) as the 16 bytes on the wire."""
    return struct.pack('ffff', float(step[0]), float(step[1]),
                       float(step[2]), float(step[3]))


def build_frame(seq, steps, end_marker):
    """A whole frame as bytes (tests and one-shot senders)."""
    fb = FrameBuilder(seq, len(steps))
    out = bytearray(START_MARKER)
    out += fb.header()
    for st in steps:
        out += fb.add(pack_step(st))
    out += end_marker
    out += fb.trailer(end_marker)
    return bytes(out)


class SeqCounter:
    """One independent 0..255 counter per key (a serial port)."""

    def __init__(self):
        self._next = {}

    def take(self, key):
        n = self._next.get(key, 0)
        self._next[key] = (n + 1) & 0xFF
        return n


def command(marker):
    """A 2-byte command marker followed by its CRC-16 (big endian): 4 bytes."""
    return bytes(marker) + struct.pack(">H", crc16(marker))


HOME_CMD = command(HOME_MARKER)
RELAX_CMD = command(RELAX_MARKER)
HEARTBEAT_CMD = command(HEARTBEAT_MARKER)
