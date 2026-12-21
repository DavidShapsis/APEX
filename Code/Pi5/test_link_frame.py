"""Tests for link protocol 3 (link_frame.py) and its copy in the Pico firmware.

    python test_link_frame.py

Pure Python, no hardware. The Pico CRC is pulled out of pico_main.py by parsing
the file (the firmware itself imports machine and cannot run on a PC), so a
change to either copy that makes them differ fails here.
"""
import ast
import os
import random
import struct
import unittest

import link_frame as L

HERE = os.path.dirname(os.path.abspath(__file__))
PICO_MAIN = os.path.normpath(os.path.join(HERE, '..', 'Pico', 'pico_main.py'))


def _load_pico_crc():
    with open(PICO_MAIN, encoding='utf-8') as f:
        tree = ast.parse(f.read())
    keep = []
    for node in tree.body:
        if isinstance(node, ast.FunctionDef) and node.name in ('_make_crc_table', 'crc16'):
            keep.append(node)
        elif isinstance(node, ast.Assign) and any(
                isinstance(t, ast.Name) and t.id == '_CRC_TABLE' for t in node.targets):
            keep.append(node)
    ns = {}
    exec(compile(ast.Module(body=keep, type_ignores=[]), PICO_MAIN, 'exec'), ns)
    return ns['crc16']


def _pico_max_steps():
    with open(PICO_MAIN, encoding='utf-8') as f:
        for line in f:
            if line.startswith('MAX_GAIT_STEPS'):
                return int(line.split('=')[1].split('#')[0])
    raise AssertionError('MAX_GAIT_STEPS not found in pico_main.py')


def _parse(frame):
    """What the Pico does: returns (seq, steps, end) or None if it drops it."""
    if frame[:2] != L.START_MARKER or len(frame) < 8:
        return None
    seq, count = frame[2], frame[3]
    need = 6 + 16 * (count + 1) + 2
    if count > L.MAX_FRAME_STEPS or len(frame) != need:
        return None
    body = frame[2:need - 2]
    if L.crc16(body) != struct.unpack('>H', frame[need - 2:])[0]:
        return None
    end = frame[6 + 16 * count:6 + 16 * (count + 1)]
    if end not in (L.END_CYCLE, L.END_ONESHOT):
        return None
    steps = [struct.unpack('ffff', frame[6 + 16 * k:22 + 16 * k]) for k in range(count)]
    return seq, steps, end


class TestCrc(unittest.TestCase):
    def test_standard_check_value(self):
        self.assertEqual(L.crc16(b'123456789'), 0x29B1)

    def test_pico_copy_matches(self):
        pico = _load_pico_crc()
        self.assertEqual(pico(b'123456789'), 0x29B1)
        rng = random.Random(1)
        for n in (0, 1, 2, 17, 100, 800):
            data = bytes(rng.randrange(256) for _ in range(n))
            self.assertEqual(L.crc16(data), pico(data), n)
            half = n // 2
            self.assertEqual(L.crc16(data[half:], L.crc16(data[:half])), pico(data), n)

    def test_limits_match_pico(self):
        self.assertEqual(L.MAX_FRAME_STEPS, _pico_max_steps())


class TestFrame(unittest.TestCase):
    STEPS = [(1.5 * k, -2.0 * k, 0.25 * k, float(k % 2)) for k in range(26)]

    def test_round_trip(self):
        for end in (L.END_CYCLE, L.END_ONESHOT):
            fr = L.build_frame(7, self.STEPS, end)
            seq, steps, e = _parse(fr)
            self.assertEqual((seq, e), (7, end))
            self.assertEqual(steps, [tuple(struct.unpack('ffff', L.pack_step(s))) for s in self.STEPS])

    def test_piecewise_equals_whole(self):
        fb = L.FrameBuilder(9, len(self.STEPS))
        out = bytearray(L.START_MARKER) + fb.header()
        for s in self.STEPS:
            out += fb.add(L.pack_step(s))
        out += L.END_CYCLE + fb.trailer(L.END_CYCLE)
        self.assertEqual(bytes(out), L.build_frame(9, self.STEPS, L.END_CYCLE))

    def test_age_travels_in_the_header(self):
        self.assertEqual(L.build_frame(1, self.STEPS, L.END_CYCLE, 1234)[4:6], b'\x04\xd2')
        self.assertEqual(L.build_frame(1, self.STEPS, L.END_CYCLE)[4:6], b'\xff\xff')
        with self.assertRaises(ValueError):
            L.FrameBuilder(1, 1, 0x10000)

    def test_every_single_bit_flip_is_caught(self):
        fr = L.build_frame(3, self.STEPS, L.END_CYCLE)
        for i in range(2, len(fr)):             # the AA AA start marker is resync, not payload
            for bit in range(8):
                bad = bytearray(fr)
                bad[i] ^= 1 << bit
                self.assertIsNone(_parse(bytes(bad)), f'byte {i} bit {bit} slipped through')

    def test_random_burst_errors_are_caught(self):
        fr = L.build_frame(3, self.STEPS, L.END_CYCLE)
        rng = random.Random(5)
        for _ in range(3000):
            bad = bytearray(fr)
            for _ in range(rng.randint(1, 6)):
                bad[rng.randrange(2, len(bad))] = rng.randrange(256)
            if bytes(bad) != fr:
                self.assertIsNone(_parse(bytes(bad)))

    def test_lost_byte_is_caught(self):
        fr = L.build_frame(3, self.STEPS, L.END_CYCLE)
        for i in range(2, len(fr)):
            self.assertIsNone(_parse(fr[:i] + fr[i + 1:]))

    def test_builder_refuses_misuse(self):
        with self.assertRaises(ValueError):
            L.FrameBuilder(0, L.MAX_FRAME_STEPS + 1)
        fb = L.FrameBuilder(0, 2)
        fb.add(b'\x00' * 16)
        with self.assertRaises(ValueError):
            fb.trailer(L.END_CYCLE)             # one step short
        with self.assertRaises(ValueError):
            fb.add(b'\x00' * 15)
        fb.add(b'\x00' * 16)
        with self.assertRaises(ValueError):
            fb.trailer(b'\x00' * 16)            # not an end marker

    def test_sequence_counter(self):
        c = L.SeqCounter()
        self.assertEqual([c.take('a') for _ in range(3)], [0, 1, 2])
        self.assertEqual(c.take('b'), 0)
        for _ in range(253):
            c.take('a')
        self.assertEqual(c.take('a'), 0)        # wrapped after 255



def _pico_consts():
    with open(PICO_MAIN, encoding='utf-8') as f:
        tree = ast.parse(f.read())
    out = {}
    for node in tree.body:
        if isinstance(node, ast.Assign) and isinstance(node.targets[0], ast.Name):
            n = node.targets[0].id
            if n in ('HOME_MARKER', 'RELAX_MARKER', 'HEARTBEAT_MARKER', 'FW_VERSION'):
                out[n] = ast.literal_eval(node.value)
    return out


class CommandTests(unittest.TestCase):
    def test_command_is_marker_plus_crc(self):
        for m in (L.HOME_MARKER, L.RELAX_MARKER, L.HEARTBEAT_MARKER):
            c = L.command(m)
            self.assertEqual(len(c), 4)
            self.assertEqual(c[:2], m)
            self.assertEqual(struct.unpack('>H', c[2:])[0], L.crc16(m))
        self.assertEqual(L.HOME_CMD, L.command(b'\xAB\xAB'))

    def test_pico_markers_and_version_match(self):
        k = _pico_consts()
        self.assertEqual(k['HOME_MARKER'], L.HOME_MARKER)
        self.assertEqual(k['RELAX_MARKER'], L.RELAX_MARKER)
        self.assertEqual(k['HEARTBEAT_MARKER'], L.HEARTBEAT_MARKER)

    def test_pi_and_pico_fw_versions_match(self):
        import re
        with open(os.path.join(HERE, 'pi5_main.py'), encoding='utf-8') as f:
            m = re.search(r'^EXPECTED_PICO_FW\s*=\s*(\d+)', f.read(), re.M)
        self.assertEqual(int(m.group(1)), _pico_consts()['FW_VERSION'])

    def test_any_single_bit_flip_in_a_command_is_detected(self):
        for c in (L.HOME_CMD, L.RELAX_CMD, L.HEARTBEAT_CMD):
            for i in range(len(c)):
                for b in range(8):
                    bad = bytearray(c)
                    bad[i] ^= 1 << b
                    ok = bytes(bad[:2]) in (L.HOME_MARKER, L.RELAX_MARKER, L.HEARTBEAT_MARKER) \
                        and bytes(bad[2:]) == L.command(bytes(bad[:2]))[2:]
                    self.assertFalse(ok, (c.hex(), i, b))


if __name__ == '__main__':
    unittest.main()
