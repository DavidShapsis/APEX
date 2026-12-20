"""Bench test for the MCP3208 on a bare APEX leg board (Picos fitted, nothing else).

Run on Pico 1 to test U1. Run on Pico 2 to test U2 (Pico 1 must also be powered,
because Pico 1 supplies the board 3V3 rail). Copy mcp3208.py onto the Pico first.

Expected readings:
  Nothing connected: every channel near 0 (each input sits on a 10k pull-down).
  TP4 (3V3) jumpered to a sense pin, e.g. J31 pin 3 (U1 CH0): about 2710 counts,
  because the 5.1k / 10k divider gives 0.662 of full scale.
  Channel 6 is the pack voltage divider (U2 CH6 is tied to GND). Channel 7 is unused.
"""
import time
from mcp3208 import MCP3208

adc = MCP3208()

while True:
    raw = [adc.read_raw(ch) for ch in range(8)]
    print(raw)
    time.sleep(0.5)
