"""Straight-line length from each spring pin's solder cup to its Adafruit 4090 pad, in the clip as modelled.
Pads: the 4090's 8-pad row (2.54 pitch, silk 1 CC2 .. 8 GND, main-board/wiring/resources/4090-pads.png) runs
along the PCB edge opposite the socket, so along the bay's front edge, 1.27 in from it; CC2 at low X (the board
is face up with the socket facing +Y). Wires solder on the PCB's top face.
    py -3 clip_wires.py      (b123d venv)
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, "..", "..", "parametric")]
import cid_charger as C  # noqa: E402

PAD = {"CC2": 1, "SBU1": 2, "D+": 3, "D-": 4, "CC1": 5, "SBU2": 6, "VBUS": 7, "GND": 8}
pad_y = C.BAY_Y0 + 1.27
pad_z = C.BO_Z + 1.6
for name, (x, z) in zip(C.CHG_PINS, C.CHG_PTS):
    px = C.CHG_X + (PAD[name] - 4.5) * 2.54
    d = math.dist((x, C.CUP_Y1, z), (px, pad_y, pad_z))
    print("%-4s cup (%.1f, %.2f, %.1f) -> pad %d (%.2f, %.2f, %.2f): %.1f mm" % (name, x, C.CUP_Y1, z, PAD[name], px, pad_y, pad_z, d))
