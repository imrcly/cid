"""Renders of the actual exported geometry for the print-ready check.   py -3 renders.py

  assembly-iso.png             closed stack (lid group on the clamped gasket), lid translucent
  assembly-section-x21.png     cut on the centreline X21, looking from -X: laser, board, LCD, keypad, M11
  assembly-section-m3.png      cut through the front-left M3 clamshell screw: base, gasket, insert, lid
  print-plate.png              every printed part in its print orientation, on the bed
  keypad-mould-section.png     closed keypad mould cut through the UP/DOWN column (local X11), keypad in orange
"""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
CID = os.path.normpath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, CID)
sys.path.insert(0, HERE)
from build123d import import_step, Pos, Box, Align
from render3d import render
from fdm_check import print_oriented
from assembly_pairs import closed_stack, CP

hexc = lambda col: "#b8b8c0" if col is None else "#%02x%02x%02x" % tuple(int(round(v * 255)) for v in tuple(col)[:3])
out = lambda n: os.path.join(HERE, n)

parts = closed_stack()
items = [(s, hexc(s.color), 0.30 if k == "cid_top" else (0.30 if k == "laser_pane" else 1.0)) for k, s in parts.items()]
print("wrote", render(items, out("assembly-iso.png"), view="iso"))
print("wrote", render([(s, c) for s, c, _ in items], out("assembly-section-x21.png"), view="left", clip=("x", 21.0), size=(2000, 900)))

sx, sy = CP.SCREW_X[0], CP.SCREW_Y[0]
win = Pos(sx + 6, sy, 15) * Box(12, 12, 40)                     # one screw stack, cut on its axis
crop = []
for s, c, _ in items:
    if s.bounding_box().max.X < sx - 7 or s.bounding_box().min.Y > sy + 6 or s.bounding_box().max.Y < sy - 6:
        continue
    pieces = [p for p in (x & win for x in (s.solids() or [s])) if p is not None and p.volume > 1e-6]
    crop += [(p, c) for p in pieces]
print("wrote", render(crop, out("assembly-section-m3.png"), view="left", clip=("x", sx), size=(1100, 1300)))

PLATE = [  # (file, print_up, colour)
    ("case/parametric/out/cid_base.step", (0, 0, 1), "#b8b8c0"),
    ("case/parametric/out/cid_top.step", (0, 0, -1), "#b8b8c0"),
    ("case/parametric/out/cid_bracket.step", (0, 0, 1), "#8a6fd1"),
    ("case/parametric/out/cid_laser_clip.step", (0, 0, 1), "#8a6fd1"),
    ("case/parametric/out/cid_m11_nut.step", (0, 0, 1), "#4a9a5a"),
    ("case/parametric/out/cid_gasket_mould.step", (0, 0, 1), "#d08a3a"),
    ("keypad/mold/print/mold_cavity_b123d.step", (0, 0, 1), "#d08a3a"),   # print/ copies are already print-up = +Z
    ("keypad/mold/print/mold_core_b123d.step", (0, 0, 1), "#d08a3a"),
]
x = 0.0
plate = []
for f, up, col in PLATE:
    p = print_oriented(import_step(os.path.join(CID, f)), up)
    b = p.bounding_box()
    plate.append((Pos(x - b.min.X, -b.min.Y, 0) * p, col))
    x += b.size.X + 8
print("wrote", render(plate, out("print-plate.png"), view="iso", size=(2200, 1000)))

cav = import_step(os.path.join(CID, "keypad/mold/mold_cavity_b123d.step"))
core = import_step(os.path.join(CID, "keypad/mold/mold_core_b123d.step"))
kp = import_step(os.path.join(CID, "keypad/models/cid_keypad_b123d.step"))
print("wrote", render([(cav, "#d0a070"), (core, "#a07040"), (kp, "#ff7a1a")], out("keypad-mould-section.png"),
                      view="left", clip=("x", 11.0), size=(1800, 800)))
