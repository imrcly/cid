"""Renders of the whole CID from the coloured assembly (out/cid_assembly.step): closed, and with the lid
(and parting gasket) left off to show the internals.

    C:/Users/tmiller/b123dv/Scripts/python.exe case/parametric/render_assembly.py   (from the repo root)
Writes case/cid-closed.png, case/cid-closed-rear.png, case/cid-open.png.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "..")))
import cid_params as CP  # noqa: E402
from build123d import import_step  # noqa: E402
from render3d import render  # noqa: E402

OUT = os.path.normpath(os.path.join(HERE, ".."))
asm = import_step(os.path.join(CP.OUT, "cid_assembly.step"))


def items(skip=()):
    out = []
    for c in asm.children:
        if c.label in skip:
            continue
        r, g, b, a = tuple(c.color) if c.color is not None else (0.06, 0.06, 0.07, 1.0)  # LCD_2in: colour sits on its leaves
        a = 0.30 if c.label == "laser_pane" else a  # import_step drops the pane's alpha
        out.append((c, "#%02x%02x%02x" % (round(r * 255), round(g * 255), round(b * 255)), a))
    return out


render(items(), os.path.join(OUT, "cid-closed.png"), view="iso")
render(items(), os.path.join(OUT, "cid-closed-rear.png"), view="iso-rear")
render(items(skip=("cid_top", "parting_gasket")), os.path.join(OUT, "cid-open.png"), view="iso")
print("wrote case/cid-*.png")
