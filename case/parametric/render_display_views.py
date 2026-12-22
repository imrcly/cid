"""Renders of the front display in the case (rev V, Waveshare 2inch LCD Module): the lid from below with the
module + bracket, the closed case from above, and a section through the front screen posts.

    C:/Users/tmiller/b123dv/Scripts/python.exe case/parametric/render_display_views.py   (from the repo root)
Writes case/display-*.png.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.normpath(os.path.join(HERE, "..", "..")))
import cid_params as CP  # noqa: E402
from build123d import import_step  # noqa: E402
from render3d import render  # noqa: E402

OUT = os.path.normpath(os.path.join(HERE, ".."))
top = import_step(os.path.join(CP.OUT, "cid_top.step"))
base = import_step(os.path.join(CP.OUT, "cid_base.step"))
brk = import_step(os.path.join(CP.OUT, "cid_bracket.step"))
lcd = CP.lcd_module()

render([(top, "#b0b0b0"), (lcd, "#1f4fa8"), (brk, "#8a6fd1")], os.path.join(OUT, "display-lid-below.png"), view="iso-below")
render([(top, "#b0b0b0"), (base, "#8c8c8c"), (lcd, "#1f4fa8")], os.path.join(OUT, "display-case-top.png"), view="top")
render([(top, "#b0b0b0"), (base, "#8c8c8c"), (lcd, "#1f4fa8"), (brk, "#8a6fd1")],
       os.path.join(OUT, "display-section-Y19.png"), view="front", clip=("y", CP.SCR_POST[0][1]))
print("wrote case/display-*.png")
