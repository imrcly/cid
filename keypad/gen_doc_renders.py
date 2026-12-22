"""Regenerate every render the keypad docs reference, from the CURRENT STEPs (render3d: real VTK renders).

A geometry change plus a re-run keeps the docs honest.

Out:
  models/preview_iso.png  models/preview_underside.png  models/section_shot.png
  mold/preview_core.png   mold/preview_cavity.png       mold/preview_membrane_section.png
  assembly/exploded.png   assembly/assembled.png

The contact PCB is drawn from keypad_params (28x47x1.6), the same construction verify_fits uses.
"""
import os, sys
from build123d import *

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.normpath(os.path.join(HERE, ".."))
sys.path.insert(0, HERE); sys.path.insert(0, REPO)
import keypad_params as KP
from render3d import render

SILICONE, PCB_COL, BRK_COL, TOOL = "#f0a13c", "#2e7d32", "#8a6fd1", "#4c8fd0"


def shot(rel, items, **kw):
    print("wrote", os.path.relpath(render(items, os.path.join(HERE, rel), **kw), REPO))


kp   = import_step(os.path.join(HERE, "models/cid_keypad_b123d.step"))
core = import_step(os.path.join(HERE, "mold/mold_core_b123d.step"))
cav  = import_step(os.path.join(HERE, "mold/mold_cavity_b123d.step"))
brk  = import_step(os.path.join(REPO, "case/parametric/out/cid_bracket.step"))
SHOT_X = KP.BUTTONS[0][1]                                   # SHOT's local X: the section plane

# --- model previews (keypad LOCAL frame) ---------------------------------
shot("models/preview_iso.png", [(kp, SILICONE)], view="iso")
shot("models/preview_underside.png", [(kp, SILICONE)], view="iso-below")
shot("models/section_shot.png", [(kp, SILICONE)], view="left", clip=("x", SHOT_X), size=(1600, 700))

# --- mould previews ------------------------------------------------------
shot("mold/preview_core.png", [(core, TOOL)], view="iso")
shot("mold/preview_cavity.png", [(cav, TOOL)], view="iso-below")
# closed mould sectioned at SHOT: the silicone fills exactly the cavity<->core gap
shot("mold/preview_membrane_section.png", [(cav, TOOL, 1.0), (core, "#7fa7d9"), (kp, SILICONE)],
     view="left", clip=("x", SHOT_X), size=(1800, 700))

# --- assembly (CASE frame): contact PCB -> silicone overlay -> bracket ----
kp_c = Pos(KP.OFFSET_X, KP.OFFSET_Y, KP.OFFSET_Z) * kp
pcb = Pos(KP.PCB_X0 + KP.PCB_W / 2, KP.PCB_Y0 + KP.PCB_L / 2, KP.FINGERS - KP.PCB_T) * extrude(
    RectangleRounded(KP.PCB_W, KP.PCB_L, KP.PCB_CR), KP.PCB_T)
shot("assembly/assembled.png", [(pcb, PCB_COL), (kp_c, SILICONE), (brk, BRK_COL)], view="iso")
shot("assembly/exploded.png", [(Pos(0, 0, -14) * pcb, PCB_COL), (Pos(0, 0, 14) * kp_c, SILICONE), (brk, BRK_COL)],
     view="iso")
