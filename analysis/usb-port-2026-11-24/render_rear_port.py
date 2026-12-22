"""case/rear-port-face.png and case/rear-port-section.png from the built parts: the base, the M11
connector (vendor STEP, placed as build_assembly.py places it) and the printed nut. The section
cuts through the barrel axis (X = M11_CX) and shows the hole's flats top and bottom against the
barrel's. Run from the repo root with the CAD venv."""
import os
import sys

sys.path.insert(0, "case/parametric")
sys.path.insert(0, os.getcwd())
import cid_params as CP  # noqa: E402
from build123d import Align, Box, Cylinder, Pos, Rotation, import_step  # noqa: E402
from render3d import render  # noqa: E402

base = import_step(os.path.join(CP.OUT, "cid_base.step"))
port = Pos(CP.M11_CX, CP.M11_FLANGE_Y - 14.5, CP.M11_CZ) * Rotation(0, 126.34, 0) * Rotation(-90, 0, 0) \
    * import_step("case/hardware/usbport.stp")
# the STEP's barrel flats are 10.20 apart, the real part's 9.15: show the measured barrel
zone = Pos(CP.M11_CX, CP.M11_FLANGE_Y, CP.M11_CZ) * Box(12, CP.M11_BARREL_L, 12, align=(Align.CENTER, Align.MAX, Align.CENTER))
barrel = (Pos(CP.M11_CX, CP.M11_FLANGE_Y, CP.M11_CZ) * Cylinder(CP.M11_BARREL_D / 2, CP.M11_BARREL_L, rotation=(90, 0, 0),
                                                                align=(Align.CENTER, Align.CENTER, Align.MIN))) \
    & Pos(CP.M11_CX, CP.M11_FLANGE_Y, CP.M11_CZ) * Box(20, 2 * CP.M11_BARREL_L, CP.M11_KEY_AF, align=(Align.CENTER, Align.MAX, Align.CENTER))
port = (port - zone) + barrel
print("port vs base overlap mm3:", round((port & base).volume, 4) if (port & base) else 0.0)
nut = Pos(CP.M11_CX, CP.M11_PANEL_Y, CP.M11_CZ) * (Rotation(90, 0, 0) * import_step(os.path.join(CP.OUT, "cid_m11_nut.step")))
local = Pos(CP.M11_CX, CP.OY1 - 14, CP.M11_CZ) * Box(40, 32, 30)
scene = [(base & local, "#c8f4f8"), (port & local, "#f09090"), (nut, "#a8f0a8")]
render(scene, "case/rear-port-face.png", view="rear", size=(1200, 900))
render(scene, "case/rear-port-section.png", view="right", size=(1200, 900), clip=("x", CP.M11_CX, -1))
