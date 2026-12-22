"""Screwdriver access to the rear contact screw heads: a straight Ø4 x 30 driver on each screw axis, run forward
from the head into the empty base. Fails if any driver meets the base; draws a section through the top row.
    py -3 driver_access.py
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, "..", "..", ".."))
PAR = os.path.join(ROOT, "case", "parametric")
sys.path[:0] = [ROOT, PAR]
from cid_params import *  # noqa: E402,F403
from render3d import render  # noqa: E402

DRV_D, DRV_L = 4.0, 30.0          # stubby PH1: shank, bit + shortest handle
base = import_step(os.path.join(PAR, "out", "cid_base.step"))
head_y = OY1 - M25_L - 1.75
_scr = (Cylinder(2.5 / 2, M25_L, rotation=(-90, 0, 0), align=(C, C, MN))
        + Cylinder(M25_HEAD_D / 2, 1.75, rotation=(90, 0, 0), align=(C, C, MN)))
screws = [Pos(x, OY1 - M25_L, z) * _scr for x, z in CHG_PTS]
drivers = [Pos(x, head_y, z) * Cylinder(DRV_D / 2, DRV_L, rotation=(90, 0, 0), align=(C, C, MN)) for x, z in CHG_PTS]

blocked = 0
for (x, z), d in zip(CHG_PTS, drivers):
    hit = base & d
    room = DRV_L if not hit or hit.volume < 1e-6 else head_y - hit.bounding_box().max.Y
    blocked += room < DRV_L
    print("screw X%.0f Z%.0f: %.1f mm of straight room in front of the head (needs %.0f)" % (x, z, room, DRV_L))

rear = Pos(21, 115, 10) * Box(60, 50, 30)
render([(base & rear, "#9cc9c9")] + [(s, "#c9a227") for s in screws] + [(d, "#d03030") for d in drivers],
       os.path.join(HERE, "driver-access.png"), view="iso", clip=("z", PART_Z - 0.5, -1))
assert not blocked, "%d contact screw(s) cannot be driven" % blocked
print("driver access OK; driver-access.png written")
