"""Renders of the rear contact screws and the charging clip, from the built parts in case/parametric/out.
Fits are verify_fits' job; this only draws.    py -3 render.py
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, "..", "..", ".."))
PAR = os.path.join(ROOT, "case", "parametric")
sys.path[:0] = [ROOT, PAR]
from cid_params import *  # noqa: E402,F403
from render3d import render  # noqa: E402

OUTD = os.path.join(PAR, "out")
base = import_step(os.path.join(OUTD, "cid_base.step"))
top = import_step(os.path.join(OUTD, "cid_top.step"))
clip = import_step(os.path.join(OUTD, "cid_charger.step"))
_scr = (Cylinder(2.5 / 2, M25_L, rotation=(-90, 0, 0), align=(C, C, MN))
        + Cylinder(M25_HEAD_D / 2, 1.75, rotation=(90, 0, 0), align=(C, C, MN)))
screws = [Pos(x, OY1 - M25_L, z) * _scr for x, z in CHG_PTS]
lugs = [chg_lug(x, z) for x, z in CHG_PTS]
pins = [Pos(x, OY1 + MM.PISTON_PROUD - CHG_COMP, z) * (Rotation(90, 0, 0) * MM.pin(CHG_COMP)) for x, z in CHG_PTS]

BRASS, GOLD, TIN, CLIPC, BASEC, TOPC = "#c9a227", "#e0b030", "#b8bcc2", "#5b8fd1", "#9cc9c9", "#c9c9c9"
rear = Pos(21, 125, 14) * Box(80, 60, 50)
render([(base & rear, BASEC), (top & rear, TOPC)] + [(s, BRASS) for s in screws], os.path.join(HERE, "rear.png"), view="iso-rear")
render([(base & rear, BASEC)] + [(s, BRASS) for s in screws] + [(lg, TIN) for lg in lugs], os.path.join(HERE, "inside.png"),
       view="iso", clip=("z", 17.5, -1))
render([(base & rear, BASEC), (clip, CLIPC)] + [(s, BRASS) for s in screws] + [(lg, TIN) for lg in lugs] + [(p, GOLD) for p in pins],
       os.path.join(HERE, "section-pins.png"), view="top", clip=("z", CHG_PTS[0][1], -1))
render([(base & rear, BASEC), (top & rear, TOPC), (clip, CLIPC)], os.path.join(HERE, "clip-on-iso.png"), view="iso-rear")
render([(base & rear, BASEC), (top & rear, TOPC), (clip, CLIPC)], os.path.join(HERE, "clip-on-below.png"), view="iso-rear-below")
render([(clip, CLIPC)] + [(p, GOLD) for p in pins], os.path.join(HERE, "clip-alone.png"), view="iso")
near = Pos(SCREW_X[1], 124, 0) * Box(12, 26, 12)
render([(base & near, BASEC), (clip & near, CLIPC)], os.path.join(HERE, "clip-bump-section.png"), view="right",
       clip=("x", SCREW_X[1], -1))
print("renders written")
