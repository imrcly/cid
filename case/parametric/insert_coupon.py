"""Heat-set insert TEST COUPON — throwaway tuning aid, NOT a case part (not in build_all.py).

A row of O9 bosses matching the CID side-rail heat-set boss (7.2 mm pocket = 5.7 mm insert
94459A140 + 1.5 mm relief well, ~2.14 mm wall to the O4.72 insert), each with a DIFFERENT
pocket O, to dial in the FDM-compensated insert hole (cid_params.INSERT_D).

How to use:
  1. Print in the SAME filament (the case is ABS) + slicer settings + orientation (holes UP) as the case top.
  2. Heat-set a 94459A140 into each boss (same iron/temp you'll use on the real part).
  3. Keep the LARGEST hole that still GRIPS firmly (thread a screw, try to twist it out)
     AND leaves the boss top DEAD FLUSH — no plastic dome/bulge, no cracked wall.
  4. Set cid_params.INSERT_FDM_COMP so INSERT_D equals that winning CAD number.

Run:  C:/Users/tmiller/b123dv/Scripts/python.exe case/parametric/insert_coupon.py
Out:  case/parametric/out/insert_coupon.step
"""
import os
from build123d import *

# CAD pocket diameters to test (edit freely). Brackets cid_params INSERT_D (4.3 CAD).
HOLES = [4.1, 4.2, 4.3, 4.4, 4.5]

# geometry matched to the real CID heat-set boss (cid_params.py)
BOSS_OD, POCKET_DEPTH, FLOOR = 9.0, 7.2, 3.8    # O9 rail boss; INSERT_DEPTH 7.2 (5.7 insert + 1.5 well); 3.8 solid floor
PITCH, PLATE_T = 12.0, 3.0                       # boss spacing; base-plate thickness
LABEL_H, LABEL_DEPTH = 5.0, 0.6                  # debossed size label

BOSS_H = POCKET_DEPTH + FLOOR                     # 11.0
N = len(HOLES)
x0 = -PITCH * (N - 1) / 2
plate_w = PITCH * N + 8.0

part = Pos(0, 0, PLATE_T / 2) * Box(plate_w, 22.0, PLATE_T)          # base plate, top at Z=PLATE_T
for i, d in enumerate(HOLES):
    x = x0 + i * PITCH
    part += Pos(x, 3.0, PLATE_T) * Cylinder(BOSS_OD / 2, BOSS_H, align=(Align.CENTER, Align.CENTER, Align.MIN))
    part -= Pos(x, 3.0, PLATE_T + BOSS_H) * Cylinder(d / 2, POCKET_DEPTH, align=(Align.CENTER, Align.CENTER, Align.MAX))
    lbl = extrude(Text(f"{d:.1f}", font_size=LABEL_H, align=(Align.CENTER, Align.CENTER)), amount=LABEL_DEPTH)
    part -= Pos(x, -6.0, PLATE_T - LABEL_DEPTH) * lbl                 # deboss the size into the plate top, in front

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "out")
os.makedirs(OUT, exist_ok=True)
export_step(part, os.path.join(OUT, "insert_coupon.step"))
print("insert_coupon: %d bosses %s -> %.0f x 22 x %.1f mm | out/insert_coupon.step"
      % (N, HOLES, plate_w, PLATE_T + BOSS_H))
