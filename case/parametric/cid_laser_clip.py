"""
CID case — LASER CLIP (cid_laser_clip.step).  Printed bridge bar that screws down onto the
base's two boss pads and holds the M88B's rear tail (its boss pads + M2.5 pilots live in cid_base).

CHANGELOG:
  REV J  — first pass: a bridge tucking under cradle-wall lips (lip-snap was marginal, no keying).
  REV K  — SCREWED, KEYED bridge: 2x M2 bosses flank the module rear; the bar seats over the
           module's SHORT rear tail (Z11.5) — a BACKWARD module puts its TALL head (Z14) at the
           rear, the clip won't seat / won't screw down = orientation caught.
  REV O  — re-seated at Z14 against the then-believed "tall rear" (WRONG — measured against a
           backwards laser; masked by a FreeCAD boolean ERR).
  REV Q  — the laser transform was flipped to face the window; REV K was right all along — the
           clip reverted to Z11.5 over the true short rear tail. Keying restored.
  REV S5b— M2 heat-set inserts -> self-tap pilots (unstressed mounting joint, direct to plastic).

Assembly: module in (lens to the window), bar over the rear tail, 2x M2.5x8 down into the pads.
"""
from cid_params import *

_end = 3.0 + M25_CLR_D/2                                           # 3 mm of plastic past each screw bore
clip = box(BXL - _end, CLBY0, SEAT_Z, BXR + _end, CLBY1, SEAT_Z+2.0)  # the bridge bar (2 mm thick, Z11.5-13.5)
for bx in (BXL, BXR):
    clip = clip - (Pos(bx, (CLBY0+CLBY1)/2, SEAT_Z+2.1) * Cylinder(M25_CLR_D/2, 2.3, align=(C, C, MX)))   # M2.5 clearance
try:    clip = fillet(clip.edges().group_by(Axis.Z)[-1], radius=0.6)
except Exception: pass

finish("cid_laser_clip", clip, print_up=(0, 0, 1))
