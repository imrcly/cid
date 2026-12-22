"""Where the M88B's rear pad row sits in the case frame: lists the placed module's solids in its rear 8 mm and
renders the rear end from above, so the J3 route can start at the pads instead of the module's end.
    py -3 m88b_pads.py      (b123d venv)
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.normpath(os.path.join(HERE, "..", "..", ".."))
sys.path[:0] = [ROOT, os.path.join(ROOT, "case", "parametric")]
import cid_params as CP  # noqa: E402
from render3d import render  # noqa: E402

las = CP.laser_module()
bb = las.bounding_box()
print("module bbox X %.2f..%.2f  Y %.2f..%.2f  Z %.2f..%.2f" % (bb.min.X, bb.max.X, bb.min.Y, bb.max.Y, bb.min.Z, bb.max.Z))
print("solids:", len(las.solids()))
rear = [s for s in las.solids() if s.bounding_box().max.Y > bb.max.Y - 8]
for s in sorted(rear, key=lambda s: (s.bounding_box().min.X, s.bounding_box().min.Z)):
    b = s.bounding_box()
    print("solid X %6.2f..%6.2f  Y %6.2f..%6.2f  Z %5.2f..%5.2f  vol %.2f" % (b.min.X, b.max.X, b.min.Y, b.max.Y, b.min.Z, b.max.Z, s.volume))
render([(las, "#8a8a8a")], os.path.join(HERE, "m88b-rear-top.png"), view="top")
