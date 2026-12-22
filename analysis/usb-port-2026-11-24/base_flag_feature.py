"""Which base feature is preprint_check's 'overhang 89 deg, reach 39.77 mm at z=+6.84 near model
(-4.2, 84.2, 6.8)'? Lists the down-facing faces (normal within 35 deg of -Z) within 3 mm of that
point, with their extents, and renders the region from below. Run from the repo root."""
import os
import sys

sys.path.insert(0, "case/parametric")
sys.path.insert(0, os.getcwd())
import cid_params as CP  # noqa: E402
from build123d import Box, Pos, Vector, import_step  # noqa: E402
from render3d import render  # noqa: E402

base = import_step(os.path.join(CP.OUT, "cid_base.step"))
p = Vector(-4.2, 84.2, 6.84)
probe = Pos(p) * Box(10, 10, 10)
for f in base.faces():
    n = f.normal_at(f.center())
    if n.Z < -0.3 and f.distance_to(probe) < 1e-6:
        b = f.bounding_box()
        print(f"down face: normal ({n.X:+.2f},{n.Y:+.2f},{n.Z:+.2f}) area {f.area:.1f}  "
              f"X {b.min.X:.2f}..{b.max.X:.2f}  Y {b.min.Y:.2f}..{b.max.Y:.2f}  Z {b.min.Z:.2f}..{b.max.Z:.2f}  {f.geom_type.name}")
print(f"cavity walls WX0 {CP.WX0}  outer X from {base.bounding_box().min.X:.2f}")
render([(base & Pos(-2, 84, 6) * Box(16, 60, 14), "#9a9a9a")],
       "analysis/usb-port-2026-11-24/base-flag-region.png", view="iso-below")
