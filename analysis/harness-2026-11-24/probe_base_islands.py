"""Base material standing in the pigtail's region (X 25..46.25, Y 70..120, Z 8..17): each
island's extents, to pick route via points that clear them. Run from the repo root."""
import sys

sys.path.insert(0, "case/parametric")
import os  # noqa: E402

import cid_params as CP  # noqa: E402
from build123d import Align, Box, Pos, import_step  # noqa: E402

base = import_step(os.path.join(CP.OUT, "cid_base.step"))
region = Pos(25, 70, 8) * Box(CP.WX1 - 25 - 0.01, 50, 9, align=(Align.MIN,) * 3)
cut = base & region
for s in sorted(cut.solids(), key=lambda s: s.bounding_box().min.Y):
    b = s.bounding_box()
    print(f"island X {b.min.X:6.2f}..{b.max.X:6.2f}  Y {b.min.Y:6.2f}..{b.max.Y:6.2f}  "
          f"Z {b.min.Z:5.2f}..{b.max.Z:5.2f}  {s.volume:8.1f} mm3")
