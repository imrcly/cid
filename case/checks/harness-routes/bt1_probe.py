"""Map of the base just in front of the battery pack (Y 56.0..57.4): '#' = base material, '.' = open, per 1 mm
of X (columns) and Z (rows), so the pack lead's possible exits can be read off.
    py -3 bt1_probe.py      (b123d venv)
"""
import os
from build123d import *

HERE = os.path.dirname(os.path.abspath(__file__))
base = import_step(os.path.join(HERE, "..", "..", "parametric", "out", "cid_base.step"))
slab = Pos(21, 56.7, 6) * Box(40, 1.4, 14)
cut = base & slab
cells = [[False] * 40 for _ in range(14)]
for s in cut.solids():
    b = s.bounding_box()
    for zi in range(14):
        for xi in range(40):
            x, z = 1.0 + xi + 0.5, -1.0 + zi + 0.5
            if b.min.X <= x <= b.max.X and b.min.Z <= z <= b.max.Z and s.is_inside(Vector(x, 56.7, z)):
                cells[zi][xi] = True
print("X  " + "".join(str((1 + i) // 10 % 10) if (1 + i) % 10 == 0 else " " for i in range(40)))
for zi in reversed(range(14)):
    print("%3d %s" % (-1 + zi, "".join("#" if c else "." for c in cells[zi])))
