"""Width of a STEP solid in X at each Z slice (build123d), to read flange and barrel lengths off a model.

usage: py -3 z_profile.py FILE.step Z0 Z1 STEP
"""
import sys

from build123d import Box, Pos, import_step

path, z0, z1, dz = sys.argv[1], *map(float, sys.argv[2:5])
shape = import_step(path)
bb = shape.bounding_box()
size = max(bb.size.X, bb.size.Y) * 2
z = z0
prev = None
while z <= z1 + 1e-9:
    cut = shape & (Pos(bb.center().X, bb.center().Y, z) * Box(size, size, 0.02))
    w = cut.bounding_box().size.X if cut.volume > 0 else 0.0
    if prev is None or abs(w - prev) > 0.05:
        print(f"z {z:7.2f}: width {w:6.2f}")
        prev = w
    z += dz
print(f"z {z1:7.2f}: end")
